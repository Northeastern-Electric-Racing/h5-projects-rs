#![no_std]
#![no_main]

mod can;
mod lightning_sensor;
mod lights;
mod sensors;
mod statemachine;

use core::fmt::Write;
use core::ptr;
use cortex_m::peripheral::SCB;
use cortex_m_rt::{ExceptionFrame, exception};
use defmt::debug;
use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::interrupt;
use embassy_stm32::pac;
use embassy_stm32::spi::Spi;
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::Uart;
use embassy_stm32::{Config, dma, peripherals, spi, usart};
use embassy_stm32::{bind_interrupts, wdg::IndependentWatchdog};
use embassy_time::{Delay, Duration, Ticker};
use embedded_hal_bus::spi::ExclusiveDevice;
use heapless::String;

use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct IrqsUsart {
    LPUART1 => usart::InterruptHandler<peripherals::LPUART1>;
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA1_CH1>;
    GPDMA1_CHANNEL2 => dma::InterruptHandler<peripherals::GPDMA1_CH2>;
    GPDMA1_CHANNEL3 => dma::InterruptHandler<peripherals::GPDMA1_CH3>;
    EXTI3 => exti::InterruptHandler<interrupt::typelevel::EXTI3>;
});
const COLDFLAG_ADDR: u32 = 0xA0000; // How do I pick this addr?
const COLDFLAG_VAL: u32 = 0xC01DB001;
unsafe fn is_coldboot() -> bool {
    let p = COLDFLAG_ADDR as *const u32;
    unsafe { ptr::read(p) != COLDFLAG_VAL }
}

unsafe fn set_booted() {
    let p = COLDFLAG_ADDR as *mut u32;
    unsafe { ptr::write(p, COLDFLAG_VAL) };
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    unsafe {
        info!("coldboot: {}", is_coldboot());
        set_booted();
    };
    info!("Initializing wheel...");

    let mut config = Config::default();
    {
        use embassy_stm32::rcc::mux::*;
        use embassy_stm32::rcc::*;
        config.rcc.hse = Some(Hse {
            freq: Hertz::mhz(25),
            mode: HseMode::Oscillator,
        });
        config.rcc.pll1 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div2,
            mul: PllMul::Mul28,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div2),
            divr: None,
        });
        config.rcc.sys = Sysclk::Pll1P;
        config.rcc.ahb_pre = AHBPrescaler::Div1;
        config.rcc.apb1_pre = APBPrescaler::Div2;

        config.rcc.pll2 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div5,
            mul: PllMul::Mul64,
            divp: Some(PllDiv::Div5),
            divq: Some(PllDiv::Div5),
            divr: None,
        });

        config.rcc.mux.lpuart1sel = Lpusartsel::Pclk3;
        config.rcc.mux.uart4sel = Usartsel::Pclk1;

        config.rcc.mux.spi1sel = Spi1sel::Pll2P;
        config.rcc.mux.spi2sel = Spi2sel::Pll2P;
        config.rcc.mux.spi3sel = Spi3sel::Pll2P;

        config.rcc.mux.fdcan12sel = Fdcansel::Pll2Q;

        config.rcc.voltage_scale = VoltageScale::Scale1;
    }

    // initialize the project, ensure we can debug during sleep
    let p = embassy_stm32::init(config);

    // as3935 sensor on SPI2
    let mut as3935_spi_config = spi::Config::default();
    as3935_spi_config.mode = spi::MODE_1;
    as3935_spi_config.frequency = Hertz::mhz(1);

    let spi2 = Spi::new(
        p.SPI2,
        p.PB10,
        p.PC3,
        p.PC2,
        p.GPDMA1_CH2,
        p.GPDMA1_CH3,
        IrqsUsart,
        as3935_spi_config,
    );

    let as3935_cs = Output::new(p.PA3, Level::High, Speed::VeryHigh);
    let as3935_spi = ExclusiveDevice::new(spi2, as3935_cs, Delay)
        .expect("Failed to create SPI device for AS3935");
    let as3935_irq = ExtiInput::new(p.PE3, p.EXTI3, Pull::Down, IrqsUsart);
    spawner.spawn(
        lightning_sensor::lightning_sensor_task(as3935_spi, as3935_irq)
            .expect("Failed to spawn lightning_sensor_task()."),
    );

    // There used to be some configuration here, but I removed it s.t I wouldn't step on NerCan's toes
    let mut usart_config = usart::Config::default();
    usart_config.swap_rx_tx = true;
    let mut usart = Uart::new(
        p.LPUART1,
        p.PA9,
        p.PA10,
        p.GPDMA1_CH0,
        p.GPDMA1_CH1,
        IrqsUsart,
        usart_config,
    )
    .unwrap();

    let (can_tx_half, can_rx_half) = can::init(can::CanPins {
        can: p.FDCAN2,
        rx: p.PB12,
        tx: p.PB13,
    });
    spawner.spawn(
        can_handler::can_tx(
            can_tx_half,
            can::OUTGOING.dyn_receiver(),
            can::OUTGOING.dyn_sender(),
        )
        .expect("Failed to spawn ner_can::can_tx()."),
    );
    spawner.spawn(
        can_handler::can_rx(can_rx_half, can::INCOMING.dyn_sender())
            .expect("Failed to spawn ner_can::can_rx()."),
    );
    let mut bootloader = boot_control::Bootloader::new(p.FLASH);
    // Confirm basic startup to prevent rollback on the next reset.
    // Device initialization continues in application tasks.
    bootloader
        .confirm_boot()
        .expect("Failed to confirm application startup");
    spawner.spawn(can::can_inbox_task(bootloader).expect("Failed to spawn can::can_inbox_task()."));
    spawner.spawn(can::can_pulse_task().expect("Failed to spawn can::can_pulse_task()."));

    spawner.spawn(
        statemachine::statemachine_task(lights::Leds::new(p.PE4, p.PE5))
            .expect("Failed to spawn state machine"),
    );

    let mut s: String<128> = String::new();
    core::write!(&mut s, "MSB-FW.rs prints in RTT, not UART!\r\n",).unwrap();
    unwrap!(usart.write(s.as_bytes()).await);

    let mut watchdog = IndependentWatchdog::new(p.IWDG, 5000000);
    watchdog.unleash();
    let mut ticker = Ticker::every(Duration::from_millis(500));

    loop {
        debug!("I'm not dead yet");
        ticker.next().await;
        watchdog.pet();
    }
}

#[exception]
unsafe fn HardFault(_frame: &ExceptionFrame) -> ! {
    SCB::sys_reset() // <- you could do something other than reset
}
