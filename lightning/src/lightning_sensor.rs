//! runs the AS3935 lightning sensor using the as3935-ner driver (in firmware-rs/drivers)

use crate::can;
use as3935_ner::{Afe, As3935, Distance, Interrupt};
use cangen::ToCanFrame;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_time::{Delay, Duration, Ticker, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use uom::si::length::kilometer;

/// SPI2 plus the AS3935’s chip select pin
pub type As3935Spi = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, Delay>;

#[embassy_executor::task]
pub async fn lightning_sensor_task(spi: As3935Spi, irq: ExtiInput<'static, Async>) {
    let mut sensor = As3935::new(spi);
    init(&mut sensor).await;
    let mut ticker = Ticker::every(Duration::from_millis(100));

    // main loop
    loop {
        ticker.next().await;
        if irq.is_low() {
            continue;
        }
        Timer::after_millis(2).await;

        match sensor.interrupt().await {
            Ok(Interrupt::Lightning) => {
                let distance = sensor.distance().await;
                let energy = sensor.energy().await;
                match (distance, energy) {
                    (Ok(d), Ok(e)) => {
                        defmt::info!("AS3935: lightning, distance {} energy {}", d, e);
                        send_lightning_can(8, distance_code(d), e).await;
                    }
                    _ => defmt::warn!("AS3935: lightning distance or energy failed!"),
                }
            }
            Ok(Interrupt::Disturber) => {
                defmt::info!("AS3935: disturber detected.");
                send_lightning_can(4, 0, 0).await;
            }
            Ok(Interrupt::NoiseTooHigh) => {
                defmt::warn!("AS3935: noise too high");
                send_lightning_can(1, 0, 0).await;
            }
            Ok(Interrupt::None) => {}
            Err(e) => {
                defmt::warn!("As3935 interrupt read failed: {} ", defmt::Debug2Format(&e));
            }
        }
    }
}

async fn init(sensor: &mut As3935<As3935Spi>) {
    // init loop
    loop {
        let result = async {
            sensor.preset_default().await?;
            sensor.calibrate_rco().await?;
            Timer::after_millis(10).await;
            sensor.set_afe(Afe::Indoor).await?;
            sensor.afe().await
        }
        .await;

        match result {
            Ok(Afe::Indoor) => break,
            Ok(other) => {
                defmt::error!("As3935 AFE readback mismatch: got {} (retrying)", other);
                Timer::after_millis(500).await;
            }
            Err(e) => {
                defmt::error!(
                    "As3935 setup failed: {} (retrying)",
                    defmt::Debug2Format(&e)
                );
                Timer::after_millis(500).await;
            }
        }
    }

    defmt::info!("As3935 connected!");
}

/// queues a lightning sensor info (0xAAC) frame to go out on CAN
async fn send_lightning_can(interrupt: u8, distance: u8, energy: u32) {
    let msg = cangen::LightningBoardLightningSensorInformation::new()
        .with_interrupt(interrupt)
        .with_distance(distance)
        .with_energy(energy);
    can::OUTGOING.send(msg.to_can_frame()).await;
}

/// converts a Distance object into a raw distance code from the As3935 for CAN
fn distance_code(distance: Distance) -> u8 {
    match distance {
        Distance::Overhead => 1,
        Distance::OutOfRange => 63,
        Distance::Estimate(d) => d.get::<kilometer>() as u8,
    }
}
