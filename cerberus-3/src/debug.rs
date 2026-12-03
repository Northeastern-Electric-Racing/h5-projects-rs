//! Drives the debug LEDs and the onboard user button, plus an optional executor
//! latency canary (`latency` feature).

use defmt::{info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::{Peri, bind_interrupts, exti::ExtiInput};
use embassy_stm32::{interrupt, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer};

bind_interrupts!(
    struct Irqs {
        EXTI2 => embassy_stm32::exti::InterruptHandler<interrupt::typelevel::EXTI2>;
    }
);

const LED_COMMAND_QUEUE_SIZE: usize = 4;

#[derive(Clone, Copy)]
enum LedCommand {
    RedOn,
    RedOff,
    GreenOn,
    GreenOff,
}
static LED_COMMANDS: Channel<ThreadModeRawMutex, LedCommand, LED_COMMAND_QUEUE_SIZE> =
    Channel::new();

pub struct DebugResources {
    pub red_led: Peri<'static, peripherals::PE3>,
    pub green_led: Peri<'static, peripherals::PE4>,
    pub button: Peri<'static, peripherals::PE2>,
    pub button_exti: Peri<'static, peripherals::EXTI2>,
}

fn send_led_command(command: LedCommand) {
    if LED_COMMANDS.try_send(command).is_err() {
        warn!("LED command queue full, dropping command");
    }
}

pub fn enable_red_led() {
    send_led_command(LedCommand::RedOn);
}

pub fn enable_green_led() {
    send_led_command(LedCommand::GreenOn);
}

pub fn disable_red_led() {
    send_led_command(LedCommand::RedOff);
}

pub fn disable_green_led() {
    send_led_command(LedCommand::GreenOff);
}

pub fn user_button_pressed() {
    info!("User button pressed.");
}

#[embassy_executor::task]
pub async fn debug_task(resources: DebugResources) {
    let mut red_led = Output::new(resources.red_led, Level::Low, Speed::Low);
    let mut green_led = Output::new(resources.green_led, Level::Low, Speed::Low);
    let mut button = ExtiInput::new(resources.button, resources.button_exti, Pull::Up, Irqs);

    loop {
        match select(LED_COMMANDS.receive(), button.wait_for_falling_edge()).await {
            Either::First(command) => match command {
                LedCommand::RedOn => red_led.set_high(),
                LedCommand::RedOff => red_led.set_low(),
                LedCommand::GreenOn => green_led.set_high(),
                LedCommand::GreenOff => green_led.set_low(),
            },
            Either::Second(()) => {
                user_button_pressed();
                Timer::after_millis(50).await; // debounce
            }
        }
    }
}

#[embassy_executor::task]
pub async fn latency_canary_task() {
    const PERIOD: Duration = Duration::from_millis(1);
    const REPORT: Duration = Duration::from_secs(1);

    let mut max_late = Duration::from_ticks(0);
    let mut over_1ms: u32 = 0;
    let mut samples: u32 = 0;
    let mut last_report = Instant::now();

    loop {
        let target = Instant::now() + PERIOD;
        Timer::at(target).await;
        let late = Instant::now().saturating_duration_since(target);

        samples += 1;
        if late > max_late {
            max_late = late;
        }
        if late > Duration::from_millis(1) {
            over_1ms += 1;
        }

        if last_report.elapsed() >= REPORT {
            info!(
                "canary: max_late={}us over_1ms={}/{}",
                max_late.as_micros(),
                over_1ms,
                samples
            );
            max_late = Duration::from_ticks(0);
            over_1ms = 0;
            samples = 0;
            last_report = Instant::now();
        }
    }
}
