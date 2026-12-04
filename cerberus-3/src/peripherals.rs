//! Reads the SHT30 temperature/humidity sensor on I2C2 (which also drives the LV
//! box fan PWM) and the LSM6DSV16X IMU on SPI2. Readings go out over CAN, and the
//! IMU's also go over Ethernet.

use cangen::ToCanFrame;
use defmt::{debug, warn};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Peri, bind_interrupts, dma, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Delay, Duration, Ticker, Timer};
use embedded_sht3x::{Repeatability::Medium, Sht3x, Status, Temperature};
use lsm6dsv16x_ner::mdps::millidegree_per_second;
use lsm6dsv16x_ner::{NerLsm6dsv16x, milligravity};
use uom::si::f32::{Ratio, ThermodynamicTemperature};
use uom::si::ratio::percent;
use uom::si::thermodynamic_temperature::degree_celsius;

use crate::ethernet::Topic;
use crate::{can, ethernet, faults};

const SHT30_ADDRESS: u8 = 0x44;
const TEMP_POLL_INTERVAL: Duration = Duration::from_millis(1000);
const IMU_POLL_INTERVAL: Duration = Duration::from_millis(100);
const IMU_SPI_FREQUENCY: Hertz = Hertz::mhz(2);

bind_interrupts!(struct Irqs {
    GPDMA1_CHANNEL2 => dma::InterruptHandler<peripherals::GPDMA1_CH2>;
    GPDMA1_CHANNEL3 => dma::InterruptHandler<peripherals::GPDMA1_CH3>;
    I2C2_EV => embassy_stm32::i2c::EventInterruptHandler<peripherals::I2C2>;
    I2C2_ER => embassy_stm32::i2c::ErrorInterruptHandler<peripherals::I2C2>;
});

pub struct I2C2Resources {
    pub i2c: Peri<'static, peripherals::I2C2>,
    pub scl: Peri<'static, peripherals::PF1>,
    pub sda: Peri<'static, peripherals::PF0>,
}

/// LSM6DSV16X IMU on SPI2 (pinout from Cerberus-2.0.ioc).
pub struct SPI2Resources {
    pub spi: Peri<'static, peripherals::SPI2>,
    pub sck: Peri<'static, peripherals::PA12>,
    pub mosi: Peri<'static, peripherals::PG1>,
    pub miso: Peri<'static, peripherals::PB14>,
    pub cs: Peri<'static, peripherals::PB9>,
    pub tx_dma: Peri<'static, peripherals::GPDMA1_CH2>,
    pub rx_dma: Peri<'static, peripherals::GPDMA1_CH3>,
}

pub struct TempSensor<'a> {
    sensor: Sht3x<&'a mut I2c<'static, Async, Master>, Delay>,
    temperature: ThermodynamicTemperature,
    humidity: Ratio,
}

impl TempSensor<'_> {
    async fn sht30_init(&mut self) {
        self.sensor.repeatability = Medium;
        self.poll_temperature_and_humidity().await; //get initial reading
    }

    async fn toggle_heater(&mut self, enable: bool) {
        if let Ok(status) = self.sensor.get_status().await {
            if !status.intersects(Status::HEATER)
                && enable
                && self.sensor.enable_heater().await.is_err()
            {
                debug!("Sht30 heater enable failed");
            } else if status.intersects(Status::HEATER)
                && !enable
                && self.sensor.disable_heater().await.is_err()
            {
                debug!("Sht30 heater disable failed");
            }
        }
    }

    async fn poll_temperature_and_humidity(&mut self) {
        if let Ok(value) = self.sensor.single_measurement().await {
            self.temperature = ThermodynamicTemperature::new::<degree_celsius>(
                value.temperature.celsius().value(),
            );
            self.humidity = Ratio::new::<percent>(value.relative_humidity.value());
        } else {
            faults::trigger_fault(faults::Fault::ONBOARD_TEMP_FAULT);
        }
    }
}

#[embassy_executor::task]
pub async fn i2c_peripherals_task(r: I2C2Resources) {
    let mut ticker = Ticker::every(TEMP_POLL_INTERVAL);

    let mut i2c = I2c::new_no_dma(
        r.i2c,
        r.scl,
        r.sda,
        Irqs,
        embassy_stm32::i2c::Config::default(),
    );

    //initialization will loop until successful
    let sensor_init = loop {
        if let Ok(s) = Sht3x::new(&mut i2c, SHT30_ADDRESS, Delay).await {
            break s;
        } else {
            warn!("Sht30 init failed, retrying");
        }
        ticker.next().await;
    };

    let mut temp_sensor: TempSensor = TempSensor {
        sensor: sensor_init,
        temperature: ThermodynamicTemperature::new::<degree_celsius>(0.0),
        humidity: Ratio::new::<percent>(0.0),
    };
    temp_sensor.sht30_init().await;

    loop {
        ticker.next().await;

        temp_sensor.poll_temperature_and_humidity().await;
        let temperature = temp_sensor.temperature.get::<degree_celsius>();
        let humidity = temp_sensor.humidity.get::<percent>();
        if (temperature, humidity) == (0.0, 0.0) {
            continue;
        }

        can::send_outgoing(
            cangen::TemperatureSensor::new()
                .with_vcu_temperature(temperature)
                .with_vcu_humidity(humidity)
                .to_can_frame(),
        );

        let pwm = (temperature - 20f32) / (40f32 - 20f32) * 100f32; // 20-40C maps to 0-100% PWM

        can::send_outgoing(
            cangen::LvBoxFanPwm::new()
                .with_fan_pwm_percentage(pwm.clamp(0.0, 100.0) as u8)
                .to_can_frame(),
        );
    }
}

/// Brings up SPI2 and runs the IMU driver, which sends accelerometer and gyro
/// frames to [`can::OUTGOING`].
#[embassy_executor::task]
pub async fn spi_peripherals_task(r: SPI2Resources) -> ! {
    let mut config = spi::Config::default();
    config.mode = spi::MODE_0;
    config.frequency = IMU_SPI_FREQUENCY;

    let spi = Spi::new(
        r.spi, r.sck, r.mosi, r.miso, r.tx_dma, r.rx_dma, Irqs, config,
    );
    let bus: Mutex<ThreadModeRawMutex, Spi<'static, Async, spi::mode::Master>> = Mutex::new(spi);

    let cs = Output::new(r.cs, Level::High, Speed::VeryHigh);
    let delay: Delay = Delay {};
    let mut imu = NerLsm6dsv16x::new(SpiDevice::new(&bus, cs), delay);

    while imu.init().await.is_err() {
        warn!("IMU init failed, retrying");
        faults::trigger_fault(faults::Fault::IMU_ACCEL_FAULT);
        faults::trigger_fault(faults::Fault::IMU_GYRO_FAULT);

        Timer::after_millis(1000).await;
    }

    let mut ticker = Ticker::every(IMU_POLL_INTERVAL);
    loop {
        if let Some(accel) = imu.get_accel().await {
            let (x, y, z) = (
                accel.x.get::<milligravity>(),
                accel.y.get::<milligravity>(),
                accel.z.get::<milligravity>(),
            );

            can::send_outgoing(
                cangen::ImuAccelerometer::new()
                    .with_imu_accelerometer_x(x)
                    .with_imu_accelerometer_y(y)
                    .with_imu_accelerometer_z(z)
                    .to_can_frame(),
            );

            ethernet::try_publish(Topic::Acceleration, [x, y, z]);
        } else {
            faults::trigger_fault(faults::Fault::IMU_ACCEL_FAULT);
        }

        if let Some(ang_vel) = imu.get_angular_vel().await {
            let (x, y, z) = (
                ang_vel.roll_rate.get::<millidegree_per_second>(),
                ang_vel.pitch_rate.get::<millidegree_per_second>(),
                ang_vel.yaw_rate.get::<millidegree_per_second>(),
            );

            can::send_outgoing(
                cangen::ImuGyro::new()
                    .with_imu_gyro_x(x)
                    .with_imu_gyro_y(y)
                    .with_imu_gyro_z(z)
                    .to_can_frame(),
            );

            ethernet::try_publish(Topic::Gyro, [x, y, z]);
        } else {
            faults::trigger_fault(faults::Fault::IMU_GYRO_FAULT);
        }

        ticker.next().await;
    }
}
