//! Handles sending and receiving data from the motor controller over CAN.
//! Also holds the buffer to smooth out acceleration and regen commands.

use core::f32::consts::PI;
use core::sync::atomic::{AtomicBool, AtomicU16};
use cangen::ToCanFrame;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_time::Duration;
use uom::ConstZero;
use uom::si::electric_current::ampere;
use uom::si::f32::{AngularVelocity, Torque, Velocity};
use uom::si::f32::{ElectricCurrent, Length, ThermodynamicTemperature as Temperature};
use uom::si::length::inch;
use uom::si::torque::newton_meter;

use crate::can;
const MOTOR_TEMP_SENSOR_MAX: f32 = 125.0;
const MOTOR_TEMP_SENSOR_FAULT_TIMEOUT: Duration = Duration::from_secs(5);
const MOTOR_TEMP_SENSOR_PERIOD: Duration = Duration::from_millis(100);

static MOTOR_TEMP: AtomicU16 = AtomicU16::new(0);
static CONTROLLER_TEMP: AtomicU16 = AtomicU16::new(0);
static MOTOR_TEMP_SENSOR_FAULT: AtomicBool = AtomicBool::new(false);
pub const SAMPLES: usize = 3;
pub const POLE_PAIRS: f32 = 10.0;
pub const GEAR_RATIO: f32 = 39.0 / 13.0;
pub const KT: f32 = 0.61;
pub const TIRE_DIAMETER_INCHES: f32 = 16.0;

pub struct DtiState {
    rpm: AngularVelocity,
    ac_current: ElectricCurrent,
    dc_current: ElectricCurrent,
    controller_temp: Temperature,
    motor_temp: Temperature,
}
impl DtiState {
    pub const fn new() -> Self {
        Self {
            rpm: AngularVelocity::ZERO,
            ac_current: ElectricCurrent::ZERO,
            dc_current: ElectricCurrent::ZERO,
            controller_temp: Temperature::ZERO,
            motor_temp: Temperature::ZERO,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct FilterState {
    pub torque_buf: [f32; SAMPLES],
    pub torque_idx: usize,
    pub regen_buf: [f32; SAMPLES],
    pub regen_idx: usize,
}

impl FilterState {
    pub const fn new() -> Self {
        Self {
            torque_buf: [0.0; SAMPLES],
            torque_idx: 0,
            regen_buf: [0.0; SAMPLES],
            regen_idx: 0,
        }
    }

    /// Store a torque sample and return the average of the buffer.
    pub fn push_torque(&mut self, sample: f32) -> f32 {
        self.torque_buf[self.torque_idx] = sample;
        self.torque_idx = (self.torque_idx + 1) % SAMPLES;
        self.torque_buf.iter().sum::<f32>() / SAMPLES as f32
    }

    /// Store a regen sample and return the average of the buffer.
    pub fn push_regen(&mut self, sample: f32) -> f32 {
        self.regen_buf[self.regen_idx] = sample;
        self.regen_idx = (self.regen_idx + 1) % SAMPLES;
        self.regen_buf.iter().sum::<f32>() / SAMPLES as f32
    }
}

/// Shared filter state, initialised to zero.
pub static FILTER_STATE: BlockingMutex<ThreadModeRawMutex, FilterState> = BlockingMutex::new(FilterState::new());

/// Shared DTI state, initialised to zero.
pub static DTI_STATE: BlockingMutex<ThreadModeRawMutex, DtiState> = BlockingMutex::new(DtiState::new());

pub async fn set_torque(torque: Torque) {
    let tq = torque.get::<newton_meter>();
    let mut average = FILTER_STATE.lock().await.push_torque(tq);

    if tq == 0.0 {
        average = 0.0;
    }

    let ac_current = average / KT * 1.414; //1.414 is the sqrt of 2

    can::OUTGOING
        .send(
            cangen::DriveEnableCommand::new()
                .with_drive_enable(!cfg!(feature = "tsms_overide") as u8)
                .to_can_frame(),
        )
        .await;
    can::OUTGOING
        .send(
            cangen::AcCurrentCommand::new()
                .with_current_target_ac(ac_current)
                .to_can_frame(),
        )
        .await;
}

pub async fn set_regen(regen: ElectricCurrent) {
    let rg = regen.get::<ampere>();
    let average = FILTER_STATE.lock().await.push_regen(rg);

    can::OUTGOING
        .send(
            cangen::DriveEnableCommand::new()
                .with_drive_enable(!cfg!(feature = "tsms_overide") as u8)
                .to_can_frame(),
        )
        .await;
    can::OUTGOING
        .send(
            cangen::BrakeCurrentCommand::new()
                .with_brake_ac_current(average)
                .to_can_frame(),
        )
        .await;
}

pub async fn get_rpm() -> AngularVelocity {
    DTI_STATE.lock().await.rpm
}

pub async fn get_ac_current() -> ElectricCurrent {
    DTI_STATE.lock().await.ac_current
}

pub async fn get_dc_current() -> ElectricCurrent {
    DTI_STATE.lock().await.dc_current
}

pub async fn get_controller_temp() -> Temperature {
    DTI_STATE.lock().await.controller_temp
}

pub async fn get_motor_temp() -> Temperature {
    DTI_STATE.lock().await.motor_temp
}

pub async fn get_velocity() -> Velocity {
    let circumference_m = Length::new::<inch>(TIRE_DIAMETER_INCHES) * PI;
    circumference_m * get_rpm().await / GEAR_RATIO / 60.0
}

pub async fn set_rpm(rpm: AngularVelocity) {
    DTI_STATE.lock().await.rpm = rpm
}

pub async fn set_ac_current(ac_current: ElectricCurrent) {
    DTI_STATE.lock().await.ac_current = ac_current
}

pub async fn set_dc_current(dc_current: ElectricCurrent) {
    DTI_STATE.lock().await.dc_current = dc_current
}

pub async fn set_controller_temp(controller_temp: Temperature) {
    DTI_STATE.lock().await.controller_temp = controller_temp
}

pub async fn set_motor_temp(motor_temp: Temperature) {
    DTI_STATE.lock().await.motor_temp = motor_temp
}
