use uom::si::ratio::ratio;
use uom::si::thermodynamic_temperature::kelvin;

use crate::units::{Current, Resistance, Temperature, Voltage};

/// Shunt resistance. u_TODO: replace with a bench measurement of the installed part.
pub const SHUNT_RESISTANCE: Resistance = Resistance::from_microohms(50.0_f32);

/// Top resistor of the BATT voltage divider.
const BATT_DIVIDER_R1: Resistance = Resistance::from_ohms(3_600_000.0_f32);
/// Bottom resistor of the BATT voltage divider.
const BATT_DIVIDER_R2: Resistance = Resistance::from_ohms(9_100.0_f32);

/// Top resistor of the TS voltage divider.
const TS_DIVIDER_R1: Resistance = Resistance::from_ohms(3_600_000.0_f32);
/// Bottom resistor of the TS voltage divider.
const TS_DIVIDER_R2: Resistance = Resistance::from_ohms(4_530.0_f32);

/// The chip's 1.25 V reference. Excites the thermistor divider and is the TS channel's negative reference (`VS2 = VREF1P25` in CFGA).
const VREF1P25: Voltage = Voltage::from_volts(1.25_f32);

/// Series resistor feeding the shunt thermistor from VREF1P25.
const THERMISTOR_DIVIDER: Resistance = Resistance::from_kiloohms(10.0_f32);
/// Shunt thermistor nominal resistance at [`THERMISTOR_T0`].
const THERMISTOR_R0: Resistance = Resistance::from_kiloohms(10.0_f32);
/// Shunt thermistor beta coefficient, in kelvin.
const THERMISTOR_BETA: f32 = 3380.0_f32;
/// Reference temperature for the thermistor beta equation.
const THERMISTOR_T0: Temperature = Temperature::from_kelvin(298.0_f32);

/// Re-signs a reading so that **positive means discharge**.
const fn discharge_positive(raw_shunt_microvolts: i32) -> i32 {
    -raw_shunt_microvolts
}

/// Summed shunt voltage, in microvolts, from `AccumulatedCurrent1::as_microvolts()`. Stays an integer sum so the calibrator can subtract its offset exactly.
pub const fn summed_shunt_microvolts(raw_sum_microvolts: i32) -> i32 {
    discharge_positive(raw_sum_microvolts)
}

/// Pack current, from the shunt voltage the I1ADC measured (`Current1::as_microvolts()`).
pub fn pack_current(shunt_microvolts: i32) -> Current {
    Voltage::from_microvolts(discharge_positive(shunt_microvolts) as f32) / SHUNT_RESISTANCE
}

/// BATT voltage, from the VB1ADC reading at the divider tap.
pub fn batt_voltage(tap_microvolts: i32) -> Voltage {
    let tap = Voltage::from_microvolts(tap_microvolts as f32);
    tap * ((BATT_DIVIDER_R1 + BATT_DIVIDER_R2) / BATT_DIVIDER_R2)
}

/// Tractive-system voltage, from `Voltages1A::v2a` -- channel V2 on the V1ADC. The divider's bottom sits on VREF1P25, not ground, so the reference is added back.
/// Not `Voltages2A::v2b`: that is the same pin on the V2ADC at -85 uV per code.
pub fn ts_voltage(tap_microvolts: i32) -> Voltage {
    let tap = Voltage::from_microvolts(tap_microvolts as f32);
    tap * ((TS_DIVIDER_R1 + TS_DIVIDER_R2) / TS_DIVIDER_R2) + VREF1P25
}

/// Resistance of the shunt thermistor: VREF1P25 through [`THERMISTOR_DIVIDER`] into the thermistor to ground, measured at the midpoint against SGND (`VS7 = SGND`).
fn shunt_thermistor_resistance(tap_microvolts: i32) -> Resistance {
    let tap = Voltage::from_microvolts(tap_microvolts as f32);
    THERMISTOR_DIVIDER * (tap / (VREF1P25 - tap))
}

/// Shunt temperature, from `Voltages1C::v7a` -- channel V7 on the V1ADC. Beta equation: `T = (T0 * B) / (T0 * ln(R / R0) + B)`.
pub fn shunt_temperature(tap_microvolts: i32) -> Temperature {
    let t0 = THERMISTOR_T0.get::<kelvin>();
    let log_r = libm::logf((shunt_thermistor_resistance(tap_microvolts) / THERMISTOR_R0).get::<ratio>());

    Temperature::from_kelvin((t0 * THERMISTOR_BETA) / (t0 * log_r + THERMISTOR_BETA))
}
