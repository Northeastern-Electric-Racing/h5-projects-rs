use units::*;

/// Shunt resistance, in microohms. 0.05 milliohms.
pub(super) const SHUNT_MICROOHMS: Microohms = Microohms::new(50.0);
/// Shunt resistance, in ohms, for the instantaneous readings.
const SHUNT_RESISTANCE_OHMS: Ohms = SHUNT_MICROOHMS.into_ohms();

/// Top resistor of the BATT voltage divider, in ohms.
const BATT_DIVIDER_R1_OHMS: Ohms = Ohms::new(3_600_000.0);
/// Bottom resistor of the BATT voltage divider, in ohms.
const BATT_DIVIDER_R2_OHMS: Ohms = Ohms::new(9_100.0);

/// Top resistor of the TS voltage divider, in ohms.
const TS_DIVIDER_R1_OHMS: Ohms = Ohms::new(3_600_000.0);
/// Bottom resistor of the TS voltage divider, in ohms.
const TS_DIVIDER_R2_OHMS: Ohms = Ohms::new(4_530.0);

/// The chip's 1.25 V reference, in volts.
///
/// Excites the shunt thermistor divider, and is the negative reference for the TS channel
/// (`VS2 = VREF1P25` in CFGA).(
const VREF1P25_VOLTS: Volts = Volts::new(1.25);

/// Series resistor feeding the shunt thermistor from VREF1P25, in ohms.
const THERMISTOR_DIVIDER_OHMS: Ohms = Ohms::new(10_000.0);
/// Shunt thermistor nominal resistance at [`THERMISTOR_T0_KELVIN`], in ohms.
const THERMISTOR_R0_OHMS: Ohms = Ohms::new(10_000.0);
/// Shunt thermistor beta coefficient.
const THERMISTOR_BETA: Kelvin = Kelvin::new(3380.0);
/// Reference temperature for the thermistor beta equation, in kelvin.
const THERMISTOR_T0_KELVIN: Kelvin = Kelvin::new(298.0);

/// Re-signs a reading so that **positive means discharge**.
pub(super) const fn discharge_positive(raw_shunt_microvolts: Microvolts) -> Microvolts {
    raw_shunt_microvolts.neg()
}

/// Pack current, from the shunt voltage the I1ADC measured (`Current1::as_microvolts()`).
pub fn pack_current(shunt_microvolts: Microvolts) -> Microamps {
    let shunt_volts = discharge_positive(shunt_microvolts);
    shunt_volts / SHUNT_RESISTANCE_OHMS
}

/// BATT voltage, from the VB1ADC reading at the divider tap.
pub fn batt_voltage(tap_microvolts: Microvolts) -> Volts {
    let tap_volts = tap_microvolts.into_volts();
    let batt_volts = (BATT_DIVIDER_R1_OHMS + BATT_DIVIDER_R2_OHMS) * (tap_volts / BATT_DIVIDER_R2_OHMS);
    batt_volts
}

/// Tractive-system voltage, from `Voltages1A::v2a` -- channel V2 on the V1ADC.
///
/// The divider's bottom sits on VREF1P25, not ground, so the reference is added back.
///
/// Not `Voltages2A::v2b`: that is the same pin on the V2ADC at -85 uV per code.
pub fn ts_voltage(tap_microvolts: Microvolts) -> Volts {
    let tap_volts = tap_microvolts.into_volts();
    let ts_volts = ((TS_DIVIDER_R1_OHMS + TS_DIVIDER_R2_OHMS) * (tap_volts / TS_DIVIDER_R2_OHMS)) + VREF1P25_VOLTS;
    ts_volts
}

/// Resistance of the shunt thermistor, from the V1ADC reading at the divider tap.
///
/// The network is VREF1P25 through [`THERMISTOR_DIVIDER_OHMS`] into the thermistor to ground,
/// with the channel measuring the midpoint against SGND (`VS7 = SGND` in CFGA).
fn shunt_thermistor_resistance(tap_microvolts: Microvolts) -> Ohms {
    let tap_volts = tap_microvolts.into_volts();
    let therm_res = (THERMISTOR_DIVIDER_OHMS * tap_volts) / (VREF1P25_VOLTS - tap_volts);
    therm_res
}

/// Shunt temperature, from `Voltages1C::v7a` -- channel V7 on the V1ADC.
///
/// Beta equation: `T = (T0 * B) / (T0 * ln(R / R0) + B)`, in kelvin, converted to celsius.
pub fn shunt_temperature(tap_microvolts: Microvolts) -> Celsius {
    // u_TODO theres probably some way to do this whole chain of calcs and such in const
    let resistance = shunt_thermistor_resistance(tap_microvolts);
    let ln_ratio = libm::logf(resistance / THERMISTOR_R0_OHMS);
    let kelvin = THERMISTOR_T0_KELVIN / (1.0 + (THERMISTOR_T0_KELVIN / THERMISTOR_BETA) * ln_ratio);
    kelvin.into_celsius()
}
