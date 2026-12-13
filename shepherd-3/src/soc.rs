//! State-of-charge estimation from the shunt's accumulated windows.
#![cfg_attr(not(defmt_monitor), allow(dead_code))]

use embassy_time::{Duration, Instant};
use crate::helpers::stamped::{Observed, ObservedCell, Stamped};
use crate::hv_plate::{self, Measurement};
use crate::units::{Ratio, Voltage};

/// 3p of 5 Ah cells, in microcoulombs
const CAPACITY_MICROCOULOMBS: i64 = 5 * 3 * 3600 * 1_000_000;
/// How stale a snapshot may be and still be referenced off. Asks whether the OCV tracker is still publishing, not how long the pack has sat.
const SEED_MAX_AGE: Duration = Duration::from_secs(1);
/// If wheen seeding we see a `drift` larger than this we will print that using `info!`
const NOTABLE_DRIFT: f32 = 0.01;

fn soc_from_ocv(ocv: Voltage) -> Option<f32> {
    use uom::si::electric_potential::volt;

    let v = ocv.get::<volt>();
    if !(2.5..=4.2).contains(&v) {
        return None;
    }

    // Calculated based on cell discharge graph and fit to 5th degree and approximated using Horner Form.
    let soc = ((((-0.0179218 * v + 0.0830236) * v + 0.905277) * v - 7.43367) * v + 18.7306) * v - 16.0039;
    Some(soc.clamp(0.0, 1.0))
}

/// An `soc` reading taken when the count stood at `microcoulombs`.
#[derive(Copy, Clone)]
struct Reference {
    soc: f32,
    microcoulombs: i64,
}

impl Reference {
    fn soc_at(&self, microcoulombs: i64) -> f32 {
        let moved = microcoulombs - self.microcoulombs;
        (self.soc - moved as f32 / CAPACITY_MICROCOULOMBS as f32).clamp(0.0, 1.0)
    }
}

/// Does plain coulomb counting referenced to an open-circuit voltage to estimate SOC.
struct Counter {
    microcoulombs: i64,
    reference: Option<Reference>,
    soc: Option<f32>,
    drift: f32,
    seeded_from: Option<Instant>,
    /// When the last reference was taken. Reported, so a reader can tell how stale the anchor is.
    last_seed_at: Option<Instant>,
    /// Whether the last snapshot was rejected, so a pack sitting outside the curve says so once.
    ocv_out_of_range: bool,
}

impl Counter {
    const fn new() -> Self {
        Self {
            microcoulombs: 0,
            reference: None,
            soc: None,
            drift: 0.0,
            seeded_from: None,
            last_seed_at: None,
            ocv_out_of_range: false,
        }
    }

    fn accumulate(&mut self, measurement: &Measurement) {
        self.microcoulombs += measurement.charge_microcoulombs;
        if self.reference.is_some() {
            self.calculate_soc();
        }
    }

    /// Latches a [`Reference`] at the current total, once per OCV snapshot. A rested pack keeps
    /// publishing fresh ones, and each is a better-relaxed anchor than the last, so each is taken.
    fn seed(&mut self, now: Instant, reading: Stamped<Voltage>) {
        // Already referenced off this snapshot, which also stops a stale one being re-used once the stamp stops advancing.
        if self.seeded_from == Some(reading.at()) {
            return;
        }

        let Some(min_cell_ocv) = reading.fresh(SEED_MAX_AGE) else {
            return;
        };

        // Every rested snapshot comes through here, so this is edged rather than repeated.
        let Some(soc_seed) = soc_from_ocv(min_cell_ocv) else {
            if !self.ocv_out_of_range {
                self.ocv_out_of_range = true;
                defmt::warn!("HvPlate: soc: rejected an OCV seed outside the curve's valid range; the count is still running on its last reference.");
            }
            return;
        };
        self.ocv_out_of_range = false;

        let first_reference = self.reference.is_none();
        self.drift = self.soc.map_or(0.0, |counted| counted - soc_seed);
        self.seeded_from = Some(reading.at());
        self.last_seed_at = Some(now);
        self.reference = Some(Reference { soc: soc_seed, microcoulombs: self.microcoulombs });
        self.calculate_soc();

        // Routine references are covered by the `Soc/*` monitors; this is for the ones that mean something.
        if first_reference || self.drift.abs() >= NOTABLE_DRIFT {
            defmt::info!("HvPlate: soc: referenced at {} from an OCV taken {} ms ago; drift {}.", soc_seed, reading.age().as_millis(), self.drift);
        }
    }

    fn calculate_soc(&mut self) {
        self.soc = self.reference.map(|reference| reference.soc_at(self.microcoulombs));
    }

    /// Net charge since boot. Positive is discharge. Never reset
    const fn cc_microcoulombs(&self) -> i64 {
        self.microcoulombs
    }

    /// `None` until an OCV has seeded the count.
    const fn state_of_charge(&self) -> Option<f32> {
        self.soc
    }

    /// `drift = coulomb_counting - from_ocv`, so positive means the count is reading higher than the pack really is.
    const fn drift(&self) -> f32 {
        self.drift
    }

    fn secs_since_seed(&self, now: Instant) -> Option<f32> {
        Some(now.saturating_duration_since(self.last_seed_at?).as_millis() as f32 / 1000.0)
    }
}

/// State of SOC estimator.
#[derive(Copy, Clone)]
pub enum Estimate {
    /// No OCV has seeded the estimator yet.
    Unseeded,
    /// Seeded estimate
    Seeded { soc: Ratio, drift: f32 },
}

impl Estimate {
    /// State of charge, or `None` while [`Unseeded`](Self::Unseeded).
    pub const fn soc(self) -> Option<Ratio> {
        match self {
            Self::Seeded { soc, .. } => Some(soc),
            Self::Unseeded => None,
        }
    }

    /// Drift from the coulomb counting to directly from OCV, so positive means we are reading higher SOC than from OCV.
    /// `None` while[`Unseeded`](Self::Unseeded)
    pub const fn drift(self) -> Option<f32> {
        match self {
            Self::Seeded { drift, .. } => Some(drift),
            Self::Unseeded => None,
        }
    }
}

static ESTIMATE: ObservedCell<Estimate> = ObservedCell::new();

/// Current SOC estimate. `None` until the task has published once, which is liveness and not the
/// same as [`Estimate::Unseeded`]: a stalled estimator and a running but unseeded one differ.
pub fn estimate() -> Observed<Estimate> {
    ESTIMATE.latest()
}

#[embassy_executor::task]
pub async fn soc_task() {
    let mut counter = Counter::new();

    let mut window_recv = hv_plate::shunt_window().receiver().expect("soc: shunt window watch has no receiver slot left.");

    loop {
        // One wake per closed accumulator window
        let measurement = window_recv.changed().await.get();

        let ocv_seed = crate::ocv::ocv().try_partial_get(|snapshot| Stamped::new(snapshot.get().stats.min.value(), snapshot.at()));

        if measurement.calibrated {
            counter.accumulate(&measurement);
        }

        if let Some(reading) = ocv_seed {
            #[cfg(not(feature = "hil"))]
            counter.seed(Instant::now(), reading);

            #[cfg(feature = "hil")]
            if let Some(now) = crate::hil::sim_time::now() {
                counter.seed(now, reading);
            }
        }

        let estimate = counter.state_of_charge().and_then(crate::units::Ratio::from_ratio).map_or(Estimate::Unseeded, |soc| Estimate::Seeded { soc, drift: counter.drift() });

        ESTIMATE.publish(estimate, Instant::now());

        #[cfg(defmt_monitor)]
        {
            defmt_monitor::monitor!("Soc/Measurement/StateOfCharge", desc = "State of charge 0..1. NaN until an open-circuit voltage has seeded the count -- the estimate does not exist yet, rather than being zero.", "{=f32}", counter.state_of_charge().unwrap_or(f32::NAN));
            defmt_monitor::monitor!("Soc/Measurement/CC", desc = "The datasheet's CC: net charge moved since boot, in microcoulombs. Positive is discharge. Never reset -- not by a chip restart, not by a reseed.", "{=i64}", counter.cc_microcoulombs());
            defmt_monitor::monitor!("Soc/Measurement/Drift", desc = "Gap the last accepted OCV found against the coulomb count, in state of charge. Positive means the OCV read higher. Holds until the next reference rather than being wiped by one taken moments later.", "{=f32}", counter.drift());
            #[cfg(not(feature = "hil"))]
            let secs_since_seed = counter.secs_since_seed(Instant::now());
            #[cfg(feature = "hil")]
            let secs_since_seed = crate::hil::sim_time::now().and_then(|now| counter.secs_since_seed(now));
            defmt_monitor::monitor!(
                "Soc/Measurement/SecsSinceSeed",
                desc = "Seconds since the count last referenced itself off an OCV. Near zero while the pack rests, since every fresh snapshot re-references it; climbs for as long as the pack stays loaded, which is how stale the anchor the SOC rests on has become. NaN until the first reference, and under HIL until simulation time is available.",
                "{=f32}",
                secs_since_seed.unwrap_or(f32::NAN)
            );
        }
    }
}
