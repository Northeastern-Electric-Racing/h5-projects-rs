//! Open-circuit cell voltages, latched once the pack has rested.

use embassy_time::{Duration, Instant};

use crate::helpers::deadline::Deadline;
use crate::helpers::stamped::Stamped;
use crate::helpers::startup_cell::{StartupCell, UnwriteableStartupCell};
use crate::pack::analyzer::CriticalCellValue;
use crate::segments::{CellId, ChipId, IndexByCell, IndexByChip, IndexBySegment, NUM_CELLS_PER_SEGMENT, NUM_CELLS_TOTAL};
use crate::units::{Current, Voltage, volt};
use crate::pack::Source;

/// Below this the pack counts as unloaded.
const OCV_CURR_THRESH: Current = Current::from_amps(0.5_f32);

/// How long the pack has to stay unloaded before its cell voltages count as open-circuit.
const OCV_TIMER_DURATION: Duration = Duration::from_millis(1500);

/// Kept apart from the per-cell array so a reader after one number copies less.
#[derive(Copy, Clone)]
pub struct OcvStats {
    pub max: CriticalCellValue<Voltage>,
    pub min: CriticalCellValue<Voltage>,
    pub avg: Voltage,
    pub delta: Voltage,
    pub pack: Voltage,
    pub segment_total_volts: IndexBySegment<Voltage>,
    pub segment_average_volts: IndexBySegment<Voltage>,
}

impl OcvStats {
    /// Sentinel values for a reader that runs before the first snapshot.
    pub fn empty() -> Self {
        Self {
            max: CriticalCellValue::new(Voltage::new::<volt>(f32::MIN), ChipId::Chip0, CellId::Cell1),
            min: CriticalCellValue::new(Voltage::new::<volt>(f32::MAX), ChipId::Chip0, CellId::Cell1),
            avg: Voltage::new::<volt>(f32::MIN),
            delta: Voltage::new::<volt>(f32::MIN),
            pack: Voltage::new::<volt>(f32::MIN),
            segment_total_volts: IndexBySegment::from_fn(|_| Voltage::new::<volt>(f32::MIN)),
            segment_average_volts: IndexBySegment::from_fn(|_| Voltage::new::<volt>(f32::MIN)),
        }
    }
}

/// The latched snapshot, stamped with when the analyzer published those cells.
#[derive(Copy, Clone)]
pub struct OcvData {
    pub open_cell_voltage: IndexByChip<IndexByCell<Voltage>>,
    pub stats: OcvStats,
}

static OCV: StartupCell<Stamped<OcvData>> = StartupCell::new();

/// The stamp stops advancing once the pack leaves rest, so a reader using it as evidence should go through [`Stamped::fresh`].
pub fn ocv() -> &'static UnwriteableStartupCell<Stamped<OcvData>> {
    OCV.to_unwriteable()
}

fn store(data: OcvData, settled_at: Instant) {
    OCV.set(Stamped::new(data, settled_at))
}

/// Holds the snapshot and the rest-detection state between wakes.
struct Tracker {
    open_cell_voltage: IndexByChip<IndexByCell<Voltage>>,
    stats: OcvStats,
    /// Whether the last look found the pack unloaded. Reported, not acted on.
    rest_allowed: bool,
    /// Deadline after which the pack has been unloaded long enough to snapshot.
    rest_timer: Option<Deadline>,
    /// MCU time the rest timer started; under `hil` the deadline runs on sim time instead.
    rest_started_at: Option<Instant>,
    /// Whether we are still waiting for the first plausible cell voltage to seed the snapshot.
    is_first_reading: bool,
}

impl Tracker {
    fn new() -> Self {
        Self {
            open_cell_voltage: IndexByChip::from_fn(|_| IndexByCell::from_fn(|_| Voltage::new::<volt>(f32::MIN))),
            stats: OcvStats::empty(),
            rest_allowed: false,
            rest_timer: None,
            rest_started_at: None,
            is_first_reading: true,
        }
    }

    /// Judges whether the pack is at rest and, if it is, latches a snapshot and publishes it. The first-reading seed bypasses the timer.
    fn observe(&mut self) {
        use crate::pack::analyzer;

        // A CAN reporter measures its own branch, not the pack.
        let Some(sourced) = crate::pack::pack_current_by_policy(&Source::PLATE_FIRST) else {
            self.leave_rest();
            return;
        };
        let pack_current = sourced.value.get();

        let ocv_update_allowed: bool = { pack_current.abs() < OCV_CURR_THRESH && crate::charging::charger_output_disabled() && !crate::charging::are_we_actively_balancing().as_bool() };
        self.rest_allowed = ocv_update_allowed;

        let mut seed = false;

        if self.is_first_reading {
            let last_cell: Option<Voltage> = analyzer::analyzer().try_partial_get(|holder| holder.data.corrected_cell_voltages[ChipId::last()][CellId::last()]);

            if let Some(last_cell) = last_cell
                && last_cell > Voltage::from_volts(1.0_f32)
                && last_cell < Voltage::from_volts(5.0_f32)
            {
                self.is_first_reading = false;
                seed = true;
            }
        }

        // Under HIL the dwell is counted in sim time, so the timer stays cleared until sim time is available.
        #[cfg(not(feature = "hil"))]
        let resting_at = ocv_update_allowed.then(Instant::now);
        #[cfg(feature = "hil")]
        let resting_at = ocv_update_allowed.then(crate::hil::sim_time::now).flatten();

        let mut rest_elapsed = false;
        match resting_at {
            Some(now) => match self.rest_timer {
                Some(deadline) if deadline.past_at(now) => rest_elapsed = true,
                Some(_) => {},
                None => {
                    self.rest_timer = Some(Deadline::expire_after(now, OCV_TIMER_DURATION));
                    self.rest_started_at = Some(Instant::now());
                },
            },
            None => self.leave_rest(),
        }

        if !seed && !rest_elapsed {
            return;
        }

        let Some((corrected, measured_at)) = analyzer::analyzer().try_partial_get(|holder| (holder.data.corrected_cell_voltages, holder.last_updated)) else {
            return;
        };
        // Cells the analyzer published before rest began were still under load.
        if !seed && self.rest_started_at.is_some_and(|started| measured_at < started) {
            return;
        }
        self.open_cell_voltage = corrected;
        self.recalculate();

        store(OcvData { open_cell_voltage: self.open_cell_voltage, stats: self.stats }, measured_at);
    }

    fn leave_rest(&mut self) {
        self.rest_timer = None;
        self.rest_started_at = None;
    }

    /// Recomputes every statistic from the snapshot just latched.
    fn recalculate(&mut self) {
        let mut max = CriticalCellValue::new(Voltage::new::<volt>(f32::MIN), ChipId::Chip0, CellId::Cell1);
        let mut min = CriticalCellValue::new(Voltage::new::<volt>(f32::MAX), ChipId::Chip0, CellId::Cell1);

        let mut total: Voltage = Voltage::new::<volt>(0_f32);
        let mut total_seg: Voltage = Voltage::new::<volt>(0_f32);

        for chip in ChipId::iter() {
            for cell in CellId::iter() {
                let ocv = self.open_cell_voltage[chip][cell];

                if ocv > max.value() {
                    max = CriticalCellValue::new(ocv, chip, cell)
                }

                if ocv < min.value() {
                    min = CriticalCellValue::new(ocv, chip, cell)
                }

                total += ocv;
                total_seg += ocv;
            }

            if chip.is_beta() {
                self.stats.segment_average_volts[chip.segment()] = total_seg / (NUM_CELLS_PER_SEGMENT as f32);
                self.stats.segment_total_volts[chip.segment()] = total_seg;
                total_seg = Voltage::new::<volt>(0_f32);
            }
        }

        self.stats.max = max;
        self.stats.min = min;
        self.stats.avg = total / (NUM_CELLS_TOTAL as f32);
        self.stats.pack = total;
        self.stats.delta = max.value() - min.value();
    }

    /// Reports the two OCV-derived cell faults.
    async fn report_faults(&self) {
        use crate::faults::{self, FaultCommand, PassFailAction};

        if self.is_first_reading {
            return;
        }

        if self.stats.min.value() < Voltage::from_volts(2.5) {
            faults::queue(FaultCommand::CellVoltageTooLow(PassFailAction::NotifyBad)).await;
        } else {
            faults::queue(FaultCommand::CellVoltageTooLow(PassFailAction::NotifyOkay)).await;
        }

        // u_TODO - (note: the separate CellChargeVoltageTooHigh fault from TSECU-Shepherd is combined with CellVoltageTooHigh now, they just check different values depending on state)
        let max = if crate::state_machine::state().is_charging() { Voltage::from_volts(4.2) } else { Voltage::from_volts(4.2) };
        if self.stats.max.value() > max {
            faults::queue(FaultCommand::CellVoltageTooHigh(PassFailAction::NotifyBad)).await;
        } else {
            faults::queue(FaultCommand::CellVoltageTooHigh(PassFailAction::NotifyOkay)).await;
        }
    }
}

mod task {
    use super::*;
    use embassy_futures::select::{Either, select};
    use embassy_time::Ticker;

    use crate::can::{
        self,
        types::{CellVoltage, SegmentAverageVoltages, SegmentTotalVoltages},
    };
    use crate::segments::{SEGMENTS_FRESH_DATA_SIGNAL, SegmentId};

    /// How often rest is re-judged
    const REST_CHECK_PERIOD: Duration = Duration::from_millis(100);

    /// The OCV telemetry, on the segments' cadence.
    async fn report() {
        let stats = ocv().try_partial_get(|snapshot| snapshot.get_ref().stats).unwrap_or_else(OcvStats::empty);

        can::send(
            CellVoltage {
                high_val: stats.max.value().get::<volt>(),
                high_cell: stats.max.cell().as_u8(),
                high_chip: stats.max.chip().as_u8(),
                low_val: stats.min.value().get::<volt>(),
                low_chip: stats.min.chip().as_u8(),
                low_cell: stats.min.cell().as_u8(),
                avg_val: stats.avg.get::<volt>(),
            }
            .as_frame(),
        )
        .await;

        if cfg!(defmt_monitor) {
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/high_val", desc = "Value of highest open cell voltage, in volts.", "{=f32}", stats.max.value().get::<volt>());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/high_cell", desc = "The cell `high_val` was measured from.", "{}", stats.max.cell());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/high_chip", desc = "The chip `high_val` was measured from.", "{}", stats.max.chip());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/low_val", desc = "Value of lowest cell voltage, in volts.", "{=f32}", stats.min.value().get::<volt>());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/low_cell", desc = "The cell `low_val` was measured from.", "{}", stats.min.cell());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/low_chip", desc = "The chip `low_val` was measured from.", "{}", stats.min.chip());
            defmt_monitor::monitor!("AnalyzerDebug/OpenCellVoltage/avg_val", desc = "The average cell voltage, in volts.", "{=f32}", stats.avg.get::<volt>());
            defmt_monitor::monitor!("AnalyzerDebug/Misc/avg_ocv", desc = "Average Open Cell Voltage, in volts.", "{=f32}", stats.avg.get::<volt>());
            defmt_monitor::monitor!("AnalyzerDebug/Misc/pack_ocv", desc = "Pack Open Cell Voltage, in volts.", "{=f32}", stats.pack.get::<volt>());
            defmt_monitor::monitor!("AnalyzerDebug/Misc/delta_ocv", desc = "Delta Open Cell Voltage, in volts.", "{=f32}", stats.delta.get::<volt>());
        }

        can::send(
            SegmentAverageVoltages {
                seg1: stats.segment_average_volts[SegmentId::Segment0].get::<volt>(),
                seg2: stats.segment_average_volts[SegmentId::Segment1].get::<volt>(),
                seg3: stats.segment_average_volts[SegmentId::Segment2].get::<volt>(),
                seg4: stats.segment_average_volts[SegmentId::Segment3].get::<volt>(),

                seg5: {
                    #[cfg(feature = "four-segments")]
                    {
                        0_f32
                    }

                    #[cfg(not(feature = "four-segments"))]
                    {
                        stats.segment_average_volts[SegmentId::Segment4].get::<volt>()
                    }
                },
            }
            .as_frame(),
        )
        .await;

        if cfg!(defmt_monitor) {
            for segment in SegmentId::iter() {
                defmt_monitor::monitor!(["AnalyzerDebug/SegmentAverageVoltages/seg_{=u8}/", segment.as_u8()], desc = "Average voltage for this segment, in volts.", "{=f32}", stats.segment_average_volts[segment].get::<volt>());
            }
        }

        can::send(
            SegmentTotalVoltages {
                seg1: stats.segment_total_volts[SegmentId::Segment0].get::<volt>(),
                seg2: stats.segment_total_volts[SegmentId::Segment1].get::<volt>(),
                seg3: stats.segment_total_volts[SegmentId::Segment2].get::<volt>(),
                seg4: stats.segment_total_volts[SegmentId::Segment3].get::<volt>(),

                seg5: {
                    #[cfg(feature = "four-segments")]
                    {
                        0_f32
                    }

                    #[cfg(not(feature = "four-segments"))]
                    {
                        stats.segment_total_volts[SegmentId::Segment4].get::<volt>()
                    }
                },
            }
            .as_frame(),
        )
        .await;

        if cfg!(defmt_monitor) {
            for segment in SegmentId::iter() {
                defmt_monitor::monitor!(["AnalyzerDebug/SegmentTotalVoltages/seg_{=u8}/", segment.as_u8()], desc = "Total voltage for this segment, in volts.", "{=f32}", stats.segment_total_volts[segment].get::<volt>());
            }
        }

        if cfg!(defmt_monitor) {
            let cells = ocv().try_partial_get(|snapshot| snapshot.get_ref().open_cell_voltage);
            for chip in ChipId::iter() {
                for cell in CellId::iter() {
                    defmt_monitor::monitor!(["AnalyzerDebug/Cells/chip_{=u8}/cell_{=u8}/open_cell_voltage", chip.as_u8(), cell.as_u8()], desc = "Open cell voltage, in volts.", "{=f32}", cells.map_or(f32::NAN, |c| c[chip][cell].get::<volt>()));
                }
            }
        }
    }

    #[embassy_executor::task]
    pub async fn ocv_task() {
        let mut tracker = Tracker::new();

        let mut rest_check = Ticker::every(REST_CHECK_PERIOD);
        let mut segments_freshdata_subscription = SEGMENTS_FRESH_DATA_SIGNAL.subscribe().expect("There are too many waiters on this signal. We should probably increase the waiters capacity.");

        loop {
            match select(rest_check.next(), segments_freshdata_subscription.wait()).await {
                Either::First(()) => tracker.observe(),
                Either::Second(()) => {
                    tracker.report_faults().await;
                    report().await;
                },
            }

            if cfg!(defmt_monitor) {
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/rest_allowed", desc = "Whether the last check found the pack unloaded, charger off and not balancing.", "{=bool}", tracker.rest_allowed);
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/is_first_reading", desc = "Whether the OCV snapshot is still waiting for its first plausible seed.", "{=bool}", tracker.is_first_reading);
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/rest_timer_running", desc = "Whether the OCV rest timer is counting.", "{=bool}", tracker.rest_timer.is_some());
                #[cfg(not(feature = "hil"))]
                let rest_clock = Some(Instant::now());
                #[cfg(feature = "hil")]
                let rest_clock = crate::hil::sim_time::now();
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/rest_timer_expired", desc = "Whether the rest timer has run out, so the OCV snapshot refreshes every check.", "{=bool}", rest_clock.is_some_and(|now| tracker.rest_timer.is_some_and(|deadline| deadline.past_at(now))));
                #[cfg(feature = "hil")]
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/sim_clock", desc = "Whether simulation time is available; the rest timer is held cleared until it is.", "{=bool}", rest_clock.is_some());
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/secs_since_settled", desc = "Seconds since the last OCV snapshot, NaN if none yet.", "{=f32}", ocv().try_partial_get(|snapshot| snapshot.age().as_millis() as f32 / 1000.0).unwrap_or(f32::NAN));
                defmt_monitor::monitor!("AnalyzerDebug/Ocv/rest_current_source", desc = "Which instrument supplied the current that judged rest.", "{}", crate::pack::pack_current_by_policy(&Source::PLATE_FIRST).map(|current| current.from));
            }
        }
    }
}

pub use task::ocv_task;
