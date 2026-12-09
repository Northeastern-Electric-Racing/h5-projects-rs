//! Stub until it is not

pub mod connected {
    use core::sync::atomic::{AtomicBool, Ordering};

    /// Latched by the first charger frame, cleared only by `init_boot`.
    static CHARGER_CONNECTED: AtomicBool = AtomicBool::new(false);

    /// Reports that a charger box frame arrived. Called from CAN Task when charger message is recieved.
    pub fn charger_frame_received() {
        CHARGER_CONNECTED.store(true, Ordering::Relaxed);
    }

    /// Whether a charger has announced itself since the last pass through `Boot`.
    pub fn is_charger_connected() -> bool {
        CHARGER_CONNECTED.load(Ordering::Relaxed)
    }

    /// Drops the charger latch. Called only by `init_boot`.
    pub fn clear_charger_connected() {
        CHARGER_CONNECTED.store(false, Ordering::Relaxed);
    }
}

use embassy_time::{Duration, Instant};
use crate::units::{Voltage, Current};
use crate::helpers::deadline::Deadline;
use crate::pack::analyzer;
use crate::helpers::snapshot_cell::{SnapshotCell, LazySnapshotCell};
use crate::segments::IndexByChip;
use crate::segments::IndexByCell;

mod state {
    use strum::EnumCount;
    use crate::segments::CellId;
    use super::*;

    // How long a `LongChargeUp` session should last before expiring.
    const LONG_CHARGE_DURATION: Duration = Duration::from_secs(15 * 60);
    /// How much current we should request from the charger while in `LongChargeUp`.
    const LONG_CHARGE_CURRENT: Current = Current::from_amps(5.0);
    #[derive(Copy, Clone, defmt::Format)]
    pub struct LongChargeUp {
        /// RUNTIME FIELD. When this `LongChargeUp` session should expire (based on LONG_CHARGE_DURATION).
        deadline: Deadline,

        /// CONSTANT FIELD. How much current we should request from the charger while in `LongChargeUp`.
        current: Current,
    }
    impl LongChargeUp {
        fn new(now: Instant) -> Self {
            Self {
                deadline: Deadline::expire_at(now + LONG_CHARGE_DURATION),
                current: LONG_CHARGE_CURRENT,
            }
        }
    }

    /// If ShortChargeUp at minimum current hits MAX_CHARGE_VOLT within this long of entering, the cells basically can't take more charge at that current.
    /// So we can transition to done state!
    const SATURATION_WINDOW: Duration = Duration::from_secs(10);
    /// How long the `ShortCharge` should run before checking if it should step down voltage again.
    const SHORT_CHARGE_CHECK_DURATION: Duration = Duration::from_secs(5);
    /// The starting current for `ShortChargeUp`.
    const SHORT_CHARGE_START_CURRENT: Current = LONG_CHARGE_CURRENT;
    /// The rate at which we step down the current.
    const SHORT_CHARGE_CURRENT_STEP: Current = Current::from_amps(1.0);

    #[derive(Copy, Clone, defmt::Format)]
    pub struct ShortChargeUp {
        /// RUNTIME FIELD. When this `ShortChargeUp` should check to step down the voltage next.
        deadline: Deadline,
        /// RUNTIME FIELD. How much current we should request from the charger while in `ShortChargeUp`.
        /// This varies at runtime. It steps down depending on how filled the cells are.
        current: Current,
        /// RUNTIME FIELD. When this `ShortChargeUp` was entered.
        entered_at: Instant,

        /// CONSTANT FIELD. The step at which we step down `current`.
        current_step: Current,
    }
    impl ShortChargeUp {
        const fn new(now: Instant) -> Self {
            Self {
                deadline: Deadline::expire_at_beginning_of_time(),
                current: SHORT_CHARGE_START_CURRENT,
                current_step: SHORT_CHARGE_CURRENT_STEP,
                entered_at: now,
            }
        }
        const fn with_current(now: Instant, current: Current) -> Self {
            Self {
                deadline: Deadline::expire_at_beginning_of_time(),
                current,
                current_step: SHORT_CHARGE_CURRENT_STEP,
                entered_at: now,
            }
        }

        /// Steps down the current, and schedules a new deadline after `SHORT_CHARGE_CHECK_DURATION`.
        fn reschedule_with_step_down(&mut self, now: Instant) {
            self.deadline = Deadline::expire_at(now + SHORT_CHARGE_CHECK_DURATION);
            self.current -= self.current_step;
        }
    }

    /// Data structure to store the state of the most-recently-active charge stage (either LongChargeUp or ShortChargeUp) so it can be restored.
    #[derive(Copy, Clone, defmt::Format)]
    enum ChargeRestoreCache {
        /// The most-recently-active charge stage was LongChargeUp.
        LongChargeUp,
        /// The most-recently-active charge stage was ShortChargeUp. This carries the `Current` being used by the ShortChargeUp from when it was active.
        ShortChargeUp(Current),
    }
    impl ChargeRestoreCache {
        /// Updates this `ChargeRestoreCache` from `stage`. If `stage` is `LongChargeUp` or `ShortChargeUp`, this will update based on that. Otherwise, this will not update.
        const fn update_from_chargestage(&mut self, stage: ChargeStage) {
            *self = match stage {
                ChargeStage::LongChargeUp(_) => Self::LongChargeUp,
                ChargeStage::ShortChargeUp(h) => Self::ShortChargeUp(h.current),

                // This block is kind of a mess, but basically:
                // Most of the time when we are actively in balancing, we should not touch this ChargeRestoreCache at
                // all. It should just be frozen with whatever actual charge stage we were in before we entered balancing. That is why we use `*self` everywhere.
                // HOWEVER, there is a special case for when we are in BalancingKind::NoCurrent and our last chargestage (from before we entered balancing) was
                // LongChargeUp. If that has happened, it means we have hit the maximum voltage while in the balancing process (not in an actual charge stage).
                // In that case, we should NOT return to LongChargeUp. We should set things up so that when we leave balancing, we go into ShortChargeUp, since
                // we already know the maximum has been hit.
                ChargeStage::Balance(h) => match h.kind {
                    BalancingKind::NoCurrent => match *self {
                        Self::LongChargeUp => Self::ShortChargeUp(SHORT_CHARGE_START_CURRENT),
                        Self::ShortChargeUp(_) => *self,
                    },
                    BalancingKind::Current(_) => *self,
                },
                _ => *self,
            }
        }
    }
    impl Default for ChargeRestoreCache {
        fn default() -> Self {
            Self::LongChargeUp
        }
    }

    /// Balancing period.
    const BALANCING_ACTIVE_DURATION: Duration = Duration::from_secs(60);
    /// Cooldown after balancing for BALANCING_ACTIVE_DURATION.
    const BALANCING_COOLDOWN_DURATION: Duration = Duration::from_secs(120);
    /// Current to request from the charger while in the "active" stage.
    const BALANCING_ACTIVE_CURRENT: Current = Current::from_amps(0.5);
    /// `delta_ocv` at which balancing should start.
    const BALANCE_START_DELTA_V: Voltage = Voltage::from_volts(0.020);
    /// `delta_ocv` at which balancing should stop.
    const BALANCE_STOP_DELTA_V: Voltage = Voltage::from_volts(0.015);
    /// Minimum OCV needed to balance at all.
    const BAL_MIN_V: Voltage = Voltage::from_volts(4.05);

    #[derive(Copy, Clone, defmt::Format)]

    enum BalancingDeadline {
        /// We are actively in the "active" stage of balancing, so this is our deadline for that ending.
        Active(Deadline),
        /// We are actively in the "cooldown" stage of balancing, so this is our deadline for that ending.
        Cooldown(Deadline),
    }
    impl BalancingDeadline {
        fn active(now: Instant) -> Self {
            Self::Active(Deadline::expire_at(now + BALANCING_ACTIVE_DURATION))
        }
        fn cooldown(now: Instant) -> Self {
            Self::Cooldown(Deadline::expire_at(now + BALANCING_COOLDOWN_DURATION))
        }

        /// Executes `f` if this is currently `Active`.
        fn is_active_and(self, f: impl FnOnce(Deadline) -> bool) -> bool {
            match self {
                Self::Active(d) => f(d),
                _ => false,
            }
        }

        /// Executes `f` if this is currently `Cooldown`.
        fn is_cooldown_and(self, f: impl FnOnce(Deadline) -> bool) -> bool {
            match self {
                Self::Cooldown(d) => f(d),
                _ => false,
            }
        }
    }

    #[derive(Copy, Clone, defmt::Format)]
    enum BalancingKind {
        /// Balancing is not allowed to draw current right now. We are just going balancing.
        NoCurrent,
        /// While balancing, we will also draw a bit of current from the charger.
        Current(Current),
    }

    /// Entire input to cell selection.
    #[derive(Copy, Clone)]
    struct OcvInputs {
        min: Voltage,
        max: Voltage,
        delta: Voltage,
        cells: IndexByChip<IndexByCell<Voltage>>,
    }

    #[derive(Copy, Clone, defmt::Format)]
    pub struct Balance {
        /// RUNTIME FIELD. When this `BalanceAndChargeUp` should expire.
        deadline: BalancingDeadline,

        /// RUNTIME FIELD. List of cells to balance. If there are no cells to balance, this is `None`.
        cells_to_balance: IndexByChip<IndexByCell<bool>>,

        /// RUNTIME FIELD. Kind of balancing.
        kind: BalancingKind,
    }
    impl Balance {
        /// Whether we may *start* balancing, not having been balancing already.
        fn may_begin(inputs: &Inputs) -> bool {
            Self::may_balance(inputs, BALANCE_START_DELTA_V)
        }
        /// Whether we may *resume* balancing out of a `Settle` that we entered from balancing.
        fn may_continue(inputs: &Inputs) -> bool {
            Self::may_balance(inputs, BALANCE_STOP_DELTA_V)
        }
        /// Every condition that must hold for the `Balance` stage to run.
        #[rustfmt::skip]
        fn may_balance(inputs: &Inputs, delta_threshold: Voltage) -> bool {
            inputs.ocv.delta > delta_threshold
                && inputs.pwm.is_balancing()
                && inputs.ocv.max >= BAL_MIN_V
                && inputs.max_voltage < MAX_CHARGE_VOLT_FLT
                && inputs.shutdown_closed
        }

        /// Helper to choose what cells to balance given that we can balance. On each chip, a cell is picked if it is one of the `MAX_BALANCE_CELLS_PER_CHIP` highest
        /// cells by OCV, and its OCV is more than `BALANCE_STOP_DELTA_V` above the lowest OCV of all cells in the pack.
        ///
        /// If at least one cell was chosen, this returns `Some(..)`. If no cells qualify for being picked, then this will return `None`.
        fn select_cells_to_balance(ocv: &OcvInputs) -> IndexByChip<IndexByCell<bool>> {
            /// Max cells per chip to balance simultaneously (need this due to thermal limit).
            const MAX_BALANCE_CELLS_PER_CHIP: usize = 7;

            IndexByChip::from_fn(|chip| {
                let cells = &ocv.cells[chip];

                // Take the highest voltage cells
                const { assert!(MAX_BALANCE_CELLS_PER_CHIP < CellId::COUNT) };
                let mut ranked = IndexByCell::from_fn(|id| id).into_array();
                let (candidates, ..) = ranked.select_nth_unstable_by(MAX_BALANCE_CELLS_PER_CHIP, |&a, &b| cells[b].as_volts().total_cmp(&cells[a].as_volts()).then(a.as_u8().cmp(&b.as_u8())));

                let mut to_balance = IndexByCell::from_value(false);
                for &mut candidate in candidates {
                    to_balance[candidate] = cells[candidate] - ocv.min > BALANCE_STOP_DELTA_V;
                }
                to_balance
            })
        }

        /// Enters the `Balance` stage.
        fn new(now: Instant, ocv: &OcvInputs, max_cell: Voltage) -> Self {
            Self {
                deadline: BalancingDeadline::active(now),
                kind: if max_cell >= MAX_CHARGE_VOLT { BalancingKind::NoCurrent } else { BalancingKind::Current(BALANCING_ACTIVE_CURRENT) },
                cells_to_balance: Self::select_cells_to_balance(ocv),
            }
        }

        /// Transition to "cooldown" state.
        fn to_cooldown(&mut self, now: Instant) {
            self.deadline = BalancingDeadline::cooldown(now)
        }
        /// Turns a `Balance` into a `NoCurrent` `Balance`. This will be a no-op if this `Balance` is already `NoCurrent`. This does not change anything else about the `Balance`.
        const fn to_nocurrent(&mut self) {
            self.kind = BalancingKind::NoCurrent
        }

        /// Indicates if this `Balancing` has kind `Current` or not.
        const fn is_drawcurrent(&self) -> bool {
            matches!(self.kind, BalancingKind::Current(..))
        }
        /// If `deadline` is currently `BalancingDeadline::Active()` (meaning we are actively balancing, rather than just being in the cooldown stage).
        pub(super) const fn is_active(&self) -> bool {
            matches!(self.deadline, BalancingDeadline::Active(..))
        }

        /// Returns the cells to balance.
        pub const fn cells_to_balance(&self) -> IndexByChip<IndexByCell<bool>> {
            self.cells_to_balance
        }
    }

    /// How long a `Settle` should last before expiring.
    const SETTLE_DURATION: Duration = Duration::from_secs(60);

    #[derive(Copy, Clone, defmt::Format)]
    pub struct Settle {
        /// RUNTIME FIELD. When this `Settle` should expire.
        deadline: Deadline,

        /// RUNTIME FIELD. If this `Settle` was entered from `Balancing`.
        were_balancing: bool,
        /// RUNTIME FIELD. If this `Settle` was entered from a saturated/late-stage `ShortChargeUp`.
        charger_saturated: bool,
    }
    impl Settle {
        /// Creates a new `Settle`.
        fn new(now: Instant) -> Self {
            Self {
                deadline: Deadline::expire_at(now + SETTLE_DURATION),
                were_balancing: false,
                charger_saturated: false,
            }
        }

        /// Creates a new `Settle` with `were_balancing` = true.
        fn new_from_balancing(now: Instant) -> Self {
            Self {
                deadline: Deadline::expire_at(now + SETTLE_DURATION),
                were_balancing: true,
                charger_saturated: false,
            }
        }

        /// Creates a new `Settle` from a `ShortChargeUp`.
        fn new_after_short_charge_up(now: Instant, short_charge_up: ShortChargeUp) -> Self {
            // Checks if the time elapsed since we entered the `ShortChargeUp` is less than or equal to `SATURATION_WINDOW`.
            // If it is, we consider the charge stage "saturated", in that we have very quickly reached the threshold after starting and should therefore consider ourselves
            // done with charging (since there is no more room to collect more voltage).
            let saturated = (now.saturating_duration_since(short_charge_up.entered_at) <= SATURATION_WINDOW) && (short_charge_up.current <= short_charge_up.current_step);

            Self {
                deadline: Deadline::expire_at(now + SETTLE_DURATION),
                were_balancing: false,
                charger_saturated: saturated,
            }
        }
    }

    #[derive(Copy, Clone, defmt::Format)]
    pub enum ChargeStage {
        /// First charging stage, in which we pull full current from the charger. This is what is used for like the first 90%+ percent of charge.
        LongChargeUp(LongChargeUp),
        /// Second charging stage (entered when we approach full charge). We charge with less current, and keep decreasing that current gradually as we keep moving towards full charge.
        ShortChargeUp(ShortChargeUp),
        /// Sidequest stage that can be entered from the other stages. Entered if we need to balance.
        Balance(Balance),
        /// Short phase that is transitioned to after the Deadline of the active phase expires. It is used to temporarily turn off charging to observe OCV, and then decide the next steps to take (i.e., if we are DONE, or if we must go back to another stage).
        Settle(Settle),
        /// We are done with charging.
        Done,
        /// Something bad happened.
        Fault,
    }
    impl Default for ChargeStage {
        fn default() -> Self {
            // This is construction, not a tick, so there is no `Inputs::now` to borrow. Every
            // *other* `Instant::now()` in this module would be a bug -- see `Inputs`.
            ChargeStage::LongChargeUp(LongChargeUp::new(Instant::now()))
        }
    }
    impl ChargeStage {
        /// Creates a ChargeStage, either `LongChargeUp` or `ShortChargeUp`, from a `ChargeRestoreCache`.
        fn from_charge_restore_cache(now: Instant, cache: ChargeRestoreCache) -> Self {
            match cache {
                ChargeRestoreCache::LongChargeUp => Self::LongChargeUp(LongChargeUp::new(now)),
                ChargeRestoreCache::ShortChargeUp(current) => Self::ShortChargeUp(ShortChargeUp::with_current(now, current)),
            }
        }

        /// Based on the current stage, returns the current we should be requesting from the charger right now. If `None`, we shouldn't be requesting any current.
        const fn current_we_should_request(&self) -> Option<Current> {
            match self {
                ChargeStage::LongChargeUp(h) => Some(h.current),
                ChargeStage::ShortChargeUp(h) => Some(h.current),
                ChargeStage::Balance(h) => match (h.kind, h.deadline) {
                    (BalancingKind::Current(current), BalancingDeadline::Active(..)) => Some(current),
                    _ => None,
                },
                ChargeStage::Settle(_) => None,
                ChargeStage::Done => None,
                ChargeStage::Fault => None,
            }
        }
    }

    /// If any cell meets or exceeds this voltage, we consider it a fault.
    const MAX_CHARGE_VOLT_FLT: Voltage = Voltage::from_volts(4.25);

    /// Charge statemachine inputs.
    struct Inputs {
        /// Every deadline is compared against / created from this.
        now: Instant,
        ocv: OcvInputs,
        max_voltage: Voltage,
        /// Requested balancing PWM.
        pwm: PwmDutyCycleConfig,
        shutdown_closed: bool,
    }
    impl defmt::Format for Inputs {
        fn format(&self, f: defmt::Formatter) {
            defmt::write!(f, "max_ocv={}, min_ocv={}, max_voltage={}, delta_ocv={}, pwm={}, circuit_closed={}", self.ocv.max, self.ocv.min, self.max_voltage, self.ocv.delta, self.pwm, self.shutdown_closed);
        }
    }
    impl Inputs {
        /// Based on the input values, checks if we have exceeded the fault conditions.
        fn exceeded_fault_voltages(&self) -> bool {
            (self.ocv.max >= MAX_CHARGE_VOLT_FLT) || (self.max_voltage >= MAX_CHARGE_VOLT_FLT)
        }
    }

    /// Cell voltage that ends a charge phase.
    pub const MAX_CHARGE_VOLT: Voltage = Voltage::from_volts(4.16);

    impl ChargeStage {
        #[rustfmt::skip]
        fn tick(self, cache: ChargeRestoreCache, inputs: &Inputs) -> Self {
            match self {
                Self::LongChargeUp(h) => {
                    if inputs.exceeded_fault_voltages()           { Self::Fault }
                    else if inputs.max_voltage >= MAX_CHARGE_VOLT { Self::ShortChargeUp(ShortChargeUp::new(inputs.now)) }
                    else if Balance::may_begin(inputs)            { Self::Balance(Balance::new(inputs.now, &inputs.ocv, inputs.max_voltage)) }
                    else if h.deadline.past_at(inputs.now)        { Self::Settle(Settle::new(inputs.now)) }
                    else                                          { self }
                },

                Self::ShortChargeUp(mut h) => {
                    if inputs.exceeded_fault_voltages()                                                                                { Self::Fault }
                    else if (inputs.max_voltage >= MAX_CHARGE_VOLT) && (h.current <= h.current_step) && h.deadline.past_at(inputs.now) { Self::Settle(Settle::new_after_short_charge_up(inputs.now, h)) }
                    else if Balance::may_begin(inputs)                                                                                 { Self::Balance(Balance::new(inputs.now, &inputs.ocv, inputs.max_voltage)) }
                    else if (inputs.max_voltage >= MAX_CHARGE_VOLT) && h.deadline.past_at(inputs.now)                                  { h.reschedule_with_step_down(inputs.now); Self::ShortChargeUp(h) }
                    else                                                                                                               { self }
                },

                Self::Balance(mut h) => {
                    if inputs.exceeded_fault_voltages()                                   { Self::Fault }
                    else if h.is_drawcurrent() && inputs.max_voltage >= MAX_CHARGE_VOLT   { h.to_nocurrent(); Self::Balance(h) }
                    else if h.deadline.is_active_and(|d| d.past_at(inputs.now))           { h.to_cooldown(inputs.now); Self::Balance(h) }
                    else if h.deadline.is_cooldown_and(|d| d.past_at(inputs.now))         { Self::Settle(Settle::new_from_balancing(inputs.now)) }
                    else if (!inputs.pwm.is_balancing()) && h.is_active()                 { h.to_cooldown(inputs.now); Self::Balance(h) }
                    else                                                                  { self }
                },

                Self::Settle(h) => {
                    // Different gates when continuing to balance vs. starting
                    let may_balance = if h.were_balancing { Balance::may_continue(inputs) } else { Balance::may_begin(inputs) };

                    if inputs.exceeded_fault_voltages()                                  { Self::Fault }
                    else if h.deadline.past_at(inputs.now) {
                        if may_balance                                                   { Self::Balance(Balance::new(inputs.now, &inputs.ocv, inputs.ocv.max)) }
                        else if inputs.ocv.max >= MAX_CHARGE_VOLT || h.charger_saturated { Self::Done }
                        else                                                             { Self::from_charge_restore_cache(inputs.now, cache) /* Self::LongChargeUp or Self::ShortChargeUp */ }
                    }
                    else                                                                 { self }
                },

                Self::Done => self,

                Self::Fault => self,
            }
        }
    }

    /// The charge machine's state.
    #[derive(Copy, Clone)]
    pub struct Charger {
        stage: ChargeStage,
        cache: ChargeRestoreCache,

        /// Current that we should be requesting from the charger right now. If this is `None`, we shouldn't be requesting any current from the charger.
        current: Option<Current>,
    }
    impl Default for Charger {
        fn default() -> Self {
            Self {
                stage: ChargeStage::default(),
                cache: ChargeRestoreCache::LongChargeUp,
                current: None,
            }
        }
    }

    impl Charger {
        pub const fn stage(&self) -> ChargeStage {
            self.stage
        }

        pub const fn current(&self) -> Option<Current> {
            self.current
        }

        /// Resets charging to the first charge stage.
        pub fn reset(&mut self) {
            *self = Charger::default()
        }

        /// Advances one cycle.
        pub fn tick(&mut self) {
            let now = Instant::now();
            let Some((max, min, max_voltage, delta, per_cell)) = analyzer::analyzer().try_partial_get(|h| (h.data.max_ocv.value(), h.data.min_ocv.value(), h.data.max_voltage.value(), h.data.delta_ocv, h.data.open_cell_voltage)) else {
                return;
            };

            let inputs = Inputs {
                now,
                ocv: OcvInputs { min, max, delta, cells: per_cell },
                max_voltage,
                pwm: get_pwm_duty_cycle(),
                shutdown_closed: crate::shutdown::circuit_closed(),
            };

            defmt_monitor::monitor!("Charging/Inputs", desc = "Inputs into tick().", "{}, cache={}", inputs, self.cache);

            self.stage = self.stage.tick(self.cache, &inputs);
            self.cache.update_from_chargestage(self.stage);
            self.current = self.stage.current_we_should_request();
        }
    }
}
pub use state::*;

#[derive(Copy, Clone, PartialEq, Eq, defmt::Format)]
pub enum ChargerConnected {
    /// We have not received a ping from the charger in a bit, so we consider it disconnected.
    Disconnected,
    /// We have received a ping from the charger somewhat recently, so we consider it
    /// connected. The inner `Instant` indicates the time at which that ping was received.
    Connected(Instant),
}
impl ChargerConnected {
    /// Check if charger connected heartbeat has expired.
    fn tick(self) -> Self {
        /// If we don't recieve the charger message within this timeout we assume it is disconnected.
        const CHARGER_SILENCE_TIMEOUT: Duration = Duration::from_secs(5);

        match self {
            ChargerConnected::Disconnected => self,
            ChargerConnected::Connected(last_ping) => {
                if Instant::now().saturating_duration_since(last_ping) >= CHARGER_SILENCE_TIMEOUT {
                    ChargerConnected::Disconnected
                } else {
                    self
                }
            },
        }
    }

    /// To be called when a charger message comes in.
    fn alert_ping() -> Self {
        ChargerConnected::Connected(Instant::now())
    }

    const fn is_connected(&self) -> bool {
        matches!(*self, ChargerConnected::Connected(..))
    }
}

use adbms6830b::chip::registers::pwm::types::PwmDutyCycleConfig;
use cangen::ShepherdBmsPwmPercent;

#[derive(Copy, Clone)]
pub struct RequestedPwm {
    inner: PwmDutyCycleConfig,
}
impl RequestedPwm {
    pub const fn default() -> Self {
        Self { inner: PwmDutyCycleConfig::Disabled }
    }
    pub const fn from_frame(frame: &ShepherdBmsPwmPercent) -> Self {
        let config = frame.into_bits();

        Self {
            inner: match config {
                1..=6 => PwmDutyCycleConfig::Pct06_6,
                7..=13 => PwmDutyCycleConfig::Pct13_2,
                14..=19 => PwmDutyCycleConfig::Pct19_8,
                20..=26 => PwmDutyCycleConfig::Pct26_4,
                27..=33 => PwmDutyCycleConfig::Pct33_0,
                34..=39 => PwmDutyCycleConfig::Pct39_6,
                40..=46 => PwmDutyCycleConfig::Pct46_2,
                47..=52 => PwmDutyCycleConfig::Pct52_8,
                53..=59 => PwmDutyCycleConfig::Pct59_4,
                60..=66 => PwmDutyCycleConfig::Pct66_0,
                67..=72 => PwmDutyCycleConfig::Pct72_6,
                73..=79 => PwmDutyCycleConfig::Pct79_2,
                80..=85 => PwmDutyCycleConfig::Pct85_8,
                86..=92 => PwmDutyCycleConfig::Pct92_4,
                93..=100 => PwmDutyCycleConfig::Pct100_0,
                _ => PwmDutyCycleConfig::Disabled,
            },
        }
    }
    pub const fn inner(&self) -> PwmDutyCycleConfig {
        self.inner
    }
}

/// Enum to indicate if we are actively balancing or not.
///
/// "Actively balancing" means the charge stage is currently in `ChargeStage::Balance`, with `BalancingDeadline::Active`.
#[derive(defmt::Format)]
pub enum AreWeActivelyBalancing {
    /// We are actively balancing, so here is the current `Balance` to read.
    Yes(Balance),
    /// We are not actively balancing.
    No,
}
impl AreWeActivelyBalancing {
    /// Converts this to a bool. In other words, this will be `true` if this is `AreWeActivelyBalancing::Yes(..)` and
    /// will be false if this is `AreWeActivelyBalancing::No`.
    pub const fn as_bool(&self) -> bool {
        matches!(*self, AreWeActivelyBalancing::Yes(..))
    }
}

static PWM_DUTY_CYCLE_CONFIG: SnapshotCell<RequestedPwm> = SnapshotCell::new(RequestedPwm::default());
static CHARGER_CONNECTED: SnapshotCell<ChargerConnected> = SnapshotCell::new(ChargerConnected::Disconnected);
static CHARGE_STATE: LazySnapshotCell<Charger> = LazySnapshotCell::new(Charger::default);

/// Returns true if we are not actively requesting any current.
pub fn charger_output_disabled() -> bool {
    CHARGE_STATE.partial_read(|h| h.current().is_none())
}
/// Gets current PWM duty cycle config.
pub fn get_pwm_duty_cycle() -> PwmDutyCycleConfig {
    PWM_DUTY_CYCLE_CONFIG.read().inner()
}
/// To be called when we recieve a PWM config from Calypso.
pub fn update_pwm_duty_cycle(frame: &ShepherdBmsPwmPercent) {
    PWM_DUTY_CYCLE_CONFIG.set(RequestedPwm::from_frame(frame))
}
/// Indicates if the charger is connected or not.
pub fn is_charger_connected() -> bool {
    CHARGER_CONNECTED.read().is_connected()
}
/// To be called when a charger message comes in.
pub fn alert_charger_received() {
    CHARGER_CONNECTED.set(ChargerConnected::alert_ping());
}
/// Resets the charge state. To be called by the state machine when charging is entered.
pub fn reset_charge_state() {
    CHARGE_STATE.partial_set(|h| h.reset());
}
/// Indicates if the charge stage is currently in `ChargeStage::Balance`, with `BalancingDeadline::Active`.
pub fn are_we_actively_balancing() -> AreWeActivelyBalancing {
    match CHARGE_STATE.read().stage() {
        ChargeStage::Balance(b) => {
            if b.is_active() {
                AreWeActivelyBalancing::Yes(b)
            } else {
                AreWeActivelyBalancing::No
            }
        },
        _ => AreWeActivelyBalancing::No,
    }
}

/// How often the charger task should run.
const CHARGER_TASK_FREQUENCY: Duration = Duration::from_millis(20);
/// How often we should send out the charger current request CAN message.
const CHARGER_COMMAND_SEND_FREQUENCY: Duration = Duration::from_secs(1);

/// Converts a duration to a "number of open wire test cycles" value. Will return `None` if `duration` isn't an exact multiple of
/// `CHARGER_TASK_FREQUENCY` or if either one isn't a whole number of milliseconds. So, it is recommended to `.unwrap()` or `.expect()` this
/// call inside a `const{}` block for compile-time error checking purposes.
pub const fn duration_to_charger_task_frequency(duration: Duration) -> Option<usize> {
    crate::helpers::duration_to_task_cycles(CHARGER_TASK_FREQUENCY, duration)
}

/// Charger task.
#[embassy_executor::task]
pub async fn charger_task() -> ! {
    use embassy_time::Ticker;
    use crate::state_machine;
    use crate::segments::NUM_CELLS_TOTAL;
    use crate::can::types::BmsChargeMessageSend;
    use crate::can;
    use crate::faults;

    let mut ticker = Ticker::every(CHARGER_TASK_FREQUENCY);
    let mut current_request_deadline = Deadline::expire_now();
    let mut current_off_deadline_for_not_charging = Deadline::expire_now();

    let mut charging_message_sent_count: usize = 0;

    loop {
        /// Voltage to request from the charger.
        const VOLTAGE_TO_REQUEST: Voltage = state::MAX_CHARGE_VOLT.scale(NUM_CELLS_TOTAL as f32);

        CHARGER_CONNECTED.partial_set(|h| *h = h.tick());

        // Only advance the charging stage statemachine if the overall BMS state is `Charging`.
        if state_machine::state().is_charging() && !faults::are_critical_faults_active() {
            let old_current = CHARGE_STATE.partial_read(|h| h.current());
            CHARGE_STATE.partial_set(|h| h.tick());
            let new_current = CHARGE_STATE.partial_read(|h| h.current());

            if (old_current != new_current) || (current_request_deadline.past()) {
                let message = match new_current {
                    Some(c) => {
                        BmsChargeMessageSend {
                            charge_volts: VOLTAGE_TO_REQUEST.as_volts(),
                            charge_current: c.as_amps(),

                            // 0 = enable charging
                            charging_state: 0,
                        }
                        .as_frame()
                    },
                    None => {
                        BmsChargeMessageSend {
                            charge_volts: 0_f32,
                            charge_current: 0_f32,

                            // 0xFF = stop charging
                            charging_state: 0xFF,
                        }
                        .as_frame()
                    },
                };
                can::send(message).await;
                charging_message_sent_count += 1;

                current_request_deadline = Deadline::expire_in(CHARGER_COMMAND_SEND_FREQUENCY);
            }

            // u_TODO maybe send motor controller zero commands every charger tick (look at C code)
        }

        if !state_machine::state().is_charging() && current_off_deadline_for_not_charging.past() {
            can::send(
                BmsChargeMessageSend {
                    charge_volts: 0_f32,
                    charge_current: 0_f32,

                    // 0xFF = stop charging
                    charging_state: 0xFF,
                }
                .as_frame(),
            )
            .await;

            current_off_deadline_for_not_charging = Deadline::expire_in(CHARGER_COMMAND_SEND_FREQUENCY);
        }

        #[cfg(defmt_monitor)]
        '_defmt_monitor: {
            let charger = CHARGE_STATE.read();
            defmt_monitor::monitor!("Charging/ChargeStage", desc = "Current ChargeStage", "{}", charger.stage());
            defmt_monitor::monitor!("Charging/Current", desc = "Current that we should be requesting from the charger right now.", "{}", charger.current());
            defmt_monitor::monitor!("Charging/PwmDutyCycle", desc = "PWM Duty Cycle that is currently stored (based on Calypso command).", "{}", get_pwm_duty_cycle());
            defmt_monitor::monitor!("Charging/ChargerConnected/CHARGER_CONNECTED", desc = "Current state of CHARGER_CONNECTED static.", "{}", CHARGER_CONNECTED.read());
            defmt_monitor::monitor!("Charging/ChargerConnected/is_charger_connected()", desc = "Current reading of is_charger_conntected(). Literally just CHARGER_CONNECTED but in bool form.", "{}", is_charger_connected());
            defmt_monitor::monitor!("Charging/AreWeActivelyBalancing", desc = "Are we actively balancing?", "{}", are_we_actively_balancing());
            defmt_monitor::monitor!("Charging/ChargingMessageSentCount", desc = "Times we have sent the message to request current from the charger (or not request current).", "{}", charging_message_sent_count);
            defmt_monitor::monitor!("Charging/charger_output_disabled()", desc = "", "{}", &charger_output_disabled());
        }

        ticker.next().await;
    }
}
