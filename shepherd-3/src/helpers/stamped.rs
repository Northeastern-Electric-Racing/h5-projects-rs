//! A measurement paired with the instant it was taken, and the cell that holds the latest one.

use embassy_time::{Duration, Instant};

use crate::helpers::snapshot_cell::SnapshotCell;

/// A [`Stamped`] value that may not exist yet: `None` until something has produced one.
///
/// This is a plain alias rather than a wrapper, so `?` and every `Option` combinator still work
/// on it. What it buys is one name, and one place to say that the absent case means "nothing has
/// measured or computed this yet" -- which is not the same as a reading of zero.
pub type Observed<T> = Option<Stamped<T>>;

#[derive(Copy, Clone)]
pub struct Stamped<T> {
    value: T,
    at: Instant,
}

impl<T: Copy> Stamped<T> {
    /// `at` should be taken before the measurement, so it bounds the value's age.
    pub const fn new(value: T, at: Instant) -> Self {
        Self { value, at }
    }

    /// The value, however old. For display and telemetry.
    pub const fn get(self) -> T {
        self.value
    }

    /// The value, but only while it is no older than `within`. For anything used as evidence.
    pub fn fresh(&self, within: Duration) -> Option<T> {
        (self.age() <= within).then_some(self.value)
    }

    pub fn is_fresh(&self, within: Duration) -> bool {
        self.age() <= within
    }

    /// Age against the MCU clock. For another timebase use [`Self::age_since`].
    pub fn age(&self) -> Duration {
        self.age_since(Instant::now())
    }

    /// When the measurement was taken, on whichever clock stamped it.
    pub const fn at(self) -> Instant {
        self.at
    }

    /// Age against a caller-supplied `now`, for a value stamped on another clock.
    pub fn age_since(&self, now: Instant) -> Duration {
        now.saturating_duration_since(self.at)
    }

    /// Map `Stamped<T>` to `Stamped<U>` using `f`
    pub fn map<U: Copy>(self, f: impl FnOnce(T) -> U) -> Stamped<U> {
        Stamped { value: f(self.value), at: self.at }
    }
}

/// Holds the latest [`Observed`] reading of one quantity for other tasks to read.
pub struct ObservedCell<T: Copy> {
    cell: SnapshotCell<Observed<T>>,
}

impl<T: Copy> ObservedCell<T> {
    /// Nothing observed yet.
    pub const fn new() -> Self {
        Self { cell: SnapshotCell::new(None) }
    }

    /// The latest reading, or `None` if there has not been one.
    ///
    /// ### Panics
    /// If this is called in a non-thread-mode context (e.g., in an interrupt).
    pub fn latest(&self) -> Observed<T> {
        self.cell.read()
    }

    /// Publishes `value`, which was taken at `at`.
    ///
    /// ### Panics
    /// If this is called in a non-thread-mode context (e.g., in an interrupt).
    pub fn publish(&self, value: T, at: Instant) {
        self.cell.set(Some(Stamped::new(value, at)));
    }

    /// Publishes a reading that is already stamped, keeping the stamp it came with.
    ///
    /// ### Panics
    /// If this is called in a non-thread-mode context (e.g., in an interrupt).
    pub fn publish_stamped(&self, reading: Stamped<T>) {
        self.cell.set(Some(reading));
    }
}
