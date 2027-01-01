use core::{ops::Div, iter::Sum};
use heapless::HistoryBuf;

/// Marker trait for a type that can be averaged (aka. it can be summed and then divided).
pub trait Averageable: Copy + Sum + Div<f32, Output = Self> {}
impl<T: Copy + Sum + Div<f32, Output = T>> Averageable for T {}

/// Holds a rolling mean average over the last `N` samples.
pub struct MovingAverage<T, const N: usize> {
    samples: HistoryBuf<T, N>,
    /// This is `None` until the first sample is added.
    average: Option<T>,
}

impl<T: Averageable, const N: usize> MovingAverage<T, N> {
    /// Creates a new empty [MovingAverage].
    pub const fn new() -> Self {
        Self { samples: HistoryBuf::new(), average: None }
    }

    /// Adds `sample` to the moving average. If the window is full, this will replace the oldest sample.
    ///
    /// ### Parameters
    /// * `sample` - The sample to add to the moving average.
    ///
    /// ### Returns
    /// The new average, including `sample`.
    ///
    /// Note that it's perfectly fine to throw away the return value if you don't care about the new average right now, and are
    /// just planning on using [MovingAverage::get] later down the line. The return value is just here for convenience.
    pub fn add(&mut self, sample: T) -> T {
        self.samples.write(sample);
        let average = self.samples.iter().copied().sum::<T>() / self.samples.len() as f32;
        self.average = Some(average);
        average
    }

    /// Gets the average of the samples collected in the current window.
    ///
    /// ### Returns
    /// * `Some(avg)`, where `avg` is the mean average of the samples in the window.
    /// * `None` if there are no samples in the window yet.
    pub const fn get(&self) -> Option<T> {
        self.average
    }
}

impl<T: Averageable, const N: usize> Default for MovingAverage<T, N> {
    fn default() -> Self {
        Self::new()
    }
}
