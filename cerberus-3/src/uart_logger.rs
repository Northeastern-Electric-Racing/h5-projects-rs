//! defmt global logger that writes encoded frames to a UART instead of RTT.
//!
//! Enabled with the `renode` feature. Renode cannot read RTT (that buffer is
//! drained by a debug probe), but it does model UARTs, so routing defmt over
//! USART1 lets the simulated firmware's logs be decoded with
//! `nc localhost <port> | defmt-print -e <elf>`.
//!
//! The output is defmt's binary (rzCOBS-encoded) frame stream, not text.
//! Frames logged before [`init`] is called are dropped.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{Config, UartTx};
use embassy_stm32::{Peri, peripherals};

/// `static` storage that is only touched while holding the logger's critical section.
struct CsCell<T>(UnsafeCell<T>);

// SAFETY: every access happens inside the critical section taken in `acquire`
// (or in `init`, which takes its own critical section).
unsafe impl<T> Sync for CsCell<T> {}

impl<T> CsCell<T> {
    const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }

    /// # Safety
    /// Caller must hold the critical section and not create overlapping references.
    #[allow(clippy::mut_from_ref)]
    unsafe fn get(&self) -> &mut T {
        unsafe { &mut *self.0.get() }
    }
}

static UART: CsCell<Option<UartTx<'static, Blocking>>> = CsCell::new(None);
static ENCODER: CsCell<defmt::Encoder> = CsCell::new(defmt::Encoder::new());
static CS_RESTORE: CsCell<critical_section::RestoreState> =
    CsCell::new(critical_section::RestoreState::invalid());
static TAKEN: AtomicBool = AtomicBool::new(false);

/// Pins and peripheral used for log output.
pub struct UartLoggerResources {
    pub usart: Peri<'static, peripherals::USART1>,
    pub tx: Peri<'static, peripherals::PA9>,
}

/// Start sending defmt output over the UART. Call as early as possible after
/// `embassy_stm32::init`.
pub fn init(res: UartLoggerResources) {
    let mut config = Config::default();
    config.baudrate = 115_200;

    let Ok(uart) = UartTx::new_blocking(res.usart, res.tx, config) else {
        // Nowhere to report this; logging simply stays disabled.
        return;
    };

    critical_section::with(|_| {
        // SAFETY: inside a critical section, and no frame can be in progress
        // because `acquire` also holds the critical section for a whole frame.
        unsafe { *UART.get() = Some(uart) };
    });
}

fn write_to_uart(bytes: &[u8]) {
    // SAFETY: only called from the logger callbacks, which run inside the
    // critical section taken in `acquire`.
    if let Some(uart) = unsafe { UART.get() } {
        let _ = uart.blocking_write(bytes);
    }
}

#[defmt::global_logger]
struct UartLogger;

unsafe impl defmt::Logger for UartLogger {
    fn acquire() {
        // SAFETY: released in `release`, which defmt always calls after `acquire`.
        let restore = unsafe { critical_section::acquire() };

        if TAKEN.load(Ordering::Relaxed) {
            panic!("defmt logger taken reentrantly");
        }
        TAKEN.store(true, Ordering::Relaxed);

        // SAFETY: we hold the critical section.
        unsafe {
            *CS_RESTORE.get() = restore;
            ENCODER.get().start_frame(write_to_uart);
        }
    }

    unsafe fn flush() {
        // SAFETY: defmt only calls this between `acquire` and `release`.
        if let Some(uart) = unsafe { UART.get() } {
            let _ = uart.blocking_flush();
        }
    }

    unsafe fn release() {
        // SAFETY: defmt only calls this after `acquire`, so we hold the critical section.
        unsafe {
            ENCODER.get().end_frame(write_to_uart);
            TAKEN.store(false, Ordering::Relaxed);
            critical_section::release(*CS_RESTORE.get());
        }
    }

    unsafe fn write(bytes: &[u8]) {
        // SAFETY: defmt only calls this between `acquire` and `release`.
        unsafe { ENCODER.get().write(bytes, write_to_uart) };
    }
}
