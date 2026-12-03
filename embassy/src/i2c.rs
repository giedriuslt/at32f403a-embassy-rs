//! Async I²C master (one peripheral instance at a time) for the AT32F403A's
//! STM32F1-style I²C blocks.
//!
//! Timing follows the vendor `i2c_init` formulas: `CLKFREQ = PCLK / 1 MHz`,
//! standard mode `SPEED = PCLK / (2 × Hz)` (minimum 4), fast mode
//! `SPEED = PCLK / (3 × Hz)` at duty 2:1 or `PCLK / (25 × Hz)` at duty 16:9,
//! rise time `freq_MHz + 1` (standard) or `freq_MHz × 0.3 + 1` (fast, up to
//! 400 kHz). I2C1/I2C2 sit on APB1; **I2C3 sits on APB2** (vendor
//! `i2c_init`), so its configuration takes the APB2 clock.
//!
//! Transaction sequences follow the vendor `i2c_application` library:
//! START → address (wait `STARTF`, then `ADDR7F`, ACK-checked) → the
//! 1/2/3-byte read endgames with ACK and POS (`MACKCTRL`) → STOP. Like the
//! vendor, every receive begins by resetting the master ACK state (POS to
//! the current byte, ACK enabled) — the peripheral latches no per-transfer
//! defaults, so the endgame state of one read must not leak into the next. The
//! `ADDR7F` flag is cleared by reading STS1 then STS2, as the F1-style
//! hardware requires.
//!
//! The driver is interrupt-driven: the board's `I2Cn_EVT` and `I2Cn_ERR`
//! handlers call [`on_interrupt`], which wakes the task waiting for the next
//! status change. Every wait is bounded by an Embassy timeout; a transfer
//! that cannot progress latches its error and stops generating START/STOP.
//!
//! A START that never shows up (`STARTF` times out) or a `BUSYF` that never
//! clears resets the controller itself (`CTRL1.RESET`, timing kept; see
//! [`I2c::reset`]). The AT32F403A errata (ES0002, 1.4.2, rev A silicon)
//! lists a dropped START condition, and the FNB58's rev-B part was seen
//! doing the same (see [`I2c::wait_bus_free`]): after it the controller
//! sat with START and STOP both requested and issued nothing until a
//! reset, so freeing the lines alone did not recover the bus.

use embassy_time::Duration;

use crate::pac::at32f403a::i2c1::RegisterBlock;
use crate::pac::at32f403a::{CRM, I2C1, I2C2};

/// Default per-step deadline; generous for a 100 kHz bus with clock
/// stretching (a stuck bus fails at this bound rather than hanging).
const STEP_TIMEOUT: Duration = Duration::from_millis(50);

/// The loop count of [`I2c::wait_bus_free`]'s spin: the previous
/// transfer's STOP finishes within a few microseconds of its return, so
/// the wait usually costs one look. (`cortex_m::asm::delay` counts loop
/// iterations of roughly three CPU cycles each, not cycles.)
const FREE_POLL: u32 = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    #[error("the peripheral did not reach the expected state in time")]
    Timeout,
    #[error("arbitration lost")]
    ArbitrationLoss,
    #[error("bus error (misplaced START/STOP, no external pull-ups)")]
    Bus,
    #[error("data overrun/underrun")]
    Overrun,
    #[error("SMBus timeout")]
    ClockTimeout,
    #[error("the address or data was not acknowledged")]
    NoAcknowledge(NoAcknowledgeSource),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoAcknowledgeSource {
    Address,
    Data,
}

impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        match self {
            Self::NoAcknowledge(source) => {
                embedded_hal::i2c::ErrorKind::NoAcknowledge(match source {
                    NoAcknowledgeSource::Address => embedded_hal::i2c::NoAcknowledgeSource::Address,
                    NoAcknowledgeSource::Data => embedded_hal::i2c::NoAcknowledgeSource::Data,
                })
            }
            Self::ArbitrationLoss => embedded_hal::i2c::ErrorKind::ArbitrationLoss,
            Self::Bus => embedded_hal::i2c::ErrorKind::Bus,
            Self::Overrun => embedded_hal::i2c::ErrorKind::Overrun,
            _ => embedded_hal::i2c::ErrorKind::Other,
        }
    }
}

pub type Result<T> = core::result::Result<T, Error>;

/// Fast-mode duty cycle (vendor `i2c_fsmode_duty_cycle_type`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Duty {
    /// SCL high:low = 1:2 (`SPEED = PCLK / (3 × Hz)`).
    Duty2To1,
    /// SCL high:low = 9:16 (`SPEED = PCLK / (25 × Hz)`).
    Duty16To9,
}

/// Bus speed selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Speed {
    /// Up to 100 kHz.
    Standard,
    /// Up to 400 kHz with the given duty cycle.
    Fast(Duty),
}

impl Speed {
    fn hz(self) -> u32 {
        match self {
            Self::Standard => 100_000,
            Self::Fast(_) => 400_000,
        }
    }
}

/// Computed `CLKCTRL`/`TMRISE` values for one configuration; pure, so it
/// can be tested on the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// `CTRL2.CLKFREQ`: the peripheral's PCLK in MHz.
    pub clkfreq: u8,
    /// `CLKCTRL.SPEED`: the divider value.
    pub speed: u16,
    /// `CLKCTRL.SPEEDMODE`: fast mode.
    pub fast: bool,
    /// `CLKCTRL.DUTYMODE`: 16:9 duty in fast mode.
    pub duty_16_9: bool,
    /// `TMRISE.RISETIME`.
    pub risetime: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum ConfigError {
    #[error("PCLK must be a whole number of MHz")]
    ClockNotMhz,
    #[error("the computed CLKCTRL.SPEED value does not fit 12 bits")]
    SpeedRange,
    #[error("PCLK is too high for this bus speed (SPEED below the minimum)")]
    SpeedTooLow,
}

/// Compute the F1-style timing registers for `bus_hz` from a peripheral
/// clocked at `pclk_hz`, exactly as the vendor `i2c_init` does.
pub fn compute_timing(pclk_hz: u32, bus: Speed) -> core::result::Result<Timing, ConfigError> {
    let freq_mhz = pclk_hz / 1_000_000;
    if freq_mhz == 0 || !pclk_hz.is_multiple_of(1_000_000) || freq_mhz > u8::MAX as u32 {
        return Err(ConfigError::ClockNotMhz);
    }
    let freq_mhz = freq_mhz as u8;
    match bus {
        Speed::Standard => {
            // Standard mode: SPEED = PCLK / (2 × Hz), minimum 4.
            let speed = (pclk_hz / (bus.hz() * 2)) as u16;
            let speed = if speed < 4 { 4 } else { speed };
            if speed > 0x0FFF {
                return Err(ConfigError::SpeedRange);
            }
            let rise = (u16::from(freq_mhz) + 1).min(0x3F) as u8;
            Ok(Timing {
                clkfreq: freq_mhz,
                speed,
                fast: false,
                duty_16_9: false,
                risetime: rise,
            })
        }
        Speed::Fast(duty) => {
            let (div, duty_16_9) = match duty {
                Duty::Duty2To1 => (3u32, false),
                Duty::Duty16To9 => (25u32, true),
            };
            let mut speed = (pclk_hz / (bus.hz() * div)) as u16;
            if speed == 0 {
                speed = 1;
            }
            if speed > 0x0FFF {
                return Err(ConfigError::SpeedRange);
            }
            // Fast mode rise time for <= 400 kHz.
            let rise = ((u16::from(freq_mhz) * 300) / 1000 + 1).min(0x3F) as u8;
            Ok(Timing {
                clkfreq: freq_mhz,
                speed,
                fast: true,
                duty_16_9,
                risetime: rise,
            })
        }
    }
}

/// A RAM record of the bus: one entry per [`I2c::transaction`], in call
/// order from the first one after boot until the table is full.
///
/// Behind the crate's `trace` feature. Added for the FNB58 start-up
/// investigation (r254): on that board a transfer early in boot failed
/// on some firmware images and not on others, and nothing on the console
/// said which transfer, with which error, or what the lines looked like
/// (the answer is in [`I2c::wait_bus_free`]). The table costs one entry
/// per transfer and is inert unless something reads it.
#[cfg(feature = "trace")]
pub mod trace {
    use super::{Error, NoAcknowledgeSource};

    /// Entries held: 256 transfers cover a whole boot with the meter,
    /// accelerometer and PD start-up traffic, at 24 bytes each.
    pub const CAP: usize = 256;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Entry {
        /// The cycle counter at the call and at the return. Raw counts:
        /// the counter wraps every 22.4 s at 192 MHz, and reads 0 until
        /// [`enable_cycle_counter`] (or anything else) starts it — only
        /// differences are meaningful.
        pub start: u32,
        pub end: u32,
        /// The 7-bit address, or 0xff for a marker (see [`mark`]).
        pub address: u8,
        /// The operations, two bits each, least significant pair first:
        /// bit 0 write, bit 1 read.
        pub ops: u8,
        /// Their byte lengths, four bits each (capped at 15), for the
        /// first two operations.
        pub lens: u8,
        /// 0 for success, otherwise [`code`]'s number for the error.
        pub result: u8,
        /// The lines at the call and at the return: bit 1 SCL, bit 0
        /// SDA. Read on PB6/PB7 — I2C1 on that board; the table is
        /// written for I2C1 and I2C2 alike.
        pub pins_in: u8,
        pub pins_out: u8,
        /// The longest interval between two status polls inside the
        /// transfer, in cycle-counter units: what an interrupt or
        /// anything else took away from the driver mid-transfer.
        pub longest_poll_gap: u32,
        /// When it began (the cycle counter at its first poll) and the
        /// status flag the driver was waiting for: 1 STARTF, 2 ADDR7F,
        /// 3 TDBE, 4 TDC, 5 RDBF, 6 the bus-free wait before a START.
        pub gap_start: u32,
        pub gap_step: u8,
        /// STS1 and STS2 raw at the return.
        pub sts1: u16,
        pub sts2: u16,
    }

    pub const EMPTY: Entry = Entry {
        start: 0,
        end: 0,
        address: 0,
        ops: 0,
        lens: 0,
        result: 0,
        pins_in: 0,
        pins_out: 0,
        longest_poll_gap: 0,
        gap_start: 0,
        gap_step: 0,
        sts1: 0,
        sts2: 0,
    };

    struct Table {
        entries: [Entry; CAP],
        len: usize,
        dropped: u32,
        last_poll: u32,
        gap: u32,
        gap_start: u32,
        gap_step: u8,
        /// Cycles to wait before a transfer's START (0 = none): see
        /// [`set_start_delay`].
        start_delay: u32,
    }

    // SAFETY of every access: one core, and no transfer yields — the
    // writer finishes its entry without being preempted by the reader.
    static mut TABLE: Table = Table {
        entries: [EMPTY; CAP],
        len: 0,
        dropped: 0,
        last_poll: 0,
        gap: 0,
        gap_start: 0,
        gap_step: 0,
        start_delay: 0,
    };

    /// Wait `cycles` before every transfer's START, on top of whatever
    /// the callers already leave between transfers. This is a timing
    /// knob that can be changed WITHOUT reflashing: on the FNB58 a
    /// transfer early in boot fails on some firmware images and not on
    /// others with no difference in the driver's code, so the dependence
    /// has to be on timing this small — and one image re-booted across a
    /// sweep of values can show where the edge is.
    pub fn set_start_delay(cycles: u32) {
        // SAFETY: see TABLE.
        let table = unsafe { &mut *table() };
        table.start_delay = cycles;
    }

    fn table() -> *mut Table {
        core::ptr::addr_of_mut!(TABLE)
    }

    /// An [`Error`] as the number [`Entry::result`] carries: 1 Timeout,
    /// 2 ArbitrationLoss, 3 Bus, 4 Overrun, 5 ClockTimeout, 6 a missing
    /// acknowledge of the address, 7 of a data byte.
    pub fn code(error: &Error) -> u8 {
        match error {
            Error::Timeout => 1,
            Error::ArbitrationLoss => 2,
            Error::Bus => 3,
            Error::Overrun => 4,
            Error::ClockTimeout => 5,
            Error::NoAcknowledge(NoAcknowledgeSource::Address) => 6,
            Error::NoAcknowledge(NoAcknowledgeSource::Data) => 7,
        }
    }

    /// Start the core's cycle counter, which the entries are timed with.
    /// Starting it twice is harmless.
    pub fn enable_cycle_counter() {
        // SAFETY: the core's debug registers carry no pin or peripheral
        // state; starting the counter is all this does.
        let mut core = unsafe { cortex_m::peripheral::Peripherals::steal() };
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();
    }

    /// Put a marker row between transfers: `address` 0xff, `tag` in
    /// `ops`, and the lines before and after whatever is being marked.
    pub fn mark(tag: u8, pins_before: u8, pins_after: u8) {
        let now = cycles();
        push(Entry {
            start: now,
            end: now,
            address: 0xff,
            ops: tag,
            lens: 0,
            result: 0,
            pins_in: pins_before,
            pins_out: pins_after,
            longest_poll_gap: 0,
            gap_start: 0,
            gap_step: 0,
            sts1: 0,
            sts2: 0,
        });
    }

    /// The entries recorded so far, and how many found the table full.
    pub fn with_entries<R>(read: impl FnOnce(&[Entry]) -> R) -> (R, u32) {
        // SAFETY: see TABLE.
        let table = unsafe { &*table() };
        (read(&table.entries[..table.len]), table.dropped)
    }

    pub(super) fn cycles() -> u32 {
        cortex_m::peripheral::DWT::cycle_count()
    }

    fn push(entry: Entry) {
        // SAFETY: see TABLE.
        let table = unsafe { &mut *table() };
        if table.len == CAP {
            table.dropped += 1;
            return;
        }
        table.entries[table.len] = entry;
        table.len += 1;
    }

    /// A transfer starts: its time, with the poll-gap watch reset.
    pub(super) fn begin() -> u32 {
        let now = cycles();
        // SAFETY: see TABLE.
        let table = unsafe { &mut *table() };
        table.last_poll = now;
        table.gap = 0;
        table.gap_step = 0;
        now
    }

    /// One status poll at `now`, while waiting for `step`: keep the
    /// longest interval since the previous one, and where it was.
    pub(super) fn poll(step: u8, now: u32) {
        // SAFETY: see TABLE.
        let table = unsafe { &mut *table() };
        let gap = now.wrapping_sub(table.last_poll);
        if gap > table.gap {
            table.gap = gap;
            table.gap_start = table.last_poll;
            table.gap_step = step;
        }
        table.last_poll = now;
    }

    pub(super) fn start_delay() -> u32 {
        // SAFETY: see TABLE.
        unsafe { (*table()).start_delay }
    }

    /// A transfer returns.
    pub(super) fn record(
        start: u32,
        address: u8,
        ops: u8,
        lens: u8,
        result: u8,
        pins_in: u8,
        pins_out: u8,
        sts1: u16,
        sts2: u16,
    ) {
        push(Entry {
            start,
            end: cycles(),
            address,
            ops,
            lens,
            result,
            pins_in,
            pins_out,
            longest_poll_gap: table_gap(),
            gap_start: table_gap_start(),
            gap_step: table_gap_step(),
            sts1,
            sts2,
        });
    }

    fn table_gap() -> u32 {
        // SAFETY: see TABLE.
        unsafe { (*table()).gap }
    }

    fn table_gap_start() -> u32 {
        // SAFETY: see TABLE.
        unsafe { (*table()).gap_start }
    }

    fn table_gap_step() -> u8 {
        // SAFETY: see TABLE.
        unsafe { (*table()).gap_step }
    }

    /// The lines just now: bit 1 SCL, bit 0 SDA (I2C1 on PB6/PB7).
    pub fn pins() -> u8 {
        // SAFETY: a read of port B's input register at the PAC's constant address.
        let idt = unsafe { &*crate::pac::at32f403a::GPIOB::ptr() }
            .idt()
            .read();
        (u8::from(idt.idt6().bit()) << 1) | u8::from(idt.idt7().bit())
    }
}

/// Which APB bus a peripheral instance hangs from (vendor `i2c_init`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Instance {
    /// I2C1 and I2C2: APB1.
    Apb1,
    /// I2C3: APB2.
    Apb2,
}

/// The async I²C master over one peripheral instance.
pub struct I2c {
    i2c: &'static RegisterBlock,
    /// APB prescaler bit position is per-instance; clock enable is done in `new`.
    _instance: Instance,
}

impl I2c {
    /// Create the driver over `I2C1` and program its timing.
    ///
    /// # Safety
    ///
    /// The caller must exclusively own the peripheral and its `I2C1_EVT` /
    /// `I2C1_ERR` vectors (both routed to handlers that call
    /// [`on_interrupt`]) before any transfer. Pin muxing is the board's job.
    pub unsafe fn new_i2c1(pclk_hz: u32, speed: Speed) -> core::result::Result<Self, ConfigError> {
        let timing = compute_timing(pclk_hz, speed)?;
        // SAFETY: clock setup under this constructor's exclusive-ownership contract.
        let crm = unsafe { CRM::steal() };
        critical_section::with(|_| {
            crm.apb1en().modify(|_, w| w.i2c1().bit(true));
        });
        // SAFETY: the peripheral's static register block, exclusively owned by
        // this constructor's contract.
        let i2c = unsafe { &*I2C1::ptr() };
        let this = Self {
            i2c,
            _instance: Instance::Apb1,
        };
        this.apply_timing(timing);
        Ok(this)
    }

    /// Create the driver over `I2C2` (APB1) and program its timing.
    ///
    /// # Safety
    ///
    /// Same contract as [`Self::new_i2c1`], with the `I2C2_EVT` / `I2C2_ERR`
    /// vectors.
    pub unsafe fn new_i2c2(pclk_hz: u32, speed: Speed) -> core::result::Result<Self, ConfigError> {
        let timing = compute_timing(pclk_hz, speed)?;
        // SAFETY: clock setup under this constructor's exclusive-ownership contract.
        let crm = unsafe { CRM::steal() };
        critical_section::with(|_| {
            crm.apb1en().modify(|_, w| w.i2c2().bit(true));
        });
        // SAFETY: the peripheral's static register block, exclusively owned by
        // this constructor's contract.
        let i2c = unsafe { &*I2C2::ptr() };
        let this = Self {
            i2c,
            _instance: Instance::Apb1,
        };
        this.apply_timing(timing);
        Ok(this)
    }

    /// Reset the controller (`CTRL1.RESET`), keeping its timing.
    ///
    /// Clears what the controller alone holds: a pending START or STOP
    /// request, a `BUSYF` stuck with nothing on the bus, latched error
    /// flags. A dropped START (AT32F403A errata 1.4.2, rev A; seen on
    /// rev B too) leaves the controller issuing no START at all until
    /// this. `CLKFREQ`, `CLKCTRL` and `TMRISE` are restored; the ACK
    /// state is not, and need not be — every START sets it again.
    /// Freeing a slave that holds SDA is a separate matter (the board's
    /// GPIO pin dance).
    pub fn reset(&mut self) {
        self.reset_controller();
    }

    fn reset_controller(&self) {
        reset_block(self.i2c);
    }

    fn apply_timing(&self, timing: Timing) {
        self.i2c
            .ctrl1()
            .modify(|_, w| w.i2cen().variant(I2cenwWO::Disable));
        self.i2c
            .ctrl2()
            .modify(|_, w| unsafe { w.clkfreq().bits(timing.clkfreq) });
        self.i2c.clkctrl().modify(|_, w| {
            unsafe { w.speed().bits(timing.speed) };
            w.speedmode().bit(timing.fast);
            w.dutymode().bit(timing.duty_16_9)
        });
        self.i2c
            .tmrise()
            .modify(|_, w| unsafe { w.risetime().bits(timing.risetime) });
        self.i2c
            .ctrl1()
            .modify(|_, w| w.i2cen().variant(I2cenwWO::Enable));
        // Waits poll STS on an embassy timer (the SPI-review lesson: never
        // depend on interrupt delivery), so the peripheral's interrupt
        // sources stay off; nothing is wired to I2Cn_EVT/I2Cn_ERR.
    }

    fn sts1(&self) -> crate::pac::at32f403a::i2c1::sts1::R {
        self.i2c.sts1().read()
    }

    /// Latched error from the status registers, or the error bits' absence.
    fn check_errors(&self, sts: &crate::pac::at32f403a::i2c1::sts1::R) -> Option<Error> {
        if sts.ackfail().bit() {
            Some(Error::NoAcknowledge(NoAcknowledgeSource::Data))
        } else if sts.arlost().bit() {
            Some(Error::ArbitrationLoss)
        } else if sts.buserr().bit() {
            Some(Error::Bus)
        } else if sts.ouf().bit() {
            Some(Error::Overrun)
        } else if sts.tmout().bit() {
            Some(Error::ClockTimeout)
        } else {
            None
        }
    }

    fn clear_errors(&self) {
        self.i2c.sts1().write(|w| {
            w.ackfail().clear();
            w.arlost().clear();
            w.buserr().clear();
            w.ouf().clear();
            w.tmout().clear();
            w
        });
    }

    fn stop(&self) {
        self.i2c
            .ctrl1()
            .modify(|_, w| w.genstop().variant(GENSTOP_A::Stop));
    }

    /// Wait for the bus to be free before a transfer asks for its START.
    ///
    /// A transfer returns as soon as it has REQUESTED its STOP; the
    /// controller completes the STOP on the bus a few microseconds later,
    /// and the next transfer commonly begins inside that window. A START
    /// requested before the STOP ends is held and generated right after
    /// it. One requested at the instant the STOP completes is dropped:
    /// nothing happens, the STARTF wait runs to its deadline, and the
    /// STOP the error path then adds leaves the controller with both
    /// requests pending — from the second such loss on it issued no
    /// START at all, both lines idle, until a reset. Measured on the
    /// FNB58 with a start-delay knob on one image: the same meter read
    /// succeeded with its START requested roughly 4 us after the previous
    /// return and timed out at roughly 5 us; 4 of 6 boots lost the bus
    /// that way, none at any other delay, and none of 31 boots once this
    /// wait was in. Which transfer pairs land on that instant is a
    /// sub-microsecond property of the code's layout.
    ///
    /// BUSY clears exactly when the controller sees its own STOP, so
    /// waiting for it puts the request after the completion instead of
    /// onto it. A repeated START inside a transfer does not come here:
    /// that bus is legitimately busy. A bus that never frees fails here
    /// without any request pending, which the caller can then unwedge;
    /// the controller is reset on the way out (see [`I2c::reset`]).
    async fn wait_bus_free(&self) -> Result<()> {
        let deadline = embassy_time::Instant::now() + STEP_TIMEOUT;
        loop {
            if !self.i2c.sts2().read().busyf().bit() {
                return Ok(());
            }
            if embassy_time::Instant::now() >= deadline {
                // A BUSYF stuck with the lines idle is the controller's
                // own state (the F1-style hang), which only a reset
                // clears; if a slave really holds the bus the reset is
                // harmless and the caller's unwedge still has to run.
                self.reset_controller();
                return Err(Error::Timeout);
            }
            cortex_m::asm::delay(FREE_POLL);
            #[cfg(feature = "trace")]
            trace::poll(6, trace::cycles());
        }
    }

    /// Wait until `ready` holds, returning its error if a status error
    /// latches first. The waker is registered before the flag check, so an
    /// interrupt between the two only re-polls.
    /// Poll until `ready` holds or the deadline passes. Spin-backed (a
    /// ~10 us cadence) with no interrupt dependency: a masked or
    /// never-firing I2C interrupt can never hang a transfer — the same
    /// lesson the SPI driver learned in review. On timeout a STOP is
    /// issued so the bus is released for the next attempt.
    ///
    /// r170: the inter-poll wait was `Timer::after_micros(100)`, but this
    /// firmware runs embassy-time at a 1 ms tick (tick-hz-1_000), so every
    /// 100 us request rounded UP to a full tick: each flag wait cost >=1 ms
    /// and a transaction ~5 ms (r169's `i2c 10rd=50ms`) — 16x the bus's own
    /// byte time, which alone blew every PD request window (the r115-era
    /// wall). The ~10 us spin keeps the no-interrupt design and the 50 ms
    /// deadline; at 192 MHz it is ~0.5% CPU per active transfer.
    async fn wait_until(
        &self,
        step: u8,
        ready: impl Fn(&crate::pac::at32f403a::i2c1::sts1::R) -> bool,
    ) -> Result<()> {
        let deadline = embassy_time::Instant::now() + STEP_TIMEOUT;
        loop {
            let sts = self.sts1();
            if let Some(error) = self.check_errors(&sts) {
                self.stop();
                self.clear_errors();
                return Err(error);
            }
            if (ready)(&sts) {
                return Ok(());
            }
            if embassy_time::Instant::now() >= deadline {
                self.stop();
                return Err(Error::Timeout);
            }
            cortex_m::asm::delay(1920);
            #[cfg(feature = "trace")]
            trace::poll(step, trace::cycles());
            #[cfg(not(feature = "trace"))]
            let _ = step;
        }
    }

    /// Send START and the address byte, leaving ADDR7F pending. The caller
    /// clears it via [`Self::clear_addr`], which applies the endgame ACK
    /// configuration in the vendor order.
    async fn start_address(&self, address: u8, read: bool) -> Result<()> {
        // Clear errors from any previous transfer before judging this one.
        self.clear_errors();
        // Vendor receive prologue (i2c_memory_read/i2c_master_receive): POS
        // back to "current byte", ACK enabled. The previous receive's
        // endgame leaves ACKEN=0/MACKCTRL=Next behind; if that leaks into
        // this transfer, the first data byte gets NACKed, the slave
        // releases SDA mid-read, and trailing bytes read as 0xFF garbage
        // (silently — a master-side NACK raises no ACKFAIL).
        self.i2c
            .ctrl1()
            .modify(|_, w| w.mackctrl().variant(MACKCTRL_A::Current));
        self.i2c
            .ctrl1()
            .modify(|_, w| w.acken().variant(AckenwWO::Enable));
        self.i2c
            .ctrl1()
            .modify(|_, w| w.genstart().variant(GENSTART_A::Start));
        match self.wait_until(1, |sts| sts.startf().bit()).await {
            // A dropped START (errata 1.4.2): wait_until has just added a
            // STOP request on top of the lost START, the state that
            // issued nothing more until a reset. Reset now instead of
            // leaving both pending.
            Err(Error::Timeout) => {
                self.reset_controller();
                return Err(Error::Timeout);
            }
            result => result?,
        }
        let byte = (address << 1) | u8::from(read);
        self.i2c.dt().write(|w| unsafe { w.dt().bits(byte) });
        self.wait_until(2, |sts| sts.addr7f().bit()).await?;
        Ok(())
    }

    /// Clear ADDR7F (F1-style: read STS1, then STS2). Clearing ADDR ends
    /// the clock stretch and starts the first data byte, so for a receive
    /// the endgame ACK configuration goes around the clear in the vendor
    /// `i2c_memory_read` order: MACKCTRL/ACKEN first, ADDR clear, then the
    /// 2-byte ACKEN.
    fn clear_addr(&self, receive_len: Option<usize>) {
        match receive_len {
            Some(1) => {
                // The only byte is NACKed: disable ACK before the clear.
                self.ack_set(false);
            }
            Some(2) => {
                // POS=Next defers the coming ACKEN=0 to byte 2.
                self.i2c
                    .ctrl1()
                    .modify(|_, w| w.mackctrl().variant(MACKCTRL_A::Next));
            }
            _ => {
                self.ack_set(true);
            }
        }
        let _ = self.sts1();
        let _ = self.i2c.sts2().read();
        if receive_len == Some(2) {
            // Byte 1's ACK is now pipelined; NACK byte 2.
            self.ack_set(false);
        }
    }

    fn ack_set(&self, enable: bool) {
        self.i2c.ctrl1().modify(|_, w| {
            w.acken().variant(if enable {
                AckenwWO::Enable
            } else {
                AckenwWO::Disable
            })
        });
    }

    async fn write_bytes(&self, bytes: &[u8], last_in_transaction: bool) -> Result<()> {
        for &byte in bytes {
            self.wait_until(3, |sts| sts.tdbe().bit()).await?;
            self.i2c.dt().write(|w| unsafe { w.dt().bits(byte) });
        }
        if last_in_transaction {
            self.wait_until(4, |sts| sts.tdc().bit()).await?;
            self.stop();
        }
        Ok(())
    }

    /// The vendor read endgame: exact ACK/POS handling for the last three
    /// bytes (`i2c_application.c` receive sequence). The ACK configuration
    /// around the ADDR clear already happened in [`Self::clear_addr`].
    async fn read_bytes(&self, buffer: &mut [u8]) -> Result<()> {
        // A single byte is NACKed and stopped before it arrives (vendor
        // size==1 flow: ACK off, ADDR clear, STOP, then wait for data).
        if buffer.len() == 1 {
            self.stop();
        }

        let mut remaining = buffer.len();
        let mut index = 0;
        while remaining > 0 {
            if remaining == 1 {
                self.wait_until(5, |sts| sts.rdbf().bit()).await?;
                buffer[index] = self.i2c.dt().read().dt().bits();
                remaining -= 1;
            } else if remaining == 2 {
                self.wait_until(4, |sts| sts.tdc().bit()).await?;
                self.stop();
                buffer[index] = self.i2c.dt().read().dt().bits();
                index += 1;
                buffer[index] = self.i2c.dt().read().dt().bits();
                remaining = 0;
            } else if remaining == 3 {
                self.wait_until(4, |sts| sts.tdc().bit()).await?;
                // NACK from the next received byte on.
                self.ack_set(false);
                buffer[index] = self.i2c.dt().read().dt().bits();
                index += 1;
                self.wait_until(4, |sts| sts.tdc().bit()).await?;
                self.stop();
                buffer[index] = self.i2c.dt().read().dt().bits();
                index += 1;
                buffer[index] = self.i2c.dt().read().dt().bits();
                remaining = 0;
            } else {
                self.wait_until(5, |sts| sts.rdbf().bit()).await?;
                buffer[index] = self.i2c.dt().read().dt().bits();
                index += 1;
                remaining -= 1;
            }
        }
        Ok(())
    }
}

impl embedded_hal::i2c::ErrorType for I2c {
    type Error = Error;
}

impl embedded_hal_async::i2c::I2c for I2c {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal_async::i2c::Operation<'_>],
    ) -> Result<()> {
        #[cfg(not(feature = "trace"))]
        {
            self.transfer(address, operations).await
        }
        #[cfg(feature = "trace")]
        {
            let start = trace::begin();
            let delay = trace::start_delay();
            if delay != 0 {
                cortex_m::asm::delay(delay);
            }
            let pins_in = trace::pins();
            let result = self.transfer(address, operations).await;
            // Two bits per operation, the first one in the least significant pair.
            let ops = operations.iter().rev().fold(0, |code, operation| {
                (code << 2)
                    | match operation {
                        embedded_hal_async::i2c::Operation::Write(_) => 1,
                        embedded_hal_async::i2c::Operation::Read(_) => 2,
                    }
            });
            let lens = operations.iter().take(2).enumerate().fold(0, |code, (i, operation)| {
                let len = match operation {
                    embedded_hal_async::i2c::Operation::Write(buffer) => buffer.len(),
                    embedded_hal_async::i2c::Operation::Read(buffer) => buffer.len(),
                };
                code | (len.min(15) as u8) << (4 * i)
            });
            let code = result.as_ref().err().map_or(0, trace::code);
            trace::record(
                start,
                address,
                ops,
                lens,
                code,
                pins_in,
                trace::pins(),
                // The status registers' meaningful bits are the low sixteen.
                self.i2c.sts1().read().bits() as u16,
                self.i2c.sts2().read().bits() as u16,
            );
            result
        }
    }
}

impl I2c {
    /// The transfer itself; [`I2c::transaction`] wraps it for the trace
    /// when that is built in.
    async fn transfer(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal_async::i2c::Operation<'_>],
    ) -> Result<()> {
        // Before the first START: the previous transfer's STOP must be
        // finished (see wait_bus_free).
        self.wait_bus_free().await?;
        let last = operations.len().saturating_sub(1);
        for (i, operation) in operations.iter_mut().enumerate() {
            let is_last = i == last;
            match operation {
                embedded_hal_async::i2c::Operation::Write(buffer) => {
                    self.start_address(address, false).await?;
                    self.clear_addr(None);
                    self.write_bytes(buffer, is_last).await?;
                }
                embedded_hal_async::i2c::Operation::Read(buffer) => {
                    self.start_address(address, true).await?;
                    self.clear_addr(Some(buffer.len()));
                    self.read_bytes(buffer).await?;
                    // Single-byte reads already generated STOP inside the
                    // endgame; longer ones stopped after the final read.
                    let _ = is_last;
                }
            }
        }
        // A read that did not end in STOP (a following WriteRead) leaves the
        // bus held; every path here stops, so nothing to do.
        Ok(())
    }
}

/// Reset one I2C controller (`CTRL1.RESET` set, then cleared), keeping
/// `CTRL2` (`CLKFREQ`), `CLKCTRL` and `TMRISE`, which the reset clears.
/// They are restored with the controller disabled, then it is enabled
/// again if it was enabled before — the order of `apply_timing`.
fn reset_block(i2c: &RegisterBlock) {
    let enabled = i2c.ctrl1().read().i2cen().bit();
    let ctrl2 = i2c.ctrl2().read().bits();
    let clkctrl = i2c.clkctrl().read().bits();
    let tmrise = i2c.tmrise().read().bits();
    i2c.ctrl1().write(|w| w.reset().reset());
    // CTRL1 back to 0: out of reset, I2CEN still off.
    i2c.ctrl1().write(|w| w.reset().not_reset());
    // SAFETY: the values read back from these registers above.
    i2c.ctrl2().write(|w| unsafe { w.bits(ctrl2) });
    i2c.clkctrl().write(|w| unsafe { w.bits(clkctrl) });
    i2c.tmrise().write(|w| unsafe { w.bits(tmrise) });
    if enabled {
        i2c.ctrl1()
            .modify(|_, w| w.i2cen().variant(I2cenwWO::Enable));
    }
}

/// [`I2c::reset`] for I2C1, for a caller that does not hold the driver
/// (the FNB58's bus unwedge runs under the bus mutex, beside it).
///
/// Does nothing while I2C1's clock is off (`CRM.APB1EN.I2C1` clear), e.g.
/// before [`I2c::new_i2c1`] has run: its registers cannot be written
/// then, and there is no controller state to clear.
///
/// # Safety
///
/// No transfer may be in progress on I2C1, and nothing may touch its
/// registers concurrently.
pub unsafe fn reset_i2c1() {
    // SAFETY: a read of the clock-enable register at the PAC's constant address.
    let crm = unsafe { &*CRM::ptr() };
    if !crm.apb1en().read().i2c1().bit() {
        return;
    }
    // SAFETY: exclusive use of I2C1's registers is this function's contract.
    reset_block(unsafe { &*I2C1::ptr() });
}

// The register enums re-exported for the driver's own use.
use crate::pac::at32f403a::i2c1::ctrl1::{AckenwWO, GENSTART_A, GENSTOP_A, I2cenwWO, MACKCTRL_A};

#[cfg(test)]
mod tests;
