//! Timestamped register and PCM sample event types and players for offloaded synthesis.

#[cfg(feature = "alloc")]
use alloc::collections::VecDeque;
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

#[cfg(feature = "alloc")]
use crate::FmChip;

/// Timestamped sound-chip register write event.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct RegEvent {
    /// Native sample clock at which the write occurred.
    pub sample_time: u64,
    /// Target register port (`0` for single-port chips like YM2151).
    pub port: u8,
    /// Register address.
    pub reg: u8,
    /// Register value.
    pub val: u8,
}

impl RegEvent {
    /// Creates a new register write event.
    pub const fn new(sample_time: u64, port: u8, reg: u8, val: u8) -> Self {
        Self {
            sample_time,
            port,
            reg,
            val,
        }
    }

    /// Creates a register write event targeting `port = 0`.
    pub const fn port0(sample_time: u64, reg: u8, val: u8) -> Self {
        Self::new(sample_time, 0, reg, val)
    }
}

/// Timestamped stereo PCM level change (e.g. for offloaded ADPCM mixing).
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct SampleEvent {
    /// Native sample clock at which the level changed.
    pub sample_time: u64,
    pub left: i16,
    pub right: i16,
}

impl SampleEvent {
    pub const fn new(sample_time: u64, left: i16, right: i16) -> Self {
        Self {
            sample_time,
            left,
            right,
        }
    }
}

/// Drives any [`FmChip`] from a queue of timestamped [`RegEvent`]s.
///
/// Consolidates the event-application loop, sample clock tracking, and backlog skip/catch-up
/// logic shared across emulator audio threads and libretro cores.
#[cfg(feature = "alloc")]
#[derive(Debug, Clone)]
pub struct EventPlayer<C> {
    chip: C,
    pending: VecDeque<RegEvent>,
    clock: u64,
}

#[cfg(feature = "alloc")]
impl<C: FmChip> EventPlayer<C> {
    /// Creates a new `EventPlayer` wrapping `chip`.
    pub fn new(chip: C) -> Self {
        Self {
            chip,
            pending: VecDeque::new(),
            clock: 0,
        }
    }

    /// Creates a new `EventPlayer` with pre-allocated event queue capacity.
    pub fn with_capacity(chip: C, capacity: usize) -> Self {
        Self {
            chip,
            pending: VecDeque::with_capacity(capacity),
            clock: 0,
        }
    }

    /// Resets the underlying chip, clears pending events, and resets the sample clock to `0`.
    pub fn reset(&mut self) {
        self.chip.reset();
        self.pending.clear();
        self.clock = 0;
    }

    /// Enqueues a single timestamped register write.
    #[inline]
    pub fn push(&mut self, event: RegEvent) {
        self.pending.push_back(event);
    }

    /// Enqueues an iterator of timestamped register writes.
    #[inline]
    pub fn extend(&mut self, events: impl IntoIterator<Item = RegEvent>) {
        self.pending.extend(events);
    }

    /// Returns the current native sample clock.
    #[inline]
    pub const fn clock(&self) -> u64 {
        self.clock
    }

    /// Sets the sample clock directly (e.g. after external discontinuity handling).
    #[inline]
    pub fn set_clock(&mut self, clock: u64) {
        self.clock = clock;
    }

    /// Returns the number of queued register events not yet applied.
    #[inline]
    pub fn pending_len(&self) -> usize {
        self.pending.len()
    }

    /// Returns a shared reference to the underlying chip.
    #[inline]
    pub const fn chip(&self) -> &C {
        &self.chip
    }

    /// Returns a mutable reference to the underlying chip.
    #[inline]
    pub fn chip_mut(&mut self) -> &mut C {
        &mut self.chip
    }

    /// Applies all queued register events up to and including `target_clock` without synthesizing
    /// audio, and advances `clock` to `target_clock`.
    ///
    /// Useful for dropping excess audio backlog while preserving accurate chip register state.
    pub fn skip_to(&mut self, target_clock: u64) {
        while let Some(ev) = self.pending.front() {
            if ev.sample_time <= target_clock {
                self.chip.write_reg(ev.port, ev.reg, ev.val);
                self.pending.pop_front();
            } else {
                break;
            }
        }
        self.clock = target_clock;
    }

    /// Applies all events due at the current `clock`, synthesizes one native stereo sample, and
    /// increments `clock` by `1`.
    #[inline]
    pub fn next_sample(&mut self) -> (i16, i16) {
        while let Some(ev) = self.pending.front() {
            if ev.sample_time <= self.clock {
                self.chip.write_reg(ev.port, ev.reg, ev.val);
                self.pending.pop_front();
            } else {
                break;
            }
        }
        let sample = self.chip.next_sample();
        self.clock += 1;
        sample
    }

    /// Renders stereo `(left, right)` samples into `out` until `self.clock() == target_clock`.
    pub fn render_until(&mut self, target_clock: u64, out: &mut Vec<(i16, i16)>) {
        if target_clock < self.clock {
            self.clock = target_clock;
            return;
        }
        let n = (target_clock - self.clock) as usize;
        out.reserve(n);
        while self.clock < target_clock {
            out.push(self.next_sample());
        }
    }

    /// Renders interleaved `[L, R, ...]` samples into `out` until `self.clock() == target_clock`.
    pub fn render_until_interleaved(&mut self, target_clock: u64, out: &mut Vec<i16>) {
        if target_clock < self.clock {
            self.clock = target_clock;
            return;
        }
        let n = (target_clock - self.clock) as usize;
        out.reserve(n * 2);
        while self.clock < target_clock {
            let (l, r) = self.next_sample();
            out.push(l);
            out.push(r);
        }
    }
}

/// Plays back timestamped [`SampleEvent`] level changes synchronized to a native sample clock.
#[cfg(feature = "alloc")]
#[derive(Debug, Clone, Default)]
pub struct SampleEventPlayer {
    pending: VecDeque<SampleEvent>,
    current: (i16, i16),
}

#[cfg(feature = "alloc")]
impl SampleEventPlayer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            pending: VecDeque::with_capacity(capacity),
            current: (0, 0),
        }
    }

    pub fn reset(&mut self) {
        self.pending.clear();
        self.current = (0, 0);
    }

    #[inline]
    pub fn push(&mut self, event: SampleEvent) {
        self.pending.push_back(event);
    }

    #[inline]
    pub fn extend(&mut self, events: impl IntoIterator<Item = SampleEvent>) {
        self.pending.extend(events);
    }

    /// Applies all queued events with `sample_time <= clock` and returns the current `(left, right)`.
    #[inline]
    pub fn advance_to(&mut self, clock: u64) -> (i16, i16) {
        while let Some(ev) = self.pending.front() {
            if ev.sample_time <= clock {
                self.current = (ev.left, ev.right);
                self.pending.pop_front();
            } else {
                break;
            }
        }
        self.current
    }

    #[inline]
    pub const fn current(&self) -> (i16, i16) {
        self.current
    }
}

#[cfg(all(test, feature = "alloc", feature = "opm"))]
mod tests {
    use alloc::vec::Vec;
    use super::*;
    use crate::opm::Opm;

    #[test]
    fn event_player_matches_direct_opm_bit_for_bit() {
        let mut direct = Opm::new();
        let mut player = EventPlayer::new(Opm::new());

        let init_regs = [
            (0x20, 0xC4),
            (0x28, 0x4A),
            (0x40, 0x01),
            (0x50, 0x01),
            (0x60, 0x18),
            (0x70, 0x00),
            (0x80, 0x1F),
            (0x90, 0x1F),
            (0x08, 0x78),
        ];
        for (r, v) in init_regs {
            direct.write_reg(r, v);
            player.push(RegEvent::port0(0, r, v));
        }

        let mut direct_samples = Vec::with_capacity(200);
        for _ in 0..100 {
            direct_samples.push(direct.next_sample());
        }
        direct.write_reg(0x28, 0x4E);
        player.push(RegEvent::port0(100, 0x28, 0x4E));
        for _ in 0..100 {
            direct_samples.push(direct.next_sample());
        }

        let mut offloaded = Vec::new();
        player.render_until(200, &mut offloaded);
        assert_eq!(direct_samples, offloaded);
    }
}
