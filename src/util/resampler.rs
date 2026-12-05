//! Fixed-ratio rational linear stereo resampler (`no_std`).
//!
//! Converts any native chip sample rate (e.g. 62,500 Hz, 55,930 Hz, 53,267 Hz) to a host
//! output sample rate (e.g. 48,000 Hz or 44,100 Hz) with zero pitch drift.

use crate::util::clock::gcd;

/// Fixed-ratio rational linear resampler for stereo `i16` PCM.
#[derive(Debug, Clone, Copy)]
pub struct RationalResampler {
    num: u32,
    den: u32,
    prev: (i16, i16),
    curr: (i16, i16),
    phase: u32,
    primed: bool,
}

impl RationalResampler {
    /// Creates a new resampler converting from `src_rate` Hz to `dst_rate` Hz.
    ///
    /// # Panics
    /// Panics if `src_rate == 0` or `dst_rate == 0`.
    pub const fn new(src_rate: u32, dst_rate: u32) -> Self {
        assert!(src_rate > 0 && dst_rate > 0, "sample rates must be non-zero");
        let g = gcd(src_rate as u64, dst_rate as u64) as u32;
        Self {
            num: src_rate / g,
            den: dst_rate / g,
            prev: (0, 0),
            curr: (0, 0),
            phase: 0,
            primed: false,
        }
    }

    /// Resets the resampler phase and interpolation history.
    pub fn reset(&mut self) {
        self.prev = (0, 0);
        self.curr = (0, 0);
        self.phase = 0;
        self.primed = false;
    }

    /// Returns the reduced rational ratio `(src_num, dst_den)`.
    #[inline]
    pub const fn ratio(&self) -> (u32, u32) {
        (self.num, self.den)
    }

    /// Fills `out` with resampled stereo `(left, right)` pairs pulled from `next_sample`.
    pub fn fill_stereo(
        &mut self,
        mut next_sample: impl FnMut() -> Option<(i16, i16)>,
        out: &mut [(i16, i16)],
    ) {
        if !self.primed {
            if let Some(first) = next_sample() {
                self.prev = first;
                self.curr = next_sample().unwrap_or(first);
                self.primed = true;
            } else {
                out.fill((0, 0));
                return;
            }
        }

        let den_i64 = self.den as i64;
        for dst in out {
            let p = self.phase as i64;
            let inv = den_i64 - p;
            let l = (self.prev.0 as i64 * inv + self.curr.0 as i64 * p) / den_i64;
            let r = (self.prev.1 as i64 * inv + self.curr.1 as i64 * p) / den_i64;
            *dst = (
                l.clamp(i16::MIN as i64, i16::MAX as i64) as i16,
                r.clamp(i16::MIN as i64, i16::MAX as i64) as i16,
            );

            self.phase += self.num;
            while self.phase >= self.den {
                self.phase -= self.den;
                self.prev = self.curr;
                self.curr = next_sample().unwrap_or((0, 0));
            }
        }
    }

    /// Fills `out` with resampled interleaved `[L, R, L, R, ...]` samples pulled from `next_sample`.
    pub fn fill_interleaved(
        &mut self,
        mut next_sample: impl FnMut() -> Option<(i16, i16)>,
        out: &mut [i16],
    ) {
        if !self.primed {
            if let Some(first) = next_sample() {
                self.prev = first;
                self.curr = next_sample().unwrap_or(first);
                self.primed = true;
            } else {
                out.fill(0);
                return;
            }
        }

        let den_i64 = self.den as i64;
        for frame in out.chunks_exact_mut(2) {
            let p = self.phase as i64;
            let inv = den_i64 - p;
            let l = (self.prev.0 as i64 * inv + self.curr.0 as i64 * p) / den_i64;
            let r = (self.prev.1 as i64 * inv + self.curr.1 as i64 * p) / den_i64;
            frame[0] = l.clamp(i16::MIN as i64, i16::MAX as i64) as i16;
            frame[1] = r.clamp(i16::MIN as i64, i16::MAX as i64) as i16;

            self.phase += self.num;
            while self.phase >= self.den {
                self.phase -= self.den;
                self.prev = self.curr;
                self.curr = next_sample().unwrap_or((0, 0));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reduces_ratio_and_preserves_dc() {
        let mut r = RationalResampler::new(62_500, 48_000);
        assert_eq!(r.ratio(), (125, 96));

        let mut out = [0i16; 96 * 2];
        r.fill_interleaved(|| Some((12_345, -6_789)), &mut out);
        for frame in out.chunks_exact(2) {
            assert_eq!(frame[0], 12_345);
            assert_eq!(frame[1], -6_789);
        }
    }
}
