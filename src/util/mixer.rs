//! Board-level stereo audio mixer (`no_std`).
//!
//! Accumulates multiple mono and stereo chip outputs (e.g. OPM + filtered ADPCM on X68000,
//! or YM2203 FM + SSG A/B/C with board-specific gains and panning) in `i32` Q8 fixed-point
//! arithmetic and clamps the final stereo frame to `i16`.

/// Unity gain in Q8 fixed-point format (`256 == 1.0`).
pub const GAIN_UNITY: i32 = 256;

/// Converts a floating-point linear gain (e.g. `0.5`, `1.0`, `1.5`) to Q8 fixed-point.
#[inline]
pub fn gain_from_f32(gain: f32) -> i32 {
    let scaled = gain * (GAIN_UNITY as f32);
    if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    }
}

/// Accumulates multiple audio sources into a single stereo `(left, right)` sample frame (`no_std`).
///
/// Gains use Q8 fixed-point (`256 == 1.0`, `128 == 0.5`, etc.) for zero-overhead integer mixing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StereoMixer {
    left: i64,
    right: i64,
}

impl StereoMixer {
    /// Creates a new empty stereo mixer frame initialized to silence.
    #[inline]
    pub const fn new() -> Self {
        Self { left: 0, right: 0 }
    }

    /// Clears the accumulators back to zero for the next sample frame.
    #[inline]
    pub fn clear(&mut self) {
        self.left = 0;
        self.right = 0;
    }

    /// Adds a stereo `(left, right)` source scaled by Q8 `gain` (`256 == 1.0`).
    #[inline]
    pub fn add_stereo(&mut self, sample: (i16, i16), gain_q8: i32) {
        self.left += (sample.0 as i64) * (gain_q8 as i64);
        self.right += (sample.1 as i64) * (gain_q8 as i64);
    }

    /// Adds a stereo `(left, right)` source with independent Q8 left/right gains.
    #[inline]
    pub fn add_stereo_lr(&mut self, sample: (i16, i16), left_gain_q8: i32, right_gain_q8: i32) {
        self.left += (sample.0 as i64) * (left_gain_q8 as i64);
        self.right += (sample.1 as i64) * (right_gain_q8 as i64);
    }

    /// Adds a mono source equally to both Left and Right channels with Q8 `gain`.
    #[inline]
    pub fn add_mono(&mut self, sample: i16, gain_q8: i32) {
        let v = (sample as i64) * (gain_q8 as i64);
        self.left += v;
        self.right += v;
    }

    /// Adds a mono source with independent Q8 Left and Right gains (for custom panning such as
    /// SSG ABC stereo wiring).
    #[inline]
    pub fn add_mono_panned(&mut self, sample: i16, left_gain_q8: i32, right_gain_q8: i32) {
        let s = sample as i64;
        self.left += s * (left_gain_q8 as i64);
        self.right += s * (right_gain_q8 as i64);
    }

    /// Finalizes the accumulated stereo frame by shifting out Q8 fractional bits and saturating
    /// to `i16`.
    #[inline]
    pub const fn finish(&self) -> (i16, i16) {
        (clamp_i16(self.left >> 8), clamp_i16(self.right >> 8))
    }
}

#[inline]
const fn clamp_i16(v: i64) -> i16 {
    if v > i16::MAX as i64 {
        i16::MAX
    } else if v < i16::MIN as i64 {
        i16::MIN
    } else {
        v as i16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mixer_scales_pans_and_saturates() {
        let mut mix = StereoMixer::new();
        mix.add_stereo((10_000, -10_000), GAIN_UNITY);
        mix.add_mono(4_000, GAIN_UNITY / 2);
        assert_eq!(mix.finish(), (12_000, -8_000));

        mix.clear();
        mix.add_mono_panned(2_000, GAIN_UNITY, GAIN_UNITY / 4);
        assert_eq!(mix.finish(), (2_000, 500));

        mix.clear();
        mix.add_mono(30_000, GAIN_UNITY);
        mix.add_mono(30_000, GAIN_UNITY);
        assert_eq!(mix.finish(), (i16::MAX, i16::MAX));
    }

    #[test]
    fn gain_from_f32_rounds_cleanly() {
        assert_eq!(gain_from_f32(1.0), 256);
        assert_eq!(gain_from_f32(0.5), 128);
        assert_eq!(gain_from_f32(0.25), 64);
    }
}
