//! Analog-stage reconstruction filters and DC blockers (`no_std`).
//!
//! Models external board-level analog circuitry (reconstruction low-pass filters,
//! RC filters, and AC-coupling DC blockers) separately from sound-chip cores.

#[inline]
const fn f32_abs(x: f32) -> f32 {
    if x < 0.0 { -x } else { x }
}

#[inline]
fn round_to_i16(y: f32) -> i16 {
    let clamped = if y > i16::MAX as f32 {
        i16::MAX as f32
    } else if y < i16::MIN as f32 {
        i16::MIN as f32
    } else {
        y
    };
    if clamped >= 0.0 {
        (clamped + 0.5) as i16
    } else {
        (clamped - 0.5) as i16
    }
}

/// 2nd-order Direct Form II Transposed biquad low-pass filter (`no_std`).
///
/// [`BiquadLpf::x68000_adpcm_62500hz`] provides the `fc = 6,800 Hz`, `fs = 62,500 Hz`,
/// `Q = 1/sqrt(2)` Butterworth reconstruction filter modeling the Sharp X68000's
/// external MSM6258V active analog filter.
#[derive(Debug, Clone, Copy)]
pub struct BiquadLpf {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Default for BiquadLpf {
    fn default() -> Self {
        Self::x68000_adpcm_62500hz()
    }
}

impl BiquadLpf {
    /// Creates a biquad filter with custom normalized Direct Form II Transposed coefficients.
    pub const fn new(b0: f32, b1: f32, b2: f32, a1: f32, a2: f32) -> Self {
        Self {
            b0,
            b1,
            b2,
            a1,
            a2,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// 2nd-order Butterworth LPF preset for `fc = 6,800 Hz`, `fs = 62,500 Hz`, `Q = 1/sqrt(2)`
    /// (Sharp X68000 MSM6258V external reconstruction filter).
    pub const fn x68000_adpcm_62500hz() -> Self {
        // w0 = 2*pi*6800/62500, cos_w0 = 0.77530133, sin_w0 = 0.63159152,
        // alpha = sin_w0 / sqrt(2) = 0.44660264, a0 = 1 + alpha = 1.44660264.
        Self::new(
            0.077_664_27,
            0.155_328_54,
            0.077_664_27,
            -1.071_892_6,
            0.382_549_67,
        )
    }

    /// Clears the internal filter delay state.
    #[inline]
    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    /// Returns `true` when both filter delay registers have settled to exact zero.
    #[inline]
    pub const fn is_settled(&self) -> bool {
        self.z1 == 0.0 && self.z2 == 0.0
    }

    /// Filters one PCM sample.
    #[inline]
    pub fn process(&mut self, input: i16) -> i16 {
        if input == 0 && f32_abs(self.z1) < 1e-3 && f32_abs(self.z2) < 1e-3 {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0;
        }
        let x = input as f32;
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        round_to_i16(y)
    }
}

/// 1st-order RC low-pass filter (`no_std`).
///
/// Models a simple passive analog RC low-pass stage (`y[n] = y[n-1] + alpha * (x[n] - y[n-1])`).
#[derive(Debug, Clone, Copy)]
pub struct OnePoleLpf {
    alpha: f32,
    state: f32,
}

impl OnePoleLpf {
    /// Creates a 1st-order LPF with smoothing coefficient `alpha` in `(0.0, 1.0]`.
    pub const fn with_alpha(alpha: f32) -> Self {
        Self { alpha, state: 0.0 }
    }

    /// Creates a 1st-order RC LPF for cutoff `cutoff_hz` at sample rate `sample_rate_hz`,
    /// using the bilinear-free RC approximation `alpha = (2*pi*fc) / (2*pi*fc + fs)`.
    pub fn from_cutoff(cutoff_hz: f32, sample_rate_hz: f32) -> Self {
        let rc_omega = 2.0 * core::f32::consts::PI * cutoff_hz;
        let alpha = (rc_omega / (rc_omega + sample_rate_hz)).clamp(0.0, 1.0);
        Self::with_alpha(alpha)
    }

    /// Resets the filter state to zero.
    #[inline]
    pub fn reset(&mut self) {
        self.state = 0.0;
    }

    /// Filters one PCM sample.
    #[inline]
    pub fn process(&mut self, input: i16) -> i16 {
        if input == 0 && f32_abs(self.state) < 1e-3 {
            self.state = 0.0;
            return 0;
        }
        self.state += self.alpha * (input as f32 - self.state);
        round_to_i16(self.state)
    }
}

/// 1st-order AC-coupling DC blocker (`no_std`).
///
/// Models a series coupling capacitor (`y[n] = x[n] - x[n-1] + r * y[n-1]`), useful for
/// removing the unipolar DC offset from analog SSG / PSG outputs (`ANALOG A/B/C`).
#[derive(Debug, Clone, Copy)]
pub struct DcBlocker {
    r: f32,
    prev_in: f32,
    prev_out: f32,
}

impl Default for DcBlocker {
    fn default() -> Self {
        Self::new(0.995)
    }
}

impl DcBlocker {
    /// Creates a DC blocker with pole radius `r` (typically `0.990..=0.999`).
    pub const fn new(r: f32) -> Self {
        Self {
            r,
            prev_in: 0.0,
            prev_out: 0.0,
        }
    }

    /// Creates a DC blocker targeting high-pass cutoff `cutoff_hz` at `sample_rate_hz`.
    pub fn from_cutoff(cutoff_hz: f32, sample_rate_hz: f32) -> Self {
        let omega = 2.0 * core::f32::consts::PI * cutoff_hz / sample_rate_hz;
        let r = (1.0 - omega).clamp(0.0, 0.9999);
        Self::new(r)
    }

    /// Resets the internal filter state to zero.
    #[inline]
    pub fn reset(&mut self) {
        self.prev_in = 0.0;
        self.prev_out = 0.0;
    }

    /// Removes DC offset from one PCM sample.
    #[inline]
    pub fn process(&mut self, input: i16) -> i16 {
        let x = input as f32;
        let y = x - self.prev_in + self.r * self.prev_out;
        self.prev_in = x;
        self.prev_out = if f32_abs(y) < 1e-6 && input == 0 {
            0.0
        } else {
            y
        };
        round_to_i16(self.prev_out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn biquad_lpf_preserves_dc_and_attenuates_high_frequency() {
        let mut lpf = BiquadLpf::x68000_adpcm_62500hz();
        let mut y = 0i16;
        for _ in 0..256 {
            y = lpf.process(10_000);
        }
        assert!((9_995..=10_005).contains(&y), "DC output={y}");

        lpf.reset();
        let mut peak = 0i16;
        for i in 0..256 {
            let x = if (i & 2) == 0 { 10_000 } else { -10_000 };
            let out = lpf.process(x);
            if i >= 64 {
                peak = peak.max(out.abs());
            }
        }
        assert!(peak < 3_500, "15.625 kHz peak={peak} was not attenuated");
    }

    #[test]
    fn one_pole_lpf_tracks_dc_and_smooths_nyquist() {
        let mut lpf = OnePoleLpf::from_cutoff(4_000.0, 55_467.0);
        let mut y = 0i16;
        for _ in 0..256 {
            y = lpf.process(8_000);
        }
        assert!((7_990..=8_005).contains(&y), "DC output={y}");

        lpf.reset();
        let mut peak = 0i16;
        for i in 0..128 {
            let x = if (i & 1) == 0 { 8_000 } else { -8_000 };
            let out = lpf.process(x);
            if i >= 32 {
                peak = peak.max(out.abs());
            }
        }
        assert!(peak < 3_000, "Nyquist peak={peak} was not attenuated");
    }

    #[test]
    fn dc_blocker_removes_constant_offset_and_passes_ac() {
        let mut dc = DcBlocker::from_cutoff(20.0, 55_467.0);
        let mut y = 0i16;
        for _ in 0..4000 {
            y = dc.process(4_000);
        }
        assert!(y.abs() < 20, "DC offset did not decay: {y}");

        dc.reset();
        let mut peak = 0i16;
        for i in 0..256 {
            let x = if (i & 8) == 0 { 4_000 } else { 0 };
            let out = dc.process(x);
            if i >= 64 {
                peak = peak.max(out.abs());
            }
        }
        assert!(peak > 1_500, "AC square wave was over-attenuated: {peak}");
    }
}
