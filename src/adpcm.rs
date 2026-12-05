//! Oki MSM6258V 4-bit ADPCM voice synthesizer and 2nd-order Butterworth low-pass filter.

const STEP_SIZE_TABLE: [i32; 49] = [
    16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411,
    1552,
];

const STEP_INDEX_ADJ: [isize; 16] = [
    -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8,
];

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
/// [`BiquadLpf::x68000_adpcm_62500hz`] (also [`Default::default`]) provides the
/// `fc = 6,800 Hz`, `fs = 62,500 Hz`, `Q = 1/sqrt(2)` Butterworth reconstruction filter
/// modeling the Sharp X68000's MSM6258V analog active filter.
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

/// Alias for [`BiquadLpf`] used for ADPCM analog reconstruction filtering.
pub type AdpcmLpf = BiquadLpf;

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

    /// 2nd-order Butterworth LPF preset for `fc = 6,800 Hz`, `fs = 62,500 Hz`, `Q = 1/sqrt(2)`.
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

/// Oki MSM6258V 4-bit ADPCM voice synthesizer core.
#[derive(Debug, Clone)]
pub struct Msm6258v {
    active: bool,
    recording: bool,
    data_byte: u8,
    has_byte: bool,
    high_nibble_next: bool,
    /// Decoded 12-bit signed PCM value (`-2048..=2047`).
    signal: i32,
    step_index: usize,
}

impl Default for Msm6258v {
    fn default() -> Self {
        Self::new()
    }
}

impl Msm6258v {
    /// Creates a new MSM6258V instance in its stopped/reset state.
    pub const fn new() -> Self {
        Self {
            active: false,
            recording: false,
            data_byte: 0,
            has_byte: false,
            high_nibble_next: false,
            signal: 0,
            step_index: 0,
        }
    }

    /// Resets the chip to its power-on state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Returns `true` when playback or recording is active.
    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    /// Returns `true` when in recording mode.
    #[inline]
    pub const fn is_recording(&self) -> bool {
        self.recording
    }

    /// Returns `true` when the chip is asserting its DMA request (`DRQ`) for the next byte.
    #[inline]
    pub const fn dma_request(&self) -> bool {
        self.active && !self.has_byte
    }

    /// Reads the MSM6258V status register (`0xC0` when active, `0x40` when idle).
    #[inline]
    pub const fn read_status(&self) -> u8 {
        if self.active { 0xC0 } else { 0x40 }
    }

    /// Writes the MSM6258V command register:
    /// - bit 0: stop / reset decoder state
    /// - bit 1: start playback (resets decoder state)
    /// - bit 2: start recording
    pub fn write_command(&mut self, val: u8) {
        if (val & 0x01) != 0 {
            self.active = false;
            self.recording = false;
            self.has_byte = false;
            self.high_nibble_next = false;
            self.signal = 0;
            self.step_index = 0;
        } else if (val & 0x02) != 0 {
            self.active = true;
            self.recording = false;
            self.has_byte = false;
            self.high_nibble_next = false;
            self.signal = 0;
            self.step_index = 0;
        } else if (val & 0x04) != 0 {
            self.active = true;
            self.recording = true;
        }
    }

    /// Latches the next packed ADPCM byte (low nibble played first, then high nibble).
    #[inline]
    pub fn write_data(&mut self, byte: u8) {
        self.data_byte = byte;
        self.has_byte = true;
        self.high_nibble_next = false;
    }

    /// Returns the current 12-bit signed PCM output (`-2048..=2047`), or `0` when stopped.
    #[inline]
    pub const fn signal_12bit(&self) -> i16 {
        if self.active { self.signal as i16 } else { 0 }
    }

    /// Returns the current output scaled by `<< 3` (`-16384..=16376`) for clean mixing headroom
    /// alongside 16-bit FM output, or `0` when stopped.
    #[inline]
    pub const fn signal_i16(&self) -> i16 {
        if self.active { (self.signal << 3) as i16 } else { 0 }
    }

    /// Decodes a single 4-bit ADPCM nibble and updates the internal 12-bit signal and step index.
    #[inline]
    pub fn decode_nibble(&mut self, nibble: u8) -> i16 {
        let step = STEP_SIZE_TABLE[self.step_index];
        let mut diff = step >> 3;
        if (nibble & 1) != 0 {
            diff += step >> 2;
        }
        if (nibble & 2) != 0 {
            diff += step >> 1;
        }
        if (nibble & 4) != 0 {
            diff += step;
        }
        if (nibble & 8) != 0 {
            self.signal = (self.signal - diff).max(-2048);
        } else {
            self.signal = (self.signal + diff).min(2047);
        }
        self.step_index =
            (self.step_index as isize + STEP_INDEX_ADJ[(nibble & 0x0F) as usize]).clamp(0, 48)
                as usize;
        self.signal as i16
    }

    /// Advances playback by one ADPCM sample period.
    ///
    /// Consumes the low nibble then the high nibble of the latched byte, returning `Some(signal_12bit)`
    /// if a nibble was decoded or `None` if inactive / waiting for data.
    #[inline]
    pub fn step_sample(&mut self) -> Option<i16> {
        if !self.active || !self.has_byte {
            return None;
        }
        let nibble = if self.high_nibble_next {
            self.high_nibble_next = false;
            self.has_byte = false;
            self.data_byte >> 4
        } else {
            self.high_nibble_next = true;
            self.data_byte & 0x0F
        };
        Some(self.decode_nibble(nibble))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dma_request_handshake_clears_on_write_and_reasserts_after_two_samples() {
        let mut adpcm = Msm6258v::new();
        assert!(!adpcm.dma_request());
        assert_eq!(adpcm.read_status(), 0x40);

        adpcm.write_command(0x02);
        assert!(adpcm.dma_request());
        assert_eq!(adpcm.read_status(), 0xC0);

        adpcm.write_data(0x73);
        assert!(!adpcm.dma_request());

        assert!(adpcm.step_sample().is_some());
        assert!(!adpcm.dma_request());

        assert!(adpcm.step_sample().is_some());
        assert!(adpcm.dma_request());
    }

    #[test]
    fn biquad_lpf_preserves_dc_and_attenuates_high_frequency() {
        let mut lpf = AdpcmLpf::x68000_adpcm_62500hz();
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
}
