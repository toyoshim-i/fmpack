//! Yamaha YM2149 / YM2203 SSG (Software-Controlled Sound Generator, AY-3-8910 compatible).
//!
//! Models the 3-channel tone/noise/envelope generator and dual 8-bit I/O ports:
//! - Three 12-bit square-wave tone generators
//! - 5-bit noise generator driven by a 17-bit LFSR (`bit 0 ^ bit 3`)
//! - 16-bit hardware envelope generator with YM2149 32-step logarithmic attenuation curve
//! - Unipolar per-channel analog pin outputs (`ANALOG A`, `ANALOG B`, `ANALOG C`) in `0..=4095`
//! - Dual 8-bit general-purpose I/O ports (`Port A` / `Port B`) with direction control

/// Register readback masks for YM2149 / YM2203 SSG registers `$00..$0F`.
const REG_MASK: [u8; 16] = [
    0xFF, 0x0F, 0xFF, 0x0F, 0xFF, 0x0F, 0x1F, 0xFF,
    0x1F, 0x1F, 0x1F, 0xFF, 0xFF, 0x0F, 0xFF, 0xFF,
];

/// YM2149 / YM2203 32-step logarithmic DAC table (`0..=4095`, ~1.5 dB per step).
///
/// Fixed 4-bit channel levels `1..=15` index `(level << 1) | 1` (`3, 5, ..., 31`), while
/// level `0` outputs exact zero; the 5-bit hardware envelope indexes `0..=31` directly.
pub const SSG_DAC_TABLE: [i16; 32] = [
    0, 23, 27, 32, 38, 45, 54, 64,
    76, 91, 108, 128, 152, 181, 215, 256,
    304, 362, 431, 512, 609, 724, 861, 1024,
    1218, 1448, 1722, 2048, 2435, 2896, 3443, 4095,
];

/// Yamaha YM2149 / YM2203-compatible 3-channel SSG core (`no_std`).
///
/// One call to [`Self::step_tick`] advances the internal tone and envelope dividers by one
/// SSG tick (`ssg_input_clock / 8`, i.e., `master_clock / 32` on YM2203 with default 1/6
/// prescaler), and advances the noise divider at half that rate (`ssg_input_clock / 16`).
#[derive(Debug, Clone)]
pub struct Ssg {
    regs: [u8; 16],
    port_a_in: u8,
    port_b_in: u8,

    // Tone generators (channels A, B, C)
    tone_counter: [u16; 3],
    tone_out: [bool; 3],

    // Noise generator (17-bit LFSR)
    noise_div: bool,
    noise_counter: u8,
    noise_lfsr: u32,

    // 32-step hardware envelope generator
    env_counter: u32,
    env_step: u8,
    env_attack: bool,
    env_holding: bool,
}

impl Default for Ssg {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssg {
    /// Creates a new SSG instance in its power-on reset state.
    pub const fn new() -> Self {
        Self {
            regs: [0; 16],
            port_a_in: 0xFF,
            port_b_in: 0xFF,
            tone_counter: [0; 3],
            tone_out: [false; 3],
            noise_div: false,
            noise_counter: 0,
            noise_lfsr: 1,
            env_counter: 0,
            env_step: 0,
            env_attack: false,
            env_holding: true,
        }
    }

    /// Resets the SSG to its power-on state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Writes an SSG register (`reg & 0x0F`).
    #[inline]
    pub fn write_reg(&mut self, reg: u8, val: u8) {
        let idx = (reg & 0x0F) as usize;
        let masked = val & REG_MASK[idx];
        self.regs[idx] = masked;
        if idx == 0x0D {
            self.env_counter = 0;
            self.env_step = 0;
            self.env_holding = false;
            self.env_attack = (masked & 0x04) != 0;
        }
    }

    /// Reads an SSG register (`reg & 0x0F`).
    ///
    /// For I/O ports `$0E` (Port A) and `$0F` (Port B), returns the latched output value when
    /// configured as output in `$07` (bit 6 / bit 7 = 1), or the external input pins when
    /// configured as input (`0`).
    #[inline]
    pub const fn read_reg(&self, reg: u8) -> u8 {
        let idx = (reg & 0x0F) as usize;
        match idx {
            0x0E => {
                if (self.regs[0x07] & 0x40) != 0 {
                    self.regs[0x0E]
                } else {
                    self.port_a_in
                }
            }
            0x0F => {
                if (self.regs[0x07] & 0x80) != 0 {
                    self.regs[0x0F]
                } else {
                    self.port_b_in
                }
            }
            _ => self.regs[idx],
        }
    }

    /// Sets the external logic level presented on I/O Port A input pins (`$0E`).
    #[inline]
    pub fn set_port_a_input(&mut self, val: u8) {
        self.port_a_in = val;
    }

    /// Sets the external logic level presented on I/O Port B input pins (`$0F`).
    #[inline]
    pub fn set_port_b_input(&mut self, val: u8) {
        self.port_b_in = val;
    }

    /// Returns the latched output value of I/O Port A (`$0E`).
    #[inline]
    pub const fn port_a_output(&self) -> u8 {
        self.regs[0x0E]
    }

    /// Returns the latched output value of I/O Port B (`$0F`).
    #[inline]
    pub const fn port_b_output(&self) -> u8 {
        self.regs[0x0F]
    }

    /// Returns the raw 16-byte SSG register shadow array.
    #[inline]
    pub const fn regs(&self) -> &[u8; 16] {
        &self.regs
    }

    /// Returns `true` if any of the 3 channels can currently produce non-zero output.
    #[inline]
    pub const fn is_active(&self) -> bool {
        (self.regs[0x08] & 0x1F) != 0
            || (self.regs[0x09] & 0x1F) != 0
            || (self.regs[0x0A] & 0x1F) != 0
    }

    /// Advances tone, noise, and envelope generators by one SSG internal tick (`ssg_clk / 8`).
    #[inline]
    pub fn step_tick(&mut self) {
        // 3 tone channels (12-bit period; 0 behaves as 1)
        for ch in 0..3 {
            let period = (self.regs[ch * 2] as u16) | (((self.regs[ch * 2 + 1] & 0x0F) as u16) << 8);
            let limit = if period == 0 { 1 } else { period };
            self.tone_counter[ch] = self.tone_counter[ch].wrapping_add(1);
            if self.tone_counter[ch] >= limit {
                self.tone_counter[ch] = 0;
                self.tone_out[ch] = !self.tone_out[ch];
            }
        }

        // Noise generator clocks at half tone rate (ssg_clk / 16)
        self.noise_div = !self.noise_div;
        if self.noise_div {
            let period = self.regs[0x06] & 0x1F;
            let limit = if period == 0 { 1 } else { period };
            self.noise_counter = self.noise_counter.wrapping_add(1);
            if self.noise_counter >= limit {
                self.noise_counter = 0;
                let bit = ((self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1) << 16;
                self.noise_lfsr = (self.noise_lfsr >> 1) | bit;
            }
        }

        // 32-step hardware envelope generator (16-bit period; 0 behaves as 1)
        if !self.env_holding {
            let period = (self.regs[0x0B] as u32) | ((self.regs[0x0C] as u32) << 8);
            let limit = if period == 0 { 1 } else { period };
            self.env_counter += 1;
            if self.env_counter >= limit {
                self.env_counter = 0;
                if self.env_step < 31 {
                    self.env_step += 1;
                } else {
                    let shape = self.regs[0x0D] & 0x0F;
                    let cont = (shape & 0x08) != 0;
                    let alt = (shape & 0x02) != 0;
                    let hold = (shape & 0x01) != 0;
                    if !cont {
                        self.env_holding = true;
                        self.env_attack = false;
                        self.env_step = 31;
                    } else if hold {
                        self.env_holding = true;
                        if alt {
                            self.env_attack = !self.env_attack;
                        }
                        self.env_step = 31;
                    } else {
                        if alt {
                            self.env_attack = !self.env_attack;
                        }
                        self.env_step = 0;
                    }
                }
            }
        }
    }

    /// Returns the current 5-bit envelope level (`0..=31`).
    #[inline]
    const fn env_level(&self) -> usize {
        if self.env_attack {
            self.env_step as usize
        } else {
            (31 - self.env_step) as usize
        }
    }

    /// Returns the instantaneous unipolar analog outputs `[A, B, C]` (`0..=4095` each),
    /// corresponding to the chip's physical `ANALOG A`, `ANALOG B`, and `ANALOG C` pins.
    #[inline]
    pub const fn channel_outputs(&self) -> [i16; 3] {
        let mixer = self.regs[0x07];
        let noise_bit = (self.noise_lfsr & 1) != 0;
        let env_lvl = self.env_level();
        let mut out = [0i16; 3];
        let mut ch = 0;
        while ch < 3 {
            let tone_gate = self.tone_out[ch] || ((mixer & (1 << ch)) != 0);
            let noise_gate = noise_bit || ((mixer & (1 << (ch + 3))) != 0);
            if tone_gate && noise_gate {
                let amp = self.regs[0x08 + ch];
                out[ch] = if (amp & 0x10) != 0 {
                    SSG_DAC_TABLE[env_lvl]
                } else {
                    let v = (amp & 0x0F) as usize;
                    if v == 0 {
                        0
                    } else {
                        SSG_DAC_TABLE[(v << 1) | 1]
                    }
                };
            }
            ch += 1;
        }
        out
    }

    /// Advances by one tick and returns the resulting `[A, B, C]` analog pin outputs.
    #[inline]
    pub fn next_tick(&mut self) -> [i16; 3] {
        self.step_tick();
        self.channel_outputs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tone_generator_toggles_at_exact_period() {
        let mut ssg = Ssg::new();
        ssg.write_reg(0x00, 4); // Ch A period = 4 ticks per half-cycle
        ssg.write_reg(0x01, 0);
        ssg.write_reg(0x07, 0x3E); // Enable Tone A only (disable Tone B/C & all noise)
        ssg.write_reg(0x08, 0x0F); // Ch A max fixed volume (4095)

        let mut samples = [0i16; 16];
        for s in &mut samples {
            *s = ssg.next_tick()[0];
        }
        // Ticks 0..2 -> low (0), tick 3 -> toggles high (4095), ticks 4..6 -> high, tick 7 -> low
        assert_eq!(&samples[0..3], &[0, 0, 0]);
        assert_eq!(&samples[3..7], &[4095, 4095, 4095, 4095]);
        assert_eq!(&samples[7..11], &[0, 0, 0, 0]);
    }

    #[test]
    fn noise_lfsr_produces_varying_output() {
        let mut ssg = Ssg::new();
        ssg.write_reg(0x06, 1); // Fastest noise period
        ssg.write_reg(0x07, 0x37); // Enable Noise A only (bit 3 = 0, bit 0 = 1)
        ssg.write_reg(0x08, 0x0F);

        let (mut hi, mut lo) = (0usize, 0usize);
        for _ in 0..128 {
            if ssg.next_tick()[0] > 0 {
                hi += 1;
            } else {
                lo += 1;
            }
        }
        assert!(hi > 0 && lo > 0, "noise must toggle (hi={hi}, lo={lo})");
    }

    #[test]
    fn envelope_uses_32_steps_and_respects_shapes() {
        let mut ssg = Ssg::new();
        ssg.write_reg(0x07, 0x3F); // All tone & noise disabled -> DC gate high
        ssg.write_reg(0x08, 0x10); // Ch A envelope mode
        ssg.write_reg(0x0B, 1); // Period = 1
        ssg.write_reg(0x0C, 0);

        // Shape 0x0E: Continue=1, Attack=1, Alternate=1, Hold=0 (triangle up-down)
        ssg.write_reg(0x0D, 0x0E);
        assert_eq!(ssg.channel_outputs()[0], SSG_DAC_TABLE[0]);
        for &expected in &SSG_DAC_TABLE[1..=31] {
            assert_eq!(ssg.next_tick()[0], expected);
        }
        // Next tick flips to descending starting at 31
        assert_eq!(ssg.next_tick()[0], SSG_DAC_TABLE[31]);
        assert_eq!(ssg.next_tick()[0], SSG_DAC_TABLE[30]);

        // Shape 0x00: Continue=0, Attack=0 -> decays 31..0 then holds at 0
        ssg.write_reg(0x0D, 0x00);
        assert_eq!(ssg.channel_outputs()[0], SSG_DAC_TABLE[31]);
        for _ in 0..40 {
            ssg.step_tick();
        }
        assert_eq!(ssg.channel_outputs()[0], 0);
    }

    #[test]
    fn io_ports_respect_direction_bits() {
        let mut ssg = Ssg::new();
        ssg.set_port_a_input(0x5A);
        ssg.set_port_b_input(0xA5);
        ssg.write_reg(0x0E, 0x12);
        ssg.write_reg(0x0F, 0x34);

        // Default $07 = 0x00 -> both ports input
        assert_eq!(ssg.read_reg(0x0E), 0x5A);
        assert_eq!(ssg.read_reg(0x0F), 0xA5);

        // Set Port A = output (bit 6), Port B = input (bit 7 = 0)
        ssg.write_reg(0x07, 0x40);
        assert_eq!(ssg.read_reg(0x0E), 0x12);
        assert_eq!(ssg.read_reg(0x0F), 0xA5);
        assert_eq!(ssg.port_a_output(), 0x12);
    }
}
