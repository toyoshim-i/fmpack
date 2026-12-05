//! Yamaha YM2151 (OPM) FM Operator Type-M sound generator.
//!
//! Models the chip's internal `clock / 64` sample pipeline (e.g. 62,500 Hz at 4.000 MHz,
//! 55,930 Hz at 3.579545 MHz):
//! - Sample-accurate register latching with Busy flag and Timer A/B + CSM mode
//! - 20-bit phase generator (`KC`, `KF`, `DT1`, `DT2`, `MUL`, LFO PM)
//! - 10-bit envelope generator with 3-sample divider, key scale (`KS`), and exponential attack
//! - 1/4-wave log-sin and `2^-x` exp lookup tables (no linear multiplier)
//! - M1 2-sample self-feedback, 8 algorithms (`CON`), 17-bit LFSR noise (Ch 7 C2), and 4-waveform LFO
//! - Per-channel active tracking so completely silent channels/chips skip FM synthesis

use crate::common::{eval_sine_operator, DT1_TABLE, EG_OFF_LEVEL, EG_SILENT, EG_STEPHI};
use crate::FmChip;

/// Master clock cycles per OPM native stereo sample (`clock_hz / 64`).
pub const OPM_CLOCK_DIVIDER: u32 = 64;

/// OPM native sample rate at a 4.000 MHz master clock (e.g. Sharp X68000: `4_000_000 / 64`).
pub const OPM_SAMPLE_RATE_4MHZ: u32 = 62_500;

/// OPM native sample rate at a 3.579545 MHz NTSC master clock (`3_579_545 / 64`).
pub const OPM_SAMPLE_RATE_NTSC: u32 = 55_930;

/// Busy duration in OPM master clocks after a register data write (32 OPM clocks = 0.5 sample).
pub const OPM_BUSY_CLOCKS: u32 = 32;

/// Envelope phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EgPhase {
    Off,
    Attack,
    Decay,
    Sustain,
    Release,
}

/// YM2151 silicon piecewise-linear F-number ROM (`pg_freqtable[64]`: `(basefreq, approxtype, slope)`).
const PG_FREQ_TABLE: [(i32, u8, i32); 64] = [
    (1299, 1, 19), (1318, 1, 19), (1337, 1, 19), (1356, 1, 20),
    (1376, 1, 20), (1396, 1, 20), (1416, 1, 21), (1437, 1, 20),
    (1458, 1, 21), (1479, 1, 21), (1501, 1, 22), (1523, 1, 22),
    (0,    0, 16), (0,    0, 16), (0,    0, 16), (0,    0, 16),
    (1545, 1, 22), (1567, 1, 22), (1590, 1, 23), (1613, 1, 23),
    (1637, 1, 23), (1660, 1, 24), (1685, 1, 24), (1709, 1, 24),
    (1734, 1, 25), (1759, 1, 25), (1785, 1, 26), (1811, 1, 26),
    (0,    0, 16), (0,    0, 16), (0,    0, 16), (0,    0, 16),
    (1837, 1, 26), (1864, 1, 27), (1891, 1, 27), (1918, 1, 28),
    (1946, 1, 28), (1975, 1, 28), (2003, 1, 29), (2032, 1, 30),
    (2062, 1, 30), (2092, 1, 30), (2122, 1, 31), (2153, 1, 31),
    (0,    0, 16), (0,    0, 16), (0,    0, 16), (0,    0, 16),
    (2185, 1, 31), (2216, 0, 31), (2249, 0, 31), (2281, 0, 31),
    (2315, 0, 31), (2348, 0, 31), (2382, 0, 30), (2417, 0, 30),
    (2452, 0, 30), (2488, 0, 30), (2524, 0, 30), (2561, 0, 30),
    (0,    0, 16), (0,    0, 16), (0,    0, 16), (0,    0, 16),
];

/// Converts YM2151 internal keycode (`OPM_CalcKCode` output) to 12-bit F-number.
#[inline]
fn kc_to_fnum(kcode: i32) -> u32 {
    let kcode_h = ((kcode >> 4) & 63) as usize;
    let kcode_l = kcode & 15;
    let (basefreq, approxtype, raw_slope) = PG_FREQ_TABLE[kcode_h];
    let mut sum = 0i32;
    if approxtype != 0 {
        for i in 0..4 {
            if (kcode_l & (1 << i)) != 0 {
                sum += raw_slope >> (3 - i);
            }
        }
    } else {
        let slope = raw_slope | 1;
        if (kcode_l & 1) != 0 {
            sum += (slope >> 3) + 2;
        }
        if (kcode_l & 2) != 0 {
            sum += 8;
        }
        if (kcode_l & 4) != 0 {
            sum += slope >> 1;
        }
        if (kcode_l & 8) != 0 {
            sum += slope + 1;
        }
        if (kcode_l & 12) == 12 && (raw_slope & 1) == 0 {
            sum += 4;
        }
    }
    (basefreq + (sum >> 1)) as u32
}

/// Combines channel `KC`/`KF`, LFO PM offset (`lfo_mag`, `lfo_neg`), and `DT2` using YM2151's
/// hardware carry-skipping keycode arithmetic (`OPM_CalcKCode`).
#[inline]
fn calc_kcode(kcf: i32, lfo_mag: i32, lfo_neg: bool, dt: u8) -> i32 {
    let lfo_sign = !lfo_neg;
    let lfo = if !lfo_sign { !lfo_mag } else { lfo_mag };
    let mut sum = (kcf & 8191) + (lfo & 8191) + (!lfo_sign as i32);
    let cr = ((kcf & 255) + (lfo & 255) + (!lfo_sign as i32)) >> 8;
    let overflow1 = (sum & (1 << 13)) != 0;
    sum &= 8191;
    if lfo_sign && ((((sum >> 6) & 3) == 3) || cr != 0) {
        sum += 64;
    }
    let mut negoverflow = false;
    if !lfo_sign && cr == 0 && (lfo & 192) != 0 {
        sum += (-64i32) & 8191;
        negoverflow = true;
    }
    let overflow2 = (sum & (1 << 13)) != 0;
    sum &= 8191;
    if (!lfo_sign && !overflow1) || (negoverflow && !overflow2) {
        sum = 0;
    }
    if lfo_sign && (overflow1 || overflow2) {
        sum = 8127;
    }

    let mut t2 = sum & 63;
    if dt == 2 {
        t2 += 20;
    }
    if dt == 2 || dt == 3 {
        t2 += 32;
    }

    let b0 = ((t2 >> 6) & 1) != 0;
    let b1 = dt == 2;
    let b2 = ((sum >> 6) & 1) != 0;
    let b3 = ((sum >> 7) & 1) != 0;

    let w2 = b0 && b1 && b2;
    let w3 = b0 && b3;
    let w6 = (b0 && !w2 && !w3) || (b3 && !b0 && b1);

    t2 &= 63;
    let mut t3 = (sum >> 6)
        + (w6 as i32)
        + (b1 as i32)
        + ((w2 || w3) as i32) * 2
        + ((dt == 3) as i32) * 4
        + ((dt != 0) as i32) * 8;
    if (t3 & 128) != 0 {
        t2 = 63;
        t3 = 126;
    }
    t3 * 64 + t2
}

/// LFO AM sensitivity shift (`AMS` 0..3).
const AMS_SHIFT: [u8; 4] = [8, 2, 1, 0];

#[derive(Debug, Clone)]
struct Operator {
    // Registers
    dt1: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    ams_en: bool,
    d1r: u8,
    dt2: u8,
    d2r: u8,
    d1l: u16, // pre-shifted sustain threshold (0..=992)
    rr: u8,

    // Phase & Envelope state
    phase: u32,
    phase_inc: u32,
    pg_kcode: u8,
    eg_phase: EgPhase,
    eg_level: u16,
    key_on: bool,
    out: i32,
}

impl Operator {
    const fn new() -> Self {
        Self {
            dt1: 0,
            mul: 0,
            tl: 0,
            ks: 0,
            ar: 0,
            ams_en: false,
            d1r: 0,
            dt2: 0,
            d2r: 0,
            d1l: 0,
            rr: 0,
            phase: 0,
            phase_inc: 0,
            pg_kcode: 0,
            eg_phase: EgPhase::Off,
            eg_level: EG_SILENT,
            key_on: false,
            out: 0,
        }
    }

    fn key_on(&mut self, kc: u8, kf: u8, pm_offset: i32) {
        if self.key_on {
            return;
        }
        self.key_on = true;
        self.phase = 0;
        self.update_phase_inc(kc, kf, pm_offset);
        let rate = self.effective_rate(self.ar);
        if rate >= 62 {
            self.eg_level = 0;
            self.eg_phase = if self.d1l == 0 {
                EgPhase::Sustain
            } else {
                EgPhase::Decay
            };
        } else {
            self.eg_phase = EgPhase::Attack;
        }
    }

    fn key_off(&mut self) {
        if !self.key_on {
            return;
        }
        self.key_on = false;
        if self.eg_phase != EgPhase::Off {
            self.eg_phase = EgPhase::Release;
        }
    }

    fn csm_key_on(&mut self, kc: u8, kf: u8, pm_offset: i32) {
        if self.key_on {
            return;
        }
        self.phase = 0;
        self.update_phase_inc(kc, kf, pm_offset);
        let rate = self.effective_rate(self.ar);
        if rate >= 62 {
            self.eg_level = 0;
        }
        self.eg_phase = EgPhase::Release;
    }

    #[inline]
    fn effective_rate(&self, base_5bit: u8) -> u8 {
        if base_5bit == 0 {
            return 0;
        }
        let ksv = self.pg_kcode >> (3 - self.ks);
        ((base_5bit << 1) + ksv).min(63)
    }

    fn update_phase_inc(&mut self, kc: u8, kf: u8, pm_offset: i32) {
        let kcf = ((kc as i32) << 6) + ((kf >> 2) as i32);
        let lfo_neg = pm_offset < 0;
        let lfo_mag = pm_offset.abs();
        let kcode = calc_kcode(kcf, lfo_mag, lfo_neg, self.dt2);
        let fnum = kc_to_fnum(kcode);
        let kcode_h = ((kcode >> 8) & 0x1F) as u32;
        self.pg_kcode = kcode_h as u8;

        let block = kcode_h >> 2;
        let mut basefreq = (fnum << block) >> 2;
        let dt1_kcode = kcode_h.min(0x1C) as usize;
        let dt1_mag = DT1_TABLE[(self.dt1 & 3) as usize][dt1_kcode] as u32;
        if (self.dt1 & 4) != 0 {
            basefreq = basefreq.wrapping_sub(dt1_mag);
        } else {
            basefreq = basefreq.wrapping_add(dt1_mag);
        }
        basefreq &= 0x1FFFF;
        let inc = if self.mul == 0 {
            basefreq >> 1
        } else {
            basefreq.wrapping_mul(self.mul as u32)
        };
        self.phase_inc = inc & 0xFFFFF;
    }

    fn step_eg(&mut self, eg_counter: u32) {
        let rate = match self.eg_phase {
            EgPhase::Off => return,
            EgPhase::Attack => self.effective_rate(self.ar),
            EgPhase::Decay => self.effective_rate(self.d1r),
            EgPhase::Sustain => self.effective_rate(self.d2r),
            EgPhase::Release => self.effective_rate((self.rr << 1) | 1),
        };
        if rate == 0 {
            return;
        }
        let step: u16 = if rate >= 48 {
            let inchi = EG_STEPHI[(rate & 3) as usize][(eg_counter & 3) as usize];
            let inc = (inchi + (rate >> 2) - 11).min(4);
            1u16 << (inc - 1)
        } else {
            let timer16 = (eg_counter & 0xFFFF) as u16;
            if timer16 == 0 {
                return;
            }
            let shift = ((timer16.trailing_zeros() + 1) + (rate >> 2) as u32) & 15;
            let hit = match shift {
                12 => true,
                13 => ((rate >> 1) & 1) != 0,
                14 => (rate & 1) != 0,
                _ => false,
            };
            if hit { 1 } else { return }
        };
        match self.eg_phase {
            EgPhase::Attack => {
                if self.eg_level > 0 {
                    // 10-bit exponential attack: eg_level += (~eg_level * step) >> 4
                    let delta = ((!(self.eg_level as i32)) * (step as i32)) >> 4;
                    self.eg_level = (self.eg_level as i32 + delta).clamp(0, EG_SILENT as i32) as u16;
                }
                if self.eg_level == 0 {
                    self.eg_phase = if self.d1l == 0 {
                        EgPhase::Sustain
                    } else {
                        EgPhase::Decay
                    };
                }
            }
            EgPhase::Decay => {
                self.eg_level = (self.eg_level + step).min(EG_SILENT);
                if self.eg_level >= EG_OFF_LEVEL {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                } else if self.eg_level >= self.d1l {
                    self.eg_phase = EgPhase::Sustain;
                }
            }
            EgPhase::Sustain => {
                self.eg_level = (self.eg_level + step).min(EG_SILENT);
                if self.eg_level >= EG_OFF_LEVEL {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                }
            }
            EgPhase::Release => {
                self.eg_level = (self.eg_level + step).min(EG_SILENT);
                if self.eg_level >= EG_OFF_LEVEL {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                }
            }
            EgPhase::Off => {}
        }
    }

    #[inline]
    fn compute_sample(&mut self, modulation: i32, am_atten: u16) -> i32 {
        let phase_10 = (((self.phase >> 10) as i32 + modulation) & 0x3FF) as u32;
        self.phase = (self.phase + self.phase_inc) & 0xFFFFF;

        let total_eg = (self.eg_level + ((self.tl as u16) << 3) + if self.ams_en { am_atten } else { 0 })
            .min(EG_SILENT);
        self.out = eval_sine_operator(phase_10, total_eg);
        self.out
    }

    #[inline]
    fn compute_noise_sample(&mut self, noise_bit: bool, am_atten: u16) -> i32 {
        self.phase = (self.phase + self.phase_inc) & 0xFFFFF;
        let total_eg = (self.eg_level + ((self.tl as u16) << 3) + if self.ams_en { am_atten } else { 0 })
            .min(EG_SILENT);
        if total_eg >= EG_OFF_LEVEL {
            self.out = 0;
            return 0;
        }
        // Hardware YM2151 noise channel uses linear EG attenuation (±2044 max), not EXP_TABLE.
        let val = ((EG_SILENT - total_eg) as i32) << 1;
        self.out = if noise_bit { val } else { -val };
        self.out
    }

    #[inline]
    fn is_active(&self) -> bool {
        self.eg_phase != EgPhase::Off
    }
}

#[derive(Debug, Clone)]
struct Channel {
    rl: u8,  // bits 1..0 = R/L enable (from reg bits 7..6)
    fl: u8,  // feedback 0..7
    con: u8, // algorithm 0..7
    kc: u8,
    kf: u8,
    pms: u8,
    ams: u8,
    op1_hist: [i32; 2],
    op_c1_prev: i32,
    ops: [Operator; 4], // 0: M1, 1: M2, 2: C1, 3: C2
}

impl Channel {
    const fn new() -> Self {
        Self {
            rl: 0,
            fl: 0,
            con: 0,
            kc: 0,
            kf: 0,
            pms: 0,
            ams: 0,
            op1_hist: [0; 2],
            op_c1_prev: 0,
            ops: [
                Operator::new(),
                Operator::new(),
                Operator::new(),
                Operator::new(),
            ],
        }
    }

    #[inline]
    fn is_active(&self) -> bool {
        self.ops[0].is_active()
            || self.ops[1].is_active()
            || self.ops[2].is_active()
            || self.ops[3].is_active()
    }

    fn update_pitch(&mut self, pm_lfo: i32) {
        let pm = Opm::channel_pm_offset(self.pms, pm_lfo);
        for op in &mut self.ops {
            op.update_phase_inc(self.kc, self.kf, pm);
        }
    }

    fn step_eg(&mut self, eg_counter: u32) {
        for op in &mut self.ops {
            op.step_eg(eg_counter);
        }
    }

    #[inline]
    fn eval(&mut self, am_lfo: u16, use_noise: bool, noise_bit: bool) -> (i32, i32) {
        let am_atten = if self.ams == 0 {
            0
        } else {
            am_lfo >> AMS_SHIFT[self.ams as usize]
        };

        // Hardware TDM slot order: M1(0) -> M2(1) -> C1(2) -> C2(3) with 16-cycle pipeline.
        // M1 uses op1_hist[0..2]; M2 uses previous M1/C1; C1 uses current M1;
        // C2 uses current M1/M2 and previous C1.
        let m1_prev = self.op1_hist[0];
        let c1_prev = self.op_c1_prev;

        let fb = if self.fl == 0 {
            0
        } else {
            ((self.op1_hist[0] + self.op1_hist[1]) >> 1) >> (9 - self.fl)
        };
        let m1 = self.ops[0].compute_sample(fb, am_atten);

        let m2_mod = match self.con {
            0 | 2 => c1_prev >> 1,
            1 => (m1_prev + c1_prev) >> 1,
            5 => m1_prev >> 1,
            _ => 0,
        };
        let m2 = self.ops[1].compute_sample(m2_mod, am_atten);

        let c1_mod = match self.con {
            0 | 3 | 4 | 5 | 6 => m1 >> 1,
            _ => 0,
        };
        let c1 = self.ops[2].compute_sample(c1_mod, am_atten);

        let c2_mod = match self.con {
            0 | 1 | 4 => m2 >> 1,
            2 => (m1 + m2) >> 1,
            3 => (c1_prev + m2) >> 1,
            5 => m1 >> 1,
            _ => 0,
        };
        let c2 = self.eval_c2(c2_mod, am_atten, use_noise, noise_bit);

        self.op1_hist[1] = self.op1_hist[0];
        self.op1_hist[0] = m1;
        self.op_c1_prev = c1;

        let out = match self.con {
            0..=3 => c2,
            4 => c1 + c2,
            5 | 6 => m2 + c1 + c2,
            _ => m1 + m2 + c1 + c2,
        };

        let left = if (self.rl & 0x01) != 0 { out } else { 0 };
        let right = if (self.rl & 0x02) != 0 { out } else { 0 };
        (left, right)
    }

    #[inline]
    fn eval_c2(&mut self, modulation: i32, am_atten: u16, use_noise: bool, noise_bit: bool) -> i32 {
        if use_noise {
            self.ops[3].compute_noise_sample(noise_bit, am_atten)
        } else {
            self.ops[3].compute_sample(modulation, am_atten)
        }
    }
}

/// Yamaha YM2151 FM Operator Type-M (OPM).
#[derive(Debug, Clone)]
pub struct Opm {
    addr_latch: u8,
    regs: [u8; 256],
    status: u8,
    busy_clocks: u32,
    timer_a_sub: u32,
    timer_b_sub: u32,
    eg_div: u8,
    eg_counter: u32,
    lfo_counter: u32,
    lfo_phase: u8,
    lfo_noise_val: u8,
    lfo_pm: i32,
    prev_lfo_pm: i32,
    lfo_am: u16,
    pmd: i32,
    amd: u16,
    noise_lfsr: u32,
    noise_counter: u32,
    channels: [Channel; 8],
    active_mask: u8,
}

impl Default for Opm {
    fn default() -> Self {
        Self::new()
    }
}

impl FmChip for Opm {
    fn reset(&mut self) {
        Opm::reset(self);
    }

    #[inline]
    fn write_reg(&mut self, port: u8, reg: u8, val: u8) {
        if port == 0 {
            Opm::write_reg(self, reg, val);
        }
    }

    #[inline]
    fn next_sample(&mut self) -> (i16, i16) {
        Opm::next_sample(self)
    }
}

impl Opm {
    /// Creates a new YM2151 instance in its power-on reset state.
    pub const fn new() -> Self {
        Self {
            addr_latch: 0,
            regs: [0; 256],
            status: 0,
            busy_clocks: 0,
            timer_a_sub: 0,
            timer_b_sub: 0,
            eg_div: 0,
            eg_counter: 0,
            lfo_counter: 0,
            lfo_phase: 0,
            lfo_noise_val: 0,
            lfo_pm: 0,
            prev_lfo_pm: 0,
            lfo_am: 0,
            pmd: 0,
            amd: 0,
            noise_lfsr: 0x1_54A3,
            noise_counter: 0,
            channels: [
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
            ],
            active_mask: 0,
        }
    }

    /// Resets the chip to its power-on state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Latches the target register address (YM2151 `A0 = 0` write).
    #[inline]
    pub fn write_addr(&mut self, addr: u8) {
        self.addr_latch = addr;
    }

    /// Returns the currently latched register address.
    #[inline]
    pub const fn addr_latch(&self) -> u8 {
        self.addr_latch
    }

    /// Writes `val` to the latched register, sets the 32-clock Busy flag, and updates synthesis state
    /// (YM2151 `A0 = 1` write).
    #[inline]
    pub fn write_data(&mut self, val: u8) {
        let r = self.addr_latch;
        self.busy_clocks = OPM_BUSY_CLOCKS;
        self.write_reg(r, val);
    }

    /// Writes `val` to the latched register for timer/control/status/CT tracking only (skipping FM
    /// synthesis state updates), and sets the 32-clock Busy flag.
    ///
    /// Useful on the emulation thread when FM synthesis is offloaded to another thread via
    /// [`crate::util::RegEvent`].
    #[inline]
    pub fn write_data_timers_only(&mut self, val: u8) {
        let r = self.addr_latch;
        self.regs[r as usize] = val;
        self.busy_clocks = OPM_BUSY_CLOCKS;
        if r == 0x14 {
            if (val & 0x10) != 0 {
                self.status &= !0x01;
            }
            if (val & 0x20) != 0 {
                self.status &= !0x02;
            }
        }
    }

    /// Writes an OPM register directly without modifying the Busy counter.
    #[inline]
    pub fn write_reg(&mut self, reg: u8, val: u8) {
        self.regs[reg as usize] = val;
        self.apply_register(reg, val);
    }

    /// Reads the YM2151 status register (`A0 = 1` read):
    /// - bit 7: Busy
    /// - bit 1: Timer B overflow flag
    /// - bit 0: Timer A overflow flag
    #[inline]
    pub const fn read_status(&self) -> u8 {
        let busy = if self.busy_clocks != 0 { 0x80 } else { 0 };
        (self.status & 0x03) | busy
    }

    /// Returns `true` if either Timer A or Timer B IRQ flag is set.
    #[inline]
    pub const fn irq_active(&self) -> bool {
        (self.status & 0x03) != 0
    }

    /// Returns `true` if general-purpose output pin `CT1` (register `$1B` bit 7) is high.
    #[inline]
    pub const fn ct1(&self) -> bool {
        (self.regs[0x1B] & 0x80) != 0
    }

    /// Returns `true` if general-purpose output pin `CT2` (register `$1B` bit 6) is high.
    #[inline]
    pub const fn ct2(&self) -> bool {
        (self.regs[0x1B] & 0x40) != 0
    }

    /// Returns a bitmask of currently active (non-silent) channels (`bits 0..7`).
    #[inline]
    pub const fn active_mask(&self) -> u8 {
        self.active_mask
    }

    /// Returns `true` if any channel is currently producing audio.
    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active_mask != 0
    }

    /// Returns the raw 256-byte register shadow array.
    #[inline]
    pub const fn regs(&self) -> &[u8; 256] {
        &self.regs
    }

    /// Advances Busy counter and Timer A/B by `opm_clocks` master clock cycles (where 1 native
    /// sample equals [`OPM_CLOCK_DIVIDER`] = 64 master clocks).
    ///
    /// Returns `true` if Timer A overflowed with CSM mode enabled (`reg $14` bit 7).
    /// Call [`Self::trigger_csm`] if you are also running synthesis on this instance.
    #[inline]
    pub fn advance_timers(&mut self, opm_clocks: u32) -> bool {
        if self.busy_clocks != 0 {
            self.busy_clocks = self.busy_clocks.saturating_sub(opm_clocks);
        }

        let ctrl = self.regs[0x14];
        if (ctrl & 0x03) == 0 {
            return false;
        }

        let mut csm_trigger = false;
        // Timer A: 10-bit value from regs[0x10] (hi 8) and regs[0x11] (lo 2)
        // Period = (1024 - TA) * 64 OPM clocks (1 native sample per tick)
        if (ctrl & 0x01) != 0 {
            let ta = ((self.regs[0x10] as u32) << 2) | ((self.regs[0x11] & 0x03) as u32);
            let period_clocks = (1024 - ta).max(1) * OPM_CLOCK_DIVIDER;
            self.timer_a_sub = self.timer_a_sub.saturating_add(opm_clocks);
            if self.timer_a_sub >= period_clocks {
                self.timer_a_sub -= period_clocks;
                if self.timer_a_sub >= period_clocks {
                    self.timer_a_sub %= period_clocks;
                }
                if (ctrl & 0x04) != 0 {
                    self.status |= 0x01;
                }
                if (ctrl & 0x80) != 0 {
                    csm_trigger = true;
                }
            }
        }

        // Timer B: 8-bit value from regs[0x12]
        // Period = (256 - TB) * 1024 OPM clocks (16 native samples per tick)
        if (ctrl & 0x02) != 0 {
            let tb = self.regs[0x12] as u32;
            let period_clocks = (256 - tb).max(1) * (OPM_CLOCK_DIVIDER * 16);
            self.timer_b_sub = self.timer_b_sub.saturating_add(opm_clocks);
            if self.timer_b_sub >= period_clocks {
                self.timer_b_sub -= period_clocks;
                if self.timer_b_sub >= period_clocks {
                    self.timer_b_sub %= period_clocks;
                }
                if (ctrl & 0x08) != 0 {
                    self.status |= 0x02;
                }
            }
        }

        csm_trigger
    }

    /// Triggers CSM key-on across all 8 channels (called when Timer A overflows in CSM mode).
    pub fn trigger_csm(&mut self) {
        for (ch_idx, ch) in self.channels.iter_mut().enumerate() {
            let pm = Self::channel_pm_offset(ch.pms, self.lfo_pm);
            for op in &mut ch.ops {
                op.csm_key_on(ch.kc, ch.kf, pm);
            }
            if ch.is_active() {
                self.active_mask |= 1 << ch_idx;
            }
        }
    }

    /// Renders one native stereo sample without advancing timers/Busy.
    ///
    /// Skips FM arithmetic when `active_mask == 0` while still keeping EG/LFO/noise counters in sync.
    #[inline]
    pub fn render_sample(&mut self) -> (i16, i16) {
        if self.active_mask == 0 {
            self.advance_idle_counters(1);
            return (0, 0);
        }
        self.step_sample()
    }

    /// Fast-forwards EG/LFO/noise counters by `samples` silent native samples.
    ///
    /// Only valid when `!self.is_active()`.
    #[inline]
    pub fn advance_idle_samples(&mut self, samples: u64) {
        self.advance_idle_counters(samples);
    }

    /// Advances the chip by exactly one native sample (64 OPM master clocks, including Busy,
    /// Timer A/B, and CSM) and returns the stereo PCM sample.
    #[inline]
    pub fn next_sample(&mut self) -> (i16, i16) {
        if self.advance_timers(OPM_CLOCK_DIVIDER) {
            self.trigger_csm();
        }
        self.render_sample()
    }

    #[inline]
    fn channel_pm_offset(pms: u8, lfo_pm: i32) -> i32 {
        if pms == 0 || lfo_pm == 0 {
            return 0;
        }
        let lfo = lfo_pm.unsigned_abs().min(127) as i32;
        let mut top = (lfo >> 4) & 7;
        if pms != 7 {
            top >>= 1;
        }
        let t = (((top & 6) == 6 && pms == 7) || ((top & 3) == 3 && pms >= 6)) as i32;
        let mut out = top + ((top >> 2) & 1) + t;
        out = out * 2 + ((lfo >> 4) & 1);
        if pms == 7 {
            out >>= 1;
        }
        out &= 15;
        out = (lfo & 15) + out * 16;
        let mag = match pms {
            1 => (out >> 5) & 3,
            2 => (out >> 4) & 7,
            3 => (out >> 3) & 15,
            4 => (out >> 2) & 31,
            5 => (out >> 1) & 63,
            6 => (out & 255) << 1,
            _ => (out & 255) << 2,
        };
        if lfo_pm < 0 { -mag } else { mag }
    }

    #[inline]
    fn advance_idle_counters(&mut self, samples: u64) {
        let total_eg = (self.eg_div as u64) + samples;
        self.eg_counter = self.eg_counter.wrapping_add((total_eg / 3) as u32);
        self.eg_div = (total_eg % 3) as u8;

        if (self.regs[0x01] & 0x02) != 0 {
            self.lfo_phase = 0;
            self.lfo_counter = 0;
            self.lfo_noise_val = 0;
            self.lfo_pm = 0;
            self.lfo_am = 0;
            self.prev_lfo_pm = 0;
            return;
        }

        let lfrq = self.regs[0x18];
        let shift = (lfrq >> 4) as u32;
        let delta = (16 | (lfrq & 0x0F)) as u64;
        let total_lfo = (self.lfo_counter as u64) + (delta << shift) * samples;
        let steps = total_lfo >> 22;
        self.lfo_counter = (total_lfo & 0x3F_FFFF) as u32;
        if steps > 0 {
            self.lfo_phase = self.lfo_phase.wrapping_add(steps as u8);
            for _ in 0..steps.min(64) {
                let bit = ((self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1) << 16;
                self.noise_lfsr = (self.noise_lfsr >> 1) | bit;
            }
            self.lfo_noise_val = (self.noise_lfsr & 0xFF) as u8;
            self.update_lfo_outputs();
            self.prev_lfo_pm = self.lfo_pm;
        }
    }

    #[inline]
    fn update_lfo_outputs(&mut self) {
        let wave = self.regs[0x1B] & 0x03;
        let (pm_wave, am_wave): (i32, u32) = match wave {
            0 => {
                // Sawtooth: PM 0..+127 then -128..-1; AM 255..0
                let pm = (self.lfo_phase as i8) as i32;
                let am = (self.lfo_phase ^ 0xFF) as u32;
                (pm, am)
            }
            1 => {
                // Square
                let hi = (self.lfo_phase & 0x80) != 0;
                (if hi { -128 } else { 127 }, if hi { 0 } else { 255 })
            }
            2 => {
                // Triangle: PM 0..+127..0..-127..0; AM 255..0..255
                let p = self.lfo_phase;
                let pm = match p >> 6 {
                    0 => ((p & 0x3F) as i32) * 2,
                    1 => 127 - ((p & 0x3F) as i32) * 2,
                    2 => -(((p & 0x3F) as i32) * 2),
                    _ => -127 + ((p & 0x3F) as i32) * 2,
                };
                let am = if (p & 0x80) == 0 {
                    255 - (p as u32) * 2
                } else {
                    ((p & 0x7F) as u32) * 2
                };
                (pm, am)
            }
            _ => {
                // Noise (Sample & Hold): updated on LFO clock ticks, held between ticks.
                let n = self.lfo_noise_val;
                let pm = if (n & 0x80) == 0 {
                    (n & 0x7F) as i32
                } else {
                    -((n & 0x7F) as i32)
                };
                let am = (n ^ 0xFF) as u32;
                (pm, am)
            }
        };

        self.lfo_pm = (pm_wave * self.pmd) >> 7;
        self.lfo_am = ((am_wave * (self.amd as u32)) >> 5) as u16;
    }

    fn step_lfo_and_noise(&mut self) {
        // 17-bit LFSR noise (taps bit 0 ^ bit 3), clocked at 2x native sample rate (e.g. 125 kHz @ 4 MHz)
        let nfrq = (self.regs[0x0F] & 0x1F) as u32;
        let noise_period = (32 - nfrq).max(1);
        for _ in 0..2 {
            self.noise_counter += 1;
            if self.noise_counter >= noise_period {
                self.noise_counter = 0;
                let bit = ((self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1) << 16;
                self.noise_lfsr = (self.noise_lfsr >> 1) | bit;
            }
        }

        // LFO
        if (self.regs[0x01] & 0x02) != 0 {
            self.lfo_phase = 0;
            self.lfo_counter = 0;
            self.lfo_noise_val = 0;
            self.lfo_pm = 0;
            self.lfo_am = 0;
            return;
        } else {
            let lfrq = self.regs[0x18];
            let shift = (lfrq >> 4) as u32;
            let delta = (16 | (lfrq & 0x0F)) as u32;
            self.lfo_counter += delta << shift;
            if self.lfo_counter >= 0x40_0000 {
                let steps = self.lfo_counter >> 22;
                self.lfo_counter &= 0x3F_FFFF;
                self.lfo_phase = self.lfo_phase.wrapping_add(steps as u8);
                // Sample & hold noise LFSR only on LFO clock ticks (matches YM2151 wave 3).
                self.lfo_noise_val = (self.noise_lfsr & 0xFF) as u8;
            }
        }

        self.update_lfo_outputs();
    }

    fn step_sample(&mut self) -> (i16, i16) {
        self.step_lfo_and_noise();
        let pm_changed = self.lfo_pm != self.prev_lfo_pm;
        self.prev_lfo_pm = self.lfo_pm;

        self.eg_div += 1;
        let run_eg = if self.eg_div >= 3 {
            self.eg_div = 0;
            self.eg_counter = self.eg_counter.wrapping_add(1);
            true
        } else {
            false
        };

        let noise_en = (self.regs[0x0F] & 0x80) != 0;
        let noise_bit = (self.noise_lfsr & 1) != 0;

        let mut left_acc: i32 = 0;
        let mut right_acc: i32 = 0;
        let mut new_active: u8 = 0;

        for ch_idx in 0..8 {
            if (self.active_mask & (1 << ch_idx)) == 0 {
                continue;
            }
            let ch = &mut self.channels[ch_idx];
            if pm_changed {
                ch.update_pitch(self.lfo_pm);
            }
            if run_eg {
                ch.step_eg(self.eg_counter);
            }
            let (l, r) = ch.eval(self.lfo_am, noise_en && ch_idx == 7, noise_bit);
            left_acc += l;
            right_acc += r;
            if ch.is_active() {
                new_active |= 1 << ch_idx;
            }
        }
        self.active_mask = new_active;

        // Clamp 8-channel sum into i16 (matches YM2151 / YM3012 1x DAC range).
        let left = left_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        let right = right_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        (left, right)
    }

    fn apply_register(&mut self, reg: u8, val: u8) {
        match reg {
            0x01 => {
                if (val & 0x02) != 0 {
                    self.lfo_phase = 0;
                    self.lfo_counter = 0;
                    self.lfo_noise_val = 0;
                    self.lfo_pm = 0;
                    self.lfo_am = 0;
                }
            }
            0x08 => {
                let ch_idx = (val & 0x07) as usize;
                let ch = &mut self.channels[ch_idx];
                let pm = Self::channel_pm_offset(ch.pms, self.lfo_pm);
                // Bits 3..6 = M1(0), C1(2), M2(1), C2(3)
                const KON_SLOT: [usize; 4] = [0, 2, 1, 3];
                for (bit, &slot) in KON_SLOT.iter().enumerate() {
                    if (val & (1 << (3 + bit))) != 0 {
                        ch.ops[slot].key_on(ch.kc, ch.kf, pm);
                    } else {
                        ch.ops[slot].key_off();
                    }
                }
                if ch.is_active() {
                    self.active_mask |= 1 << ch_idx;
                }
            }
            0x14 => {
                if (val & 0x10) != 0 {
                    self.status &= !0x01;
                }
                if (val & 0x20) != 0 {
                    self.status &= !0x02;
                }
            }
            0x19 => {
                if (val & 0x80) != 0 {
                    self.pmd = (val & 0x7F) as i32;
                } else {
                    self.amd = (val & 0x7F) as u16;
                }
            }
            0x20..=0x27 => {
                let ch = &mut self.channels[(reg & 0x07) as usize];
                ch.rl = (val >> 6) & 0x03;
                ch.fl = (val >> 3) & 0x07;
                ch.con = val & 0x07;
            }
            0x28..=0x2F => {
                let ch = &mut self.channels[(reg & 0x07) as usize];
                ch.kc = val & 0x7F;
                ch.update_pitch(self.lfo_pm);
            }
            0x30..=0x37 => {
                let ch = &mut self.channels[(reg & 0x07) as usize];
                ch.kf = val & 0xFC;
                ch.update_pitch(self.lfo_pm);
            }
            0x38..=0x3F => {
                let ch = &mut self.channels[(reg & 0x07) as usize];
                ch.pms = (val >> 4) & 0x07;
                ch.ams = val & 0x03;
                ch.update_pitch(self.lfo_pm);
            }
            0x40..=0x5F => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                let ch = &mut self.channels[ch_idx];
                let op = &mut ch.ops[slot];
                op.dt1 = (val >> 4) & 0x07;
                op.mul = val & 0x0F;
                let pm = Self::channel_pm_offset(ch.pms, self.lfo_pm);
                op.update_phase_inc(ch.kc, ch.kf, pm);
            }
            0x60..=0x7F => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                self.channels[ch_idx].ops[slot].tl = val & 0x7F;
            }
            0x80..=0x9F => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                op.ks = (val >> 6) & 0x03;
                op.ar = val & 0x1F;
            }
            0xA0..=0xBF => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                op.ams_en = (val & 0x80) != 0;
                op.d1r = val & 0x1F;
            }
            0xC0..=0xDF => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                let ch = &mut self.channels[ch_idx];
                let op = &mut ch.ops[slot];
                op.dt2 = (val >> 6) & 0x03;
                op.d2r = val & 0x1F;
                let pm = Self::channel_pm_offset(ch.pms, self.lfo_pm);
                op.update_phase_inc(ch.kc, ch.kf, pm);
            }
            0xE0..=0xFF => {
                let ch_idx = (reg & 0x07) as usize;
                let slot = ((reg >> 3) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                let d1l = (val >> 4) & 0x0F;
                op.d1l = if d1l == 15 { 0x3E0 } else { (d1l as u16) << 5 };
                op.rr = val & 0x0F;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_latched(opm: &mut Opm, reg: u8, val: u8) {
        opm.write_addr(reg);
        opm.write_data(val);
    }

    #[test]
    fn timer_a_and_b_irq_and_busy_behave_as_hardware() {
        let mut opm = Opm::new();
        write_latched(&mut opm, 0x10, 0xFF);
        write_latched(&mut opm, 0x11, 0x03); // TA = 1023 -> 1 sample = 64 OPM clocks
        assert_ne!(opm.read_status() & 0x80, 0, "busy after write");
        opm.advance_timers(OPM_BUSY_CLOCKS);
        assert_eq!(opm.read_status() & 0x80, 0, "busy clears after 32 clocks");

        write_latched(&mut opm, 0x14, 0x05); // Run TA + IRQ enable
        opm.advance_timers(OPM_CLOCK_DIVIDER);
        assert!(opm.irq_active());
        assert_eq!(opm.read_status() & 0x03, 0x01);

        write_latched(&mut opm, 0x14, 0x10); // Reset TA flag
        assert!(!opm.irq_active());
    }

    #[test]
    fn key_on_generates_stereo_waveform_and_skips_when_silent() {
        let mut opm = Opm::new();

        // Silent before key-on
        for _ in 0..16 {
            assert_eq!(opm.next_sample(), (0, 0));
        }
        assert_eq!(opm.active_mask(), 0);

        // Program ch 0 algorithm 7 (all carriers), pan both L+R, A440-ish KC, fast AR, sustain
        opm.write_reg(0x20, 0xC7); // RL=both, FL=0, CON=7
        opm.write_reg(0x28, 0x4A); // Oct 4, A
        opm.write_reg(0x40, 0x01); // M1 MUL=1
        opm.write_reg(0x60, 0x00); // M1 TL=0
        opm.write_reg(0x80, 0x1F); // M1 AR=31 (instant attack)
        opm.write_reg(0xE0, 0x0F); // M1 D1L=0, RR=15
        opm.write_reg(0x08, 0x08); // Key-on M1 on ch 0
        assert_ne!(opm.active_mask(), 0);

        let mut sounded = false;
        for _ in 0..128 {
            let (l, r) = opm.next_sample();
            if l != 0 && l == r {
                sounded = true;
            }
        }
        assert!(sounded, "both L and R must sound");

        // Key-off and let fast RR=15 decay to silence -> active_mask returns to 0
        opm.write_reg(0x08, 0x00);
        let mut last = (1, 1);
        for _ in 0..2000 {
            last = opm.next_sample();
        }
        assert_eq!(opm.active_mask(), 0, "channel deactivates after release");
        assert_eq!(last, (0, 0));
    }

    #[test]
    fn panning_routes_left_and_right_independently() {
        let mut opm = Opm::new();
        opm.write_reg(0x20, 0x47); // Left only
        opm.write_reg(0x28, 0x4A);
        opm.write_reg(0x40, 0x01);
        opm.write_reg(0x80, 0x1F);
        opm.write_reg(0x08, 0x08);

        let mut any_left = false;
        for _ in 0..64 {
            let (l, r) = opm.next_sample();
            if l != 0 {
                any_left = true;
            }
            assert_eq!(r, 0);
        }
        assert!(any_left);

        opm.write_reg(0x20, 0x87); // Right only
        let mut any_right = false;
        for _ in 0..64 {
            let (l, r) = opm.next_sample();
            assert_eq!(l, 0);
            if r != 0 {
                any_right = true;
            }
        }
        assert!(any_right);
    }

    #[test]
    fn noise_lfsr_drives_ch7_c2_when_enabled() {
        let mut opm = Opm::new();
        opm.write_reg(0x0F, 0x80 | 0x1F); // Noise enable, max rate
        opm.write_reg(0x27, 0xC7); // Ch 7 both L+R, CON=7
        opm.write_reg(0x7F, 0x00); // Ch 7 C2 TL=0
        opm.write_reg(0x9F, 0x1F); // Ch 7 C2 AR=31
        opm.write_reg(0x08, 0x47); // Key-on C2 (bit 6) on ch 7

        let (mut pos, mut neg) = (false, false);
        for _ in 0..64 {
            let (l, _) = opm.next_sample();
            if l > 0 {
                pos = true;
            }
            if l < 0 {
                neg = true;
            }
        }
        assert!(pos && neg);
    }

    #[test]
    fn exponential_attack_ramps_gradually_and_decays_to_release() {
        let mut opm = Opm::new();
        opm.write_reg(0x20, 0xC7); // Ch 0 L+R, CON=7
        opm.write_reg(0x28, 0x4A); // KC = A4
        opm.write_reg(0x40, 0x01); // M1 MUL=1
        opm.write_reg(0x60, 0x00); // M1 TL=0
        opm.write_reg(0x80, 12);   // M1 AR=12 (gradual attack)
        opm.write_reg(0xA0, 16);   // M1 D1R=16
        opm.write_reg(0xE0, 0x48); // M1 D1L=4, RR=8
        opm.write_reg(0x08, 0x08); // Key-on M1

        for _ in 0..300 {
            opm.next_sample();
        }
        let eg_early = opm.channels[0].ops[0].eg_level;
        assert!(eg_early > 0 && eg_early < EG_SILENT, "eg_early={eg_early}");
        assert_eq!(opm.channels[0].ops[0].eg_phase, EgPhase::Attack);

        for _ in 0..16384 {
            opm.next_sample();
        }
        assert!(matches!(
            opm.channels[0].ops[0].eg_phase,
            EgPhase::Decay | EgPhase::Sustain
        ));

        opm.write_reg(0x08, 0x00);
        assert_eq!(opm.channels[0].ops[0].eg_phase, EgPhase::Release);
        for _ in 0..62500 {
            opm.next_sample();
        }
        assert_eq!(opm.active_mask() & 1, 0);
    }

    #[test]
    fn feedback_and_all_algorithms_produce_valid_output() {
        for con in 0..=7u8 {
            let mut opm = Opm::new();
            opm.write_reg(0x20, 0xC0 | (7 << 3) | con);
            opm.write_reg(0x28, 0x4A);
            for slot_base in [0x40u8, 0x48, 0x50, 0x58] {
                opm.write_reg(slot_base, 0x01);
                opm.write_reg(slot_base + 0x20, 0x00);
                opm.write_reg(slot_base + 0x40, 0x1F);
            }
            opm.write_reg(0x08, 0x78);

            let mut sounded = false;
            for _ in 0..128 {
                let (l, r) = opm.next_sample();
                if l != 0 && r != 0 {
                    sounded = true;
                }
            }
            assert!(sounded, "CON={con} produced silence");
        }
    }

    #[test]
    fn lfo_pm_and_am_modulate_and_reset_cleanly() {
        let mut opm = Opm::new();
        opm.write_reg(0x18, 0xFF);
        opm.write_reg(0x19, 0x80 | 127);
        opm.write_reg(0x19, 127);
        opm.write_reg(0x1B, 0x02);
        opm.write_reg(0x20, 0xC7);
        opm.write_reg(0x28, 0x4A);
        opm.write_reg(0x38, 0x73);
        opm.write_reg(0x40, 0x01);
        opm.write_reg(0x60, 0x00);
        opm.write_reg(0x80, 0x1F);
        opm.write_reg(0xA0, 0x80);
        opm.write_reg(0x08, 0x08);

        for _ in 0..64 {
            opm.next_sample();
        }
        assert!(opm.lfo_pm != 0 || opm.lfo_am != 0);

        let base_inc = {
            let mut op = opm.channels[0].ops[0].clone();
            op.update_phase_inc(opm.channels[0].kc, opm.channels[0].kf, 0);
            op.phase_inc
        };
        opm.write_reg(0x01, 0x02);
        for _ in 0..4 {
            opm.next_sample();
        }
        assert_eq!(opm.lfo_pm, 0);
        assert_eq!(opm.channels[0].ops[0].phase_inc, base_inc);
    }

    #[test]
    fn a4_kc_produces_expected_4mhz_frequency() {
        let mut opm = Opm::new();
        opm.write_reg(0x20, 0xC7);
        opm.write_reg(0x28, 0x4A);
        opm.write_reg(0x40, 0x01);
        opm.write_reg(0x60, 0x00);
        opm.write_reg(0x80, 0x1F);
        opm.write_reg(0x08, 0x08);

        let mut prev = 0i16;
        let mut cycles = 0usize;
        for i in 0..OPM_SAMPLE_RATE_4MHZ {
            let cur = opm.next_sample().0;
            if i > 0 && prev < 0 && cur >= 0 {
                cycles += 1;
            }
            prev = cur;
        }
        // 440 * (4.000 / 3.579545) = ~491.7 Hz.
        assert!((488..=495).contains(&cycles), "expected ~492 Hz, got {cycles} Hz");
    }

    #[test]
    fn operator_peak_and_lfo_am_match_nuked_scale() {
        let mut opm = Opm::new();
        opm.write_reg(0x20, 0xC7);
        opm.write_reg(0x28, 0x4A);
        opm.write_reg(0x40, 0x01);
        opm.write_reg(0x60, 0x00);
        opm.write_reg(0x80, 0x1F);
        opm.write_reg(0x08, 0x08);

        let mut peak = 0i16;
        for _ in 0..256 {
            peak = peak.max(opm.next_sample().0.abs());
        }
        // Nuked-OPM peak operator output: exprom[0] << 2 = 0x7fa << 2 = 8168.
        assert!((8140..=8168).contains(&peak), "unexpected peak {peak}");

        opm.write_reg(0x18, 0xFF);
        opm.write_reg(0x19, 127);
        opm.write_reg(0x1B, 0x01);
        opm.lfo_phase = 0;
        opm.step_lfo_and_noise();
        assert!((1000..=1016).contains(&opm.lfo_am), "lfo_am={}", opm.lfo_am);
        assert!(opm.lfo_counter < 0x40_0000);
    }

    #[test]
    fn pitch_update_matches_channel_pm_offset_and_noise_clocks_at_2x() {
        let mut opm = Opm::new();
        opm.write_reg(0x28, 0x4A);
        opm.write_reg(0x38, 0x40);
        opm.write_reg(0x40, 0x01);

        opm.channels[0].update_pitch(64);
        let inc_via_update = opm.channels[0].ops[0].phase_inc;
        let pm = Opm::channel_pm_offset(4, 64);
        let mut op_ref = opm.channels[0].ops[0].clone();
        op_ref.update_phase_inc(opm.channels[0].kc, opm.channels[0].kf, pm);
        assert_eq!(inc_via_update, op_ref.phase_inc);

        opm.write_reg(0x0F, 0x9F);
        opm.noise_lfsr = 1;
        opm.noise_counter = 0;
        opm.step_lfo_and_noise();
        assert_eq!(opm.noise_lfsr, 0x08000);
    }

    #[test]
    fn key_on_bits_map_c1_to_bit4_and_m2_to_bit5() {
        for (bit, slot_reg_off) in [(3u8, 0x00u8), (4, 0x10), (5, 0x08), (6, 0x18)] {
            let mut opm = Opm::new();
            opm.write_reg(0x20, 0xC7);
            opm.write_reg(0x28, 0x4A);
            opm.write_reg(0x40 + slot_reg_off, 0x01);
            opm.write_reg(0x60 + slot_reg_off, 0x00);
            opm.write_reg(0x80 + slot_reg_off, 0x1F);
            opm.write_reg(0x08, 1 << bit);

            let mut peak = 0i16;
            for _ in 0..64 {
                peak = peak.max(opm.next_sample().0.abs());
            }
            assert!(peak > 1000, "KON bit {bit} failed to trigger slot +{slot_reg_off:#x}");
        }
    }

    #[test]
    fn idle_catchup_matches_single_sample_stepping() {
        let mut opm = Opm::new();
        opm.write_reg(0x18, 0xF0);
        opm.write_reg(0x19, 0x80 | 127);
        opm.write_reg(0x1B, 0x02);
        assert_eq!(opm.active_mask(), 0);

        opm.advance_idle_samples(256);
        assert_eq!(opm.lfo_phase, 32);
        assert_eq!(opm.eg_counter, 256 / 3);
        assert_eq!(opm.eg_div, (256 % 3) as u8);
        assert!(opm.lfo_pm > 0);

        let mut single = Opm::new();
        single.write_reg(0x18, 0xF0);
        single.write_reg(0x19, 0x80 | 127);
        single.write_reg(0x1B, 0x02);
        for _ in 0..256 {
            single.next_sample();
        }
        assert_eq!(single.lfo_phase, opm.lfo_phase);
        assert_eq!(single.lfo_counter, opm.lfo_counter);
        assert_eq!(single.lfo_pm, opm.lfo_pm);
        assert_eq!(single.eg_counter, opm.eg_counter);
        assert_eq!(single.eg_div, opm.eg_div);
    }

    #[test]
    fn con2_pipeline_and_logsin_match_nuked_reference() {
        let mut opm = Opm::new();
        let regs: &[(u8, u8)] = &[
            (0x20, 0xC2), (0x28, 0x5E), (0x30, 0x00),
            (0x40, 3), (0x60, 15), (0x80, 31), (0xE0, 15),
            (0x48, 3), (0x68, 19), (0x88, 31), (0xE8, 15),
            (0x50, 2), (0x70, 8),  (0x90, 31), (0xF0, 15),
            (0x58, 3), (0x78, 14), (0x98, 31), (0xF8, 15),
            (0x08, 0x78),
        ];
        for &(r, v) in regs {
            opm.write_reg(r, v);
        }
        let samples = [
            opm.next_sample().1,
            opm.next_sample().1,
            opm.next_sample().1,
            opm.next_sample().1,
            opm.next_sample().1,
            opm.next_sample().1,
        ];
        // Nuked-OPM op_out[5] for C2 on samples 0..6: [81, -2396, 740, 798, 2410, -1658]
        assert_eq!(samples, [81, -2396, 740, 798, 2410, -1658]);
    }

    #[test]
    fn lfo_waveforms_and_noise_amplitude_match_nuked() {
        // Triangle LFO starts at max AM attenuation (~1012 at AMD=127) and 0 PM after reset.
        let mut opm = Opm::new();
        opm.write_reg(0x01, 0x02);
        opm.write_reg(0x18, 0x80);
        opm.write_reg(0x19, 0x80 | 127);
        opm.write_reg(0x19, 127);
        opm.write_reg(0x1B, 0x02);
        opm.write_reg(0x01, 0x00);
        opm.step_lfo_and_noise();
        assert_eq!(opm.lfo_pm, 0);
        assert!((1000..=1016).contains(&opm.lfo_am), "tri initial lfo_am={}", opm.lfo_am);

        // Noise Ch 7 C2 linear peak is <= 2046 (Nuked-OPM: ±2044).
        let mut nopm = Opm::new();
        nopm.write_reg(0x0F, 0x9F);
        nopm.write_reg(0x27, 0xC7);
        nopm.write_reg(0x7F, 0x00);
        nopm.write_reg(0x9F, 0x1F);
        nopm.write_reg(0x08, 0x47);
        let mut peak = 0i16;
        for _ in 0..64 {
            peak = peak.max(nopm.next_sample().0.abs());
        }
        assert!((2040..=2046).contains(&peak), "noise peak={peak}");

        // LFO wave 3 (Noise) must sample-and-hold on LFO clock ticks, not change every sample.
        let mut lopm = Opm::new();
        lopm.write_reg(0x01, 0x02);
        lopm.write_reg(0x18, 0xC6);
        lopm.write_reg(0x19, 0xFF);
        lopm.write_reg(0x19, 127);
        lopm.write_reg(0x1B, 0x03);
        lopm.write_reg(0x01, 0x00);
        lopm.step_lfo_and_noise();
        let initial_pm = lopm.lfo_pm;
        let initial_am = lopm.lfo_am;
        for _ in 0..30 {
            lopm.step_lfo_and_noise();
            assert_eq!(lopm.lfo_pm, initial_pm);
            assert_eq!(lopm.lfo_am, initial_am);
        }
        let mut changed = false;
        for _ in 0..100 {
            lopm.step_lfo_and_noise();
            if lopm.lfo_pm != initial_pm || lopm.lfo_am != initial_am {
                changed = true;
                break;
            }
        }
        assert!(changed, "wave 3 noise LFO should update on LFO clock ticks");
    }

    #[test]
    fn ct1_and_ct2_reflect_register_1b() {
        let mut opm = Opm::new();
        assert!(!opm.ct1());
        assert!(!opm.ct2());
        opm.write_reg(0x1B, 0xC0);
        assert!(opm.ct1());
        assert!(opm.ct2());
        opm.write_reg(0x1B, 0x40);
        assert!(!opm.ct1());
        assert!(opm.ct2());
    }
}
