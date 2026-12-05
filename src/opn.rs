//! Yamaha YM2203 (OPN) FM Operator Type-N + SSG sound generator.
//!
//! Models the chip's 3-channel 4-operator FM synthesizer and integrated YM2149-compatible
//! 3-channel SSG:
//! - Prescaler selection (`$2D` 1/6, `$2E` 1/3, `$2F` 1/2) governing FM, Timer A/B, and SSG rates
//! - 20-bit phase generator (11-bit `F-Num`, 3-bit `Block`, hardware keycode logic, `DT1`, `MUL`)
//! - Channel 3 Special Mode (4 independent operator frequencies) and Channel 3 CSM mode
//! - 10-bit envelope generator with 3-sample divider, `KS`, exponential attack, and full SSG-EG (`$90..$9F`)
//! - 1/4-wave log-sin and `2^-x` exp lookup tables, 2-sample `S1` feedback, 8 algorithms, and OPN pipeline delays
//! - Integrated 3-channel SSG (`$00..$0F`) with exact fractional tick accumulation per FM sample
//! - Split physical-pin output (`OpnSample { fm, ssg }`) for external analog mixing/filtering,
//!   plus a ready-to-use `FmChip` mixed mono output

use crate::common::{eval_sine_operator, DT1_TABLE, EG_OFF_LEVEL, EG_SILENT, EG_STEPHI};
use crate::ssg::Ssg;
use crate::util::filter::DcBlocker;
use crate::FmChip;

/// Master clock cycles per OPN native FM sample at default 1/6 prescaler (`$2D`: `6 * 12`).
pub const OPN_CLOCK_DIVIDER_DIV6: u32 = 72;

/// Master clock cycles per OPN native FM sample at 1/3 prescaler (`$2E`: `3 * 12`).
pub const OPN_CLOCK_DIVIDER_DIV3: u32 = 36;

/// Master clock cycles per OPN native FM sample at 1/2 prescaler (`$2F`: `2 * 12`).
pub const OPN_CLOCK_DIVIDER_DIV2: u32 = 24;

/// OPN native FM sample rate at 3.9936 MHz master clock (PC-8801 / PC-9801-26K: `3_993_600 / 72`).
pub const OPN_SAMPLE_RATE_PC88: u32 = 55_467;

/// OPN native FM sample rate at 4.000 MHz master clock (`4_000_000 / 72`).
pub const OPN_SAMPLE_RATE_4MHZ: u32 = 55_556;

/// OPN native FM sample rate at 3.579545 MHz NTSC master clock (`3_579_545 / 72`).
pub const OPN_SAMPLE_RATE_NTSC: u32 = 49_716;

/// Busy duration in OPN master clocks after a register data write.
pub const OPN_BUSY_CLOCKS: u32 = 32;

/// Default Q8 fixed-point SSG mixing gain (`640 == 2.5x`) matching PC-8801 / PC-9801-26K
/// board-level FM:SSG balance (SSG 1-channel AC peak ~`±5119` vs. FM single-carrier `±8168`).
pub const OPN_DEFAULT_SSG_GAIN_Q8: i32 = 640;

/// YM2203 internal clock prescaler configuration (`$2D`, `$2E`, `$2F`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpnPrescaler {
    /// Default reset mode (`$2D`): FM = `clock / 72`, SSG internal tick = `clock / 16`.
    Div6,
    /// Medium speed (`$2E`): FM = `clock / 36`, SSG internal tick = `clock / 8`.
    Div3,
    /// High speed (`$2F`): FM = `clock / 24`, SSG internal tick = `clock / 4`.
    Div2,
}

impl OpnPrescaler {
    /// Master clock cycles per native FM sample.
    #[inline]
    pub const fn fm_clock_divider(self) -> u32 {
        match self {
            Self::Div6 => OPN_CLOCK_DIVIDER_DIV6,
            Self::Div3 => OPN_CLOCK_DIVIDER_DIV3,
            Self::Div2 => OPN_CLOCK_DIVIDER_DIV2,
        }
    }

    /// Master clock cycles per SSG internal half-period tick (tone frequency = `clock / (2 * div * TP)`).
    #[inline]
    pub const fn ssg_tick_divider(self) -> u32 {
        match self {
            Self::Div6 => 16,
            Self::Div3 => 8,
            Self::Div2 => 4,
        }
    }
}

/// Split physical-pin output for one YM2203 native FM sample.
///
/// Mirrors real YM2203 hardware where FM audio is emitted digitally to an external YM3014 DAC
/// and the 3 SSG channels are emitted on separate unipolar analog pins (`ANALOG A/B/C`) for
/// board-level analog mixing and filtering.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OpnSample {
    /// Mono 16-bit signed FM output (YM3014 DAC equivalent).
    pub fm: i16,
    /// Unipolar per-channel SSG outputs `[A, B, C]` (`0..=4095` each, averaged over one FM sample).
    pub ssg: [i16; 3],
}

/// Envelope phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EgPhase {
    Off,
    Attack,
    Decay,
    Sustain,
    Release,
}

/// Computes the 5-bit OPN keycode (`0..=31`) from 3-bit `block` and 11-bit `fnum`.
#[inline]
const fn calc_kcode(block: u8, fnum: u16) -> u8 {
    let f11 = ((fnum >> 10) & 1) as u8;
    let f10 = ((fnum >> 9) & 1) as u8;
    let f9 = ((fnum >> 8) & 1) as u8;
    let f8 = ((fnum >> 7) & 1) as u8;
    let note_lsb = (f11 & (f10 | f9 | f8)) | ((1 - f11) & f10 & f9 & f8);
    ((block & 0x07) << 2) | (f11 << 1) | note_lsb
}

#[derive(Debug, Clone)]
struct Operator {
    // Registers
    dt1: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    dr: u8,
    sr: u8,
    sl: u16, // pre-shifted sustain threshold (0..=992)
    rr: u8,
    ssg_eg: u8, // bits 3..0 = EN, ATT, ALT, HOLD

    // Phase & Envelope state
    phase: u32,
    phase_inc: u32,
    kcode: u8,
    eg_phase: EgPhase,
    eg_level: u16,
    ssg_inv: bool,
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
            dr: 0,
            sr: 0,
            sl: 0,
            rr: 0,
            ssg_eg: 0,
            phase: 0,
            phase_inc: 0,
            kcode: 0,
            eg_phase: EgPhase::Off,
            eg_level: EG_SILENT,
            ssg_inv: false,
            key_on: false,
            out: 0,
        }
    }

    #[inline]
    const fn ssg_enabled(&self) -> bool {
        (self.ssg_eg & 0x08) != 0
    }

    #[inline]
    const fn ssg_att(&self) -> bool {
        (self.ssg_eg & 0x04) != 0
    }

    #[inline]
    const fn ssg_hold_up(&self) -> bool {
        self.key_on && matches!(self.ssg_eg & 0x07, 0x03 | 0x05)
    }

    #[inline]
    const fn effective_rate(&self, base_5bit: u8) -> u8 {
        if base_5bit == 0 {
            return 0;
        }
        let ksv = self.kcode >> (3 - self.ks);
        let r = (base_5bit << 1) + ksv;
        if r > 63 { 63 } else { r }
    }

    fn update_phase_inc(&mut self, block: u8, fnum: u16) {
        self.kcode = calc_kcode(block, fnum);
        let mut basefreq = ((fnum as u32) << (block & 0x07)) >> 1;
        let dt1_mag = DT1_TABLE[(self.dt1 & 3) as usize][self.kcode as usize] as u32;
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

    fn key_on(&mut self) {
        if self.key_on {
            return;
        }
        self.key_on = true;
        self.phase = 0;
        self.ssg_inv = false;
        let rate = self.effective_rate(self.ar);
        if rate >= 62 {
            self.eg_level = 0;
            self.eg_phase = if self.sl == 0 {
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
            if self.ssg_enabled() && (self.ssg_inv ^ self.ssg_att()) {
                self.eg_level = 0x200u16.wrapping_sub(self.eg_level) & 0x3FF;
            }
            self.ssg_inv = false;
            let eg_off = if self.ssg_enabled() {
                self.eg_level >= 0x200
            } else {
                self.eg_level >= EG_OFF_LEVEL
            };
            if eg_off {
                self.eg_level = EG_SILENT;
                self.eg_phase = EgPhase::Off;
            } else {
                self.eg_phase = EgPhase::Release;
            }
        }
    }

    fn csm_key_on(&mut self) {
        if self.key_on {
            return;
        }
        self.phase = 0;
        self.ssg_inv = false;
        let rate = self.effective_rate(self.ar);
        if rate >= 62 {
            self.eg_level = 0;
        }
        self.eg_phase = EgPhase::Release;
    }

    fn step_eg(&mut self, eg_counter: u32) {
        if self.eg_phase == EgPhase::Off {
            return;
        }

        // Handle SSG-EG wrap at 0x200 matching YM2203 hardware envelope logic.
        if self.ssg_enabled() && self.eg_level >= 0x200 && self.eg_phase != EgPhase::Attack {
            if self.key_on {
                let mode = self.ssg_eg & 0x03;
                if mode == 0x00 {
                    self.phase = 0;
                }
                if mode == 0x02 {
                    self.ssg_inv = !self.ssg_inv;
                } else if mode == 0x03 {
                    self.ssg_inv = true;
                }
                if (self.ssg_eg & 0x01) == 0 {
                    // Repeat
                    let ar_rate = self.effective_rate(self.ar);
                    if ar_rate >= 62 {
                        self.eg_level = 0;
                        self.eg_phase = if self.sl == 0 {
                            EgPhase::Sustain
                        } else {
                            EgPhase::Decay
                        };
                    } else {
                        self.eg_phase = EgPhase::Attack;
                    }
                } else if self.ssg_hold_up() {
                    // Hold at inverted high level (0x0B / 0x0D)
                    return;
                } else {
                    // Hold at silence (0x09 / 0x0F)
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                    return;
                }
            } else {
                self.eg_level = EG_SILENT;
                self.eg_phase = EgPhase::Off;
                return;
            }
        }

        let rate = match self.eg_phase {
            EgPhase::Off => return,
            EgPhase::Attack => self.effective_rate(self.ar),
            EgPhase::Decay => self.effective_rate(self.dr),
            EgPhase::Sustain => self.effective_rate(self.sr),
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
                    self.eg_level =
                        (self.eg_level as i32 + delta).clamp(0, EG_SILENT as i32) as u16;
                }
                if self.eg_level == 0 {
                    self.eg_phase = if self.sl == 0 {
                        EgPhase::Sustain
                    } else {
                        EgPhase::Decay
                    };
                }
            }
            EgPhase::Decay => {
                let inc = if self.ssg_enabled() { step << 2 } else { step };
                self.eg_level = (self.eg_level + inc).min(EG_SILENT);
                if !self.ssg_enabled() && self.eg_level >= EG_OFF_LEVEL {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                } else if self.eg_level >= self.sl {
                    self.eg_phase = EgPhase::Sustain;
                }
            }
            EgPhase::Sustain => {
                let inc = if self.ssg_enabled() { step << 2 } else { step };
                self.eg_level = (self.eg_level + inc).min(EG_SILENT);
                if !self.ssg_enabled() && self.eg_level >= EG_OFF_LEVEL {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                }
            }
            EgPhase::Release => {
                let inc = if self.ssg_enabled() { step << 2 } else { step };
                self.eg_level = (self.eg_level + inc).min(EG_SILENT);
                let eg_off = if self.ssg_enabled() {
                    self.eg_level >= 0x200
                } else {
                    self.eg_level >= EG_OFF_LEVEL
                };
                if eg_off {
                    self.eg_level = EG_SILENT;
                    self.eg_phase = EgPhase::Off;
                }
            }
            EgPhase::Off => {}
        }
    }

    #[inline]
    fn effective_eg_level(&self) -> u16 {
        if self.ssg_enabled()
            && self.eg_phase != EgPhase::Release
            && self.eg_phase != EgPhase::Off
            && (self.ssg_inv ^ self.ssg_att())
        {
            0x200u16.wrapping_sub(self.eg_level) & 0x3FF
        } else {
            self.eg_level
        }
    }

    #[inline]
    fn compute_sample(&mut self, modulation: i32) -> i32 {
        let phase_10 = (((self.phase >> 10) as i32 + modulation) & 0x3FF) as u32;
        self.phase = (self.phase + self.phase_inc) & 0xFFFFF;

        let eg = self.effective_eg_level();
        let total_eg = (eg + ((self.tl as u16) << 3)).min(EG_SILENT);
        self.out = eval_sine_operator(phase_10, total_eg);
        self.out
    }

    #[inline]
    const fn is_active(&self) -> bool {
        !matches!(self.eg_phase, EgPhase::Off)
    }
}

#[derive(Debug, Clone)]
struct Channel {
    fb: u8,
    con: u8,
    fnum: u16,
    block: u8,
    fnum_hi_latch: u8,
    op1_hist: [i32; 2],
    op2_prev: i32,
    /// Operators in register-offset order: `0: S1 (+0)`, `1: S3 (+4)`, `2: S2 (+8)`, `3: S4 (+C)`.
    ops: [Operator; 4],
}

impl Channel {
    const fn new() -> Self {
        Self {
            fb: 0,
            con: 0,
            fnum: 0,
            block: 0,
            fnum_hi_latch: 0,
            op1_hist: [0; 2],
            op2_prev: 0,
            ops: [
                Operator::new(),
                Operator::new(),
                Operator::new(),
                Operator::new(),
            ],
        }
    }

    #[inline]
    const fn is_active(&self) -> bool {
        self.ops[0].is_active()
            || self.ops[1].is_active()
            || self.ops[2].is_active()
            || self.ops[3].is_active()
    }

    fn update_all_ops_pitch(&mut self) {
        for op in &mut self.ops {
            op.update_phase_inc(self.block, self.fnum);
        }
    }

    fn step_eg(&mut self, eg_counter: u32) {
        for op in &mut self.ops {
            op.step_eg(eg_counter);
        }
    }

    #[inline]
    fn eval(&mut self) -> i32 {
        // OPN hardware TDM slot order: S1(0) -> S3(1) -> S2(2) -> S4(3).
        // S1 uses 2-sample self-feedback; S3 uses previous S1/S2; S2 uses current S1;
        // S4 uses current S1/S3 and previous S2.
        let s1_prev = self.op1_hist[0];
        let s2_prev = self.op2_prev;

        let fb = if self.fb == 0 {
            0
        } else {
            (self.op1_hist[0] + self.op1_hist[1]) >> (10 - self.fb)
        };
        let s1 = self.ops[0].compute_sample(fb);

        let s3_mod = match self.con {
            0 | 2 => s2_prev >> 1,
            1 => (s1_prev + s2_prev) >> 1,
            5 => s1_prev >> 1,
            _ => 0,
        };
        let s3 = self.ops[1].compute_sample(s3_mod);

        let s2_mod = match self.con {
            0 | 3 | 4 | 5 | 6 => s1 >> 1,
            _ => 0,
        };
        let s2 = self.ops[2].compute_sample(s2_mod);

        let s4_mod = match self.con {
            0 | 1 | 4 => s3 >> 1,
            2 => (s1 + s3) >> 1,
            3 => (s2_prev + s3) >> 1,
            5 => s1 >> 1,
            _ => 0,
        };
        let s4 = self.ops[3].compute_sample(s4_mod);

        self.op1_hist[1] = self.op1_hist[0];
        self.op1_hist[0] = s1;
        self.op2_prev = s2;

        match self.con {
            0..=3 => s4,
            4 => s2 + s4,
            5 | 6 => s2 + s3 + s4,
            _ => s1 + s2 + s3 + s4,
        }
    }
}

/// Yamaha YM2203 FM Operator Type-N (OPN) with integrated YM2149-compatible SSG.
#[derive(Debug, Clone)]
pub struct Opn {
    addr_latch: u8,
    regs: [u8; 256],
    prescaler: OpnPrescaler,
    status: u8,
    busy_clocks: u32,
    timer_a_sub: u32,
    timer_b_sub: u32,
    eg_div: u8,
    eg_counter: u32,
    channels: [Channel; 3],
    /// Channel 3 Special Mode per-slot F-number/Block for `$A8/$AC` (S3), `$A9/$AD` (S1), `$AA/$AE` (S2).
    ch3_fnum: [u16; 3],
    ch3_block: [u8; 3],
    ch3_hi_latch: [u8; 3],
    active_mask: u8,
    ssg: Ssg,
    /// Fractional master-clock remainder for stepping SSG ticks in sync with FM samples.
    ssg_clock_acc: u32,
    /// Internal AC-coupling DC blocker used only by the convenience mixed [`Self::next_sample`] path.
    mix_dc_blocker: DcBlocker,
}

impl Default for Opn {
    fn default() -> Self {
        Self::new()
    }
}

impl FmChip for Opn {
    fn reset(&mut self) {
        Opn::reset(self);
    }

    #[inline]
    fn write_reg(&mut self, port: u8, reg: u8, val: u8) {
        if port == 0 {
            Opn::write_reg(self, reg, val);
        }
    }

    #[inline]
    fn next_sample(&mut self) -> (i16, i16) {
        Opn::next_sample(self)
    }
}

impl Opn {
    /// Creates a new YM2203 instance in its power-on reset state (1/6 prescaler).
    pub const fn new() -> Self {
        Self {
            addr_latch: 0,
            regs: [0; 256],
            prescaler: OpnPrescaler::Div6,
            status: 0,
            busy_clocks: 0,
            timer_a_sub: 0,
            timer_b_sub: 0,
            eg_div: 0,
            eg_counter: 0,
            channels: [Channel::new(), Channel::new(), Channel::new()],
            ch3_fnum: [0; 3],
            ch3_block: [0; 3],
            ch3_hi_latch: [0; 3],
            active_mask: 0,
            ssg: Ssg::new(),
            ssg_clock_acc: 0,
            mix_dc_blocker: DcBlocker::new(0.9977),
        }
    }

    /// Resets the chip to its power-on state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Returns the active clock prescaler (`$2D` / `$2E` / `$2F`).
    #[inline]
    pub const fn prescaler(&self) -> OpnPrescaler {
        self.prescaler
    }

    /// Returns the master clock divider per native FM sample for the active prescaler (`72`, `36`, or `24`).
    #[inline]
    pub const fn fm_clock_divider(&self) -> u32 {
        self.prescaler.fm_clock_divider()
    }

    /// Returns a shared reference to the integrated [`Ssg`] core.
    #[inline]
    pub const fn ssg(&self) -> &Ssg {
        &self.ssg
    }

    /// Returns a mutable reference to the integrated [`Ssg`] core (e.g. for I/O Port A/B input pins).
    #[inline]
    pub fn ssg_mut(&mut self) -> &mut Ssg {
        &mut self.ssg
    }

    /// Latches the target register address (YM2203 `A0 = 0` write).
    ///
    /// Prescaler select registers (`$2D`, `$2E`, `$2F`) take effect on address write as on hardware.
    #[inline]
    pub fn write_addr(&mut self, addr: u8) {
        self.addr_latch = addr;
        match addr {
            0x2D => self.prescaler = OpnPrescaler::Div6,
            0x2E => self.prescaler = OpnPrescaler::Div3,
            0x2F => self.prescaler = OpnPrescaler::Div2,
            _ => {}
        }
    }

    /// Returns the currently latched register address.
    #[inline]
    pub const fn addr_latch(&self) -> u8 {
        self.addr_latch
    }

    /// Writes `val` to the latched register, sets the Busy flag, and updates synthesis state
    /// (YM2203 `A0 = 1` write).
    #[inline]
    pub fn write_data(&mut self, val: u8) {
        let r = self.addr_latch;
        self.busy_clocks = OPN_BUSY_CLOCKS;
        self.write_reg(r, val);
    }

    /// Writes `val` to the latched register for timer/control/prescaler/SSG-IO tracking only
    /// (skipping FM synthesis updates), and sets the Busy flag.
    #[inline]
    pub fn write_data_timers_only(&mut self, val: u8) {
        let r = self.addr_latch;
        self.regs[r as usize] = val;
        self.busy_clocks = OPN_BUSY_CLOCKS;
        match r {
            0x00..=0x0F => self.ssg.write_reg(r, val),
            0x27 => {
                if (val & 0x10) != 0 {
                    self.status &= !0x01;
                }
                if (val & 0x20) != 0 {
                    self.status &= !0x02;
                }
            }
            0x2D => self.prescaler = OpnPrescaler::Div6,
            0x2E => self.prescaler = OpnPrescaler::Div3,
            0x2F => self.prescaler = OpnPrescaler::Div2,
            _ => {}
        }
    }

    /// Writes an OPN register directly without modifying the Busy counter.
    #[inline]
    pub fn write_reg(&mut self, reg: u8, val: u8) {
        self.regs[reg as usize] = val;
        self.apply_register(reg, val);
    }

    /// Reads the YM2203 status register (`A0 = 0` read):
    /// - bit 7: Busy
    /// - bit 1: Timer B overflow flag
    /// - bit 0: Timer A overflow flag
    #[inline]
    pub const fn read_status(&self) -> u8 {
        let busy = if self.busy_clocks != 0 { 0x80 } else { 0 };
        (self.status & 0x03) | busy
    }

    /// Reads the latched register data (`A0 = 1` read): returns SSG register data for `$00..$0F`,
    /// or `0` for write-only FM registers.
    #[inline]
    pub const fn read_data(&self) -> u8 {
        if self.addr_latch <= 0x0F {
            self.ssg.read_reg(self.addr_latch)
        } else {
            0
        }
    }

    /// Returns `true` if either Timer A or Timer B IRQ flag is set.
    #[inline]
    pub const fn irq_active(&self) -> bool {
        (self.status & 0x03) != 0
    }

    /// Returns a bitmask of currently active FM channels (`bits 0..2`).
    #[inline]
    pub const fn active_mask(&self) -> u8 {
        self.active_mask
    }

    /// Returns `true` if any FM channel or SSG channel is currently active.
    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active_mask != 0 || self.ssg.is_active()
    }

    /// Returns the raw 256-byte register shadow array.
    #[inline]
    pub const fn regs(&self) -> &[u8; 256] {
        &self.regs
    }

    /// Advances Busy counter and Timer A/B by `opn_clocks` master clock cycles.
    ///
    /// Returns `true` if Timer A overflowed with Channel 3 CSM mode enabled (`reg $27` bits 7..6 == `10`).
    #[inline]
    pub fn advance_timers(&mut self, opn_clocks: u32) -> bool {
        if self.busy_clocks != 0 {
            self.busy_clocks = self.busy_clocks.saturating_sub(opn_clocks);
        }

        let ctrl = self.regs[0x27];
        if (ctrl & 0x03) == 0 {
            return false;
        }

        let fm_div = self.prescaler.fm_clock_divider();
        let mut csm_trigger = false;

        // Timer A: 10-bit value from regs[0x24] (hi 8) and regs[0x25] (lo 2)
        // Period = (1024 - TA) * fm_div master clocks (1 native FM sample per tick)
        if (ctrl & 0x01) != 0 {
            let ta = ((self.regs[0x24] as u32) << 2) | ((self.regs[0x25] & 0x03) as u32);
            let period_clocks = (1024 - ta).max(1) * fm_div;
            self.timer_a_sub = self.timer_a_sub.saturating_add(opn_clocks);
            if self.timer_a_sub >= period_clocks {
                self.timer_a_sub -= period_clocks;
                if self.timer_a_sub >= period_clocks {
                    self.timer_a_sub %= period_clocks;
                }
                if (ctrl & 0x04) != 0 {
                    self.status |= 0x01;
                }
                if ((ctrl >> 6) & 0x03) == 2 {
                    csm_trigger = true;
                }
            }
        }

        // Timer B: 8-bit value from regs[0x26]
        // Period = (256 - TB) * 16 * fm_div master clocks (16 native FM samples per tick)
        if (ctrl & 0x02) != 0 {
            let tb = self.regs[0x26] as u32;
            let period_clocks = (256 - tb).max(1) * (fm_div * 16);
            self.timer_b_sub = self.timer_b_sub.saturating_add(opn_clocks);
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

    /// Triggers CSM key-on on Channel 3 (called when Timer A overflows in CSM mode).
    pub fn trigger_csm(&mut self) {
        let ch = &mut self.channels[2];
        for op in &mut ch.ops {
            op.csm_key_on();
        }
        if ch.is_active() {
            self.active_mask |= 1 << 2;
        }
    }

    /// Renders one native FM sample without advancing timers/Busy, returning split FM and SSG
    /// physical-pin outputs (`OpnSample { fm, ssg: [A, B, C] }`).
    #[inline]
    pub fn render_sample_split(&mut self) -> OpnSample {
        let fm = if self.active_mask == 0 {
            self.advance_fm_idle_eg(1);
            0
        } else {
            self.step_fm_sample()
        };
        let ssg = self.step_ssg_for_fm_sample();
        OpnSample { fm, ssg }
    }

    /// Advances the chip by one native FM sample (including Busy, Timer A/B, and CSM) and returns
    /// split FM and SSG physical-pin outputs for external board-level mixing and filtering.
    #[inline]
    pub fn next_sample_split(&mut self) -> OpnSample {
        if self.advance_timers(self.prescaler.fm_clock_divider()) {
            self.trigger_csm();
        }
        self.render_sample_split()
    }

    /// Renders one native sample without advancing timers/Busy, returning a default DC-blocked
    /// FM + SSG mono mix (PC-8801 / PC-9801-26K reference balance via [`OPN_DEFAULT_SSG_GAIN_Q8`])
    /// duplicated to `(left, right)`.
    #[inline]
    pub fn render_sample(&mut self) -> (i16, i16) {
        let split = self.render_sample_split();
        let ssg_raw = (split.ssg[0] as i32 + split.ssg[1] as i32 + split.ssg[2] as i32) as i16;
        let ssg_ac = self.mix_dc_blocker.process(ssg_raw) as i32;
        let ssg_scaled = (ssg_ac * OPN_DEFAULT_SSG_GAIN_Q8) >> 8;
        let mixed = (split.fm as i32 + ssg_scaled).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        (mixed, mixed)
    }

    /// Advances the chip by one native FM sample (including Busy, Timer A/B, and CSM) and returns
    /// a default DC-blocked FM + SSG mono mix duplicated to `(left, right)`.
    #[inline]
    pub fn next_sample(&mut self) -> (i16, i16) {
        if self.advance_timers(self.prescaler.fm_clock_divider()) {
            self.trigger_csm();
        }
        self.render_sample()
    }

    /// Fast-forwards FM EG counters by `samples` silent native FM samples when FM is idle.
    #[inline]
    pub fn advance_idle_samples(&mut self, samples: u64) {
        self.advance_fm_idle_eg(samples);
    }

    #[inline]
    fn advance_fm_idle_eg(&mut self, samples: u64) {
        let total_eg = (self.eg_div as u64) + samples;
        self.eg_counter = self.eg_counter.wrapping_add((total_eg / 3) as u32);
        self.eg_div = (total_eg % 3) as u8;
    }

    #[inline]
    fn step_ssg_for_fm_sample(&mut self) -> [i16; 3] {
        let fm_clocks = self.prescaler.fm_clock_divider();
        let ssg_div = self.prescaler.ssg_tick_divider();
        let total = self.ssg_clock_acc + fm_clocks;
        let ticks = total / ssg_div;
        self.ssg_clock_acc = total % ssg_div;

        if ticks == 0 {
            return self.ssg.channel_outputs();
        }
        let mut acc = [0i32; 3];
        for _ in 0..ticks {
            let out = self.ssg.next_tick();
            acc[0] += out[0] as i32;
            acc[1] += out[1] as i32;
            acc[2] += out[2] as i32;
        }
        let t = ticks as i32;
        [(acc[0] / t) as i16, (acc[1] / t) as i16, (acc[2] / t) as i16]
    }

    fn step_fm_sample(&mut self) -> i16 {
        self.eg_div += 1;
        let run_eg = if self.eg_div >= 3 {
            self.eg_div = 0;
            self.eg_counter = self.eg_counter.wrapping_add(1);
            true
        } else {
            false
        };

        let mut acc: i32 = 0;
        let mut new_active: u8 = 0;

        for ch_idx in 0..3 {
            if (self.active_mask & (1 << ch_idx)) == 0 {
                continue;
            }
            let ch = &mut self.channels[ch_idx];
            if run_eg {
                ch.step_eg(self.eg_counter);
            }
            acc += ch.eval();
            if ch.is_active() {
                new_active |= 1 << ch_idx;
            }
        }
        self.active_mask = new_active;

        acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16
    }

    #[inline]
    const fn ch3_special_mode(&self) -> bool {
        (self.regs[0x27] & 0xC0) != 0
    }

    fn update_ch3_pitches(&mut self) {
        if self.ch3_special_mode() {
            // YM2203 / OPN Channel 3 Special Mode frequency mapping:
            //   $A9/$AD -> S1 (ops[0])
            //   $A8/$AC -> S3 (ops[1])
            //   $AA/$AE -> S2 (ops[2])
            //   $A2/$A6 -> S4 (ops[3])
            let ch = &mut self.channels[2];
            ch.ops[0].update_phase_inc(self.ch3_block[1], self.ch3_fnum[1]);
            ch.ops[1].update_phase_inc(self.ch3_block[0], self.ch3_fnum[0]);
            ch.ops[2].update_phase_inc(self.ch3_block[2], self.ch3_fnum[2]);
            ch.ops[3].update_phase_inc(ch.block, ch.fnum);
        } else {
            self.channels[2].update_all_ops_pitch();
        }
    }

    fn update_op_pitch(&mut self, ch_idx: usize, slot: usize) {
        if ch_idx == 2 && self.ch3_special_mode() {
            let (block, fnum) = match slot {
                0 => (self.ch3_block[1], self.ch3_fnum[1]), // S1 ($A9/$AD)
                1 => (self.ch3_block[0], self.ch3_fnum[0]), // S3 ($A8/$AC)
                2 => (self.ch3_block[2], self.ch3_fnum[2]), // S2 ($AA/$AE)
                _ => (self.channels[2].block, self.channels[2].fnum), // S4 ($A2/$A6)
            };
            self.channels[2].ops[slot].update_phase_inc(block, fnum);
        } else {
            let ch = &mut self.channels[ch_idx];
            ch.ops[slot].update_phase_inc(ch.block, ch.fnum);
        }
    }

    fn apply_register(&mut self, reg: u8, val: u8) {
        match reg {
            0x00..=0x0F => self.ssg.write_reg(reg, val),
            0x27 => {
                if (val & 0x10) != 0 {
                    self.status &= !0x01;
                }
                if (val & 0x20) != 0 {
                    self.status &= !0x02;
                }
                self.update_ch3_pitches();
            }
            0x28 => {
                let ch_idx = (val & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let ch = &mut self.channels[ch_idx];
                // Bits 4..7 = S1(0), S2(2), S3(1), S4(3) in register-offset slot order
                const KON_SLOT: [usize; 4] = [0, 2, 1, 3];
                for (bit, &slot) in KON_SLOT.iter().enumerate() {
                    if (val & (1 << (4 + bit))) != 0 {
                        ch.ops[slot].key_on();
                    } else {
                        ch.ops[slot].key_off();
                    }
                }
                if ch.is_active() {
                    self.active_mask |= 1 << ch_idx;
                }
            }
            0x2D => self.prescaler = OpnPrescaler::Div6,
            0x2E => self.prescaler = OpnPrescaler::Div3,
            0x2F => self.prescaler = OpnPrescaler::Div2,
            0x30..=0x3F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                op.dt1 = (val >> 4) & 0x07;
                op.mul = val & 0x0F;
                self.update_op_pitch(ch_idx, slot);
            }
            0x40..=0x4F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_idx].ops[slot].tl = val & 0x7F;
            }
            0x50..=0x5F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                op.ks = (val >> 6) & 0x03;
                op.ar = val & 0x1F;
            }
            0x60..=0x6F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_idx].ops[slot].dr = val & 0x1F;
            }
            0x70..=0x7F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_idx].ops[slot].sr = val & 0x1F;
            }
            0x80..=0x8F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                let sl = (val >> 4) & 0x0F;
                op.sl = if sl == 15 { 0x3E0 } else { (sl as u16) << 5 };
                op.rr = val & 0x0F;
            }
            0x90..=0x9F => {
                let ch_idx = (reg & 0x03) as usize;
                if ch_idx >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_idx].ops[slot].ssg_eg = val & 0x0F;
            }
            0xA0..=0xA2 => {
                let ch_idx = (reg & 0x03) as usize;
                let hi = self.channels[ch_idx].fnum_hi_latch;
                self.channels[ch_idx].block = (hi >> 3) & 0x07;
                self.channels[ch_idx].fnum = (((hi & 0x07) as u16) << 8) | (val as u16);
                if ch_idx == 2 {
                    self.update_ch3_pitches();
                } else {
                    self.channels[ch_idx].update_all_ops_pitch();
                }
            }
            0xA4..=0xA6 => {
                let ch_idx = (reg & 0x03) as usize;
                self.channels[ch_idx].fnum_hi_latch = val & 0x3F;
            }
            0xA8..=0xAA => {
                let idx = (reg & 0x03) as usize;
                let hi = self.ch3_hi_latch[idx];
                self.ch3_block[idx] = (hi >> 3) & 0x07;
                self.ch3_fnum[idx] = (((hi & 0x07) as u16) << 8) | (val as u16);
                if self.ch3_special_mode() {
                    self.update_ch3_pitches();
                }
            }
            0xAC..=0xAE => {
                let idx = (reg & 0x03) as usize;
                self.ch3_hi_latch[idx] = val & 0x3F;
            }
            0xB0..=0xB2 => {
                let ch_idx = (reg & 0x03) as usize;
                self.channels[ch_idx].fb = (val >> 3) & 0x07;
                self.channels[ch_idx].con = val & 0x07;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_latched(opn: &mut Opn, reg: u8, val: u8) {
        opn.write_addr(reg);
        opn.write_data(val);
    }

    #[test]
    fn timer_a_b_prescaler_and_busy_behave_as_hardware() {
        let mut opn = Opn::new();
        assert_eq!(opn.prescaler(), OpnPrescaler::Div6);
        assert_eq!(opn.fm_clock_divider(), 72);

        write_latched(&mut opn, 0x24, 0xFF);
        write_latched(&mut opn, 0x25, 0x03); // TA = 1023 -> 1 sample = 72 OPN clocks
        assert_ne!(opn.read_status() & 0x80, 0, "busy after write");
        opn.advance_timers(OPN_BUSY_CLOCKS);
        assert_eq!(opn.read_status() & 0x80, 0, "busy clears after 32 clocks");

        write_latched(&mut opn, 0x27, 0x05); // Run TA + IRQ enable
        opn.advance_timers(OPN_CLOCK_DIVIDER_DIV6);
        assert!(opn.irq_active());
        assert_eq!(opn.read_status() & 0x03, 0x01);

        write_latched(&mut opn, 0x27, 0x10); // Reset TA flag
        assert!(!opn.irq_active());

        // Prescaler switching ($2E = 1/3, $2F = 1/2, $2D = 1/6)
        write_latched(&mut opn, 0x2E, 0x00);
        assert_eq!(opn.fm_clock_divider(), 36);
        write_latched(&mut opn, 0x2F, 0x00);
        assert_eq!(opn.fm_clock_divider(), 24);
        write_latched(&mut opn, 0x2D, 0x00);
        assert_eq!(opn.fm_clock_divider(), 72);
    }

    #[test]
    fn key_on_generates_waveform_and_skips_when_silent() {
        let mut opn = Opn::new();
        for _ in 0..16 {
            let s = opn.next_sample_split();
            assert_eq!(s.fm, 0);
            assert_eq!(s.ssg, [0, 0, 0]);
        }
        assert_eq!(opn.active_mask(), 0);

        opn.write_reg(0xB0, 0x07); // Ch 0 CON=7 (all carriers)
        opn.write_reg(0xA4, 0x24); // Block 4, Fnum hi = 4
        opn.write_reg(0xA0, 0x10); // Fnum = 0x410 (~440 Hz @ 3.9936 MHz)
        opn.write_reg(0x30, 0x01); // S1 MUL=1
        opn.write_reg(0x40, 0x00); // S1 TL=0
        opn.write_reg(0x50, 0x1F); // S1 AR=31
        opn.write_reg(0x80, 0x0F); // S1 SL=0, RR=15
        opn.write_reg(0x28, 0x10); // Key-on S1 on ch 0
        assert_ne!(opn.active_mask(), 0);

        let mut peak = 0i16;
        for _ in 0..256 {
            peak = peak.max(opn.next_sample_split().fm.abs());
        }
        // Silicon peak operator output: exprom[0] << 2 = 8168
        assert!((8140..=8168).contains(&peak), "unexpected peak {peak}");

        // Key-off and let fast RR=15 decay to silence
        opn.write_reg(0x28, 0x00);
        for _ in 0..2000 {
            opn.next_sample_split();
        }
        assert_eq!(opn.active_mask(), 0);
    }

    #[test]
    fn a4_fnum_produces_expected_pc88_frequency() {
        let mut opn = Opn::new();
        opn.write_reg(0xB0, 0x07);
        opn.write_reg(0xA4, 0x24); // Block=4, Fnum=0x410 (1040)
        opn.write_reg(0xA0, 0x10);
        opn.write_reg(0x30, 0x01);
        opn.write_reg(0x40, 0x00);
        opn.write_reg(0x50, 0x1F);
        opn.write_reg(0x28, 0x10);

        let mut prev = 0i16;
        let mut cycles = 0usize;
        for i in 0..OPN_SAMPLE_RATE_PC88 {
            let cur = opn.next_sample_split().fm;
            if i > 0 && prev < 0 && cur >= 0 {
                cycles += 1;
            }
            prev = cur;
        }
        // 1040 * 2^4 / 2 / 2^20 * 55466.67 = ~440.1 Hz
        assert!((438..=442).contains(&cycles), "expected ~440 Hz, got {cycles} Hz");
    }

    #[test]
    fn key_on_bits_map_s2_to_bit5_and_s3_to_bit6() {
        // Bits 4..7 = S1(+0), S2(+8), S3(+4), S4(+C)
        for (bit, slot_reg_off) in [(4u8, 0x00u8), (5, 0x08), (6, 0x04), (7, 0x0C)] {
            let mut opn = Opn::new();
            opn.write_reg(0xB0, 0x07);
            opn.write_reg(0xA4, 0x24);
            opn.write_reg(0xA0, 0x10);
            opn.write_reg(0x30 + slot_reg_off, 0x01);
            opn.write_reg(0x40 + slot_reg_off, 0x00);
            opn.write_reg(0x50 + slot_reg_off, 0x1F);
            opn.write_reg(0x28, 1 << bit);

            let mut peak = 0i16;
            for _ in 0..64 {
                peak = peak.max(opn.next_sample_split().fm.abs());
            }
            assert!(peak > 1000, "KON bit {bit} failed to trigger slot +{slot_reg_off:#x}");
        }
    }

    #[test]
    fn ch3_special_mode_maps_independent_slot_frequencies() {
        let mut opn = Opn::new();
        opn.write_reg(0x27, 0x40); // Ch3 Special Mode
        opn.write_reg(0xB2, 0x07); // Ch 2 (Ch3) CON=7

        // Distinct F-numbers: S1($A9/$AD)=0x200, S3($A8/$AC)=0x300, S2($AA/$AE)=0x400, S4($A2/$A6)=0x500
        opn.write_reg(0xAD, 0x22);
        opn.write_reg(0xA9, 0x00);
        opn.write_reg(0xAC, 0x23);
        opn.write_reg(0xA8, 0x00);
        opn.write_reg(0xAE, 0x24);
        opn.write_reg(0xAA, 0x00);
        opn.write_reg(0xA6, 0x25);
        opn.write_reg(0xA2, 0x00);

        for off in [0x00u8, 0x04, 0x08, 0x0C] {
            opn.write_reg(0x32 + off, 0x01);
        }

        let inc_s1 = opn.channels[2].ops[0].phase_inc;
        let inc_s3 = opn.channels[2].ops[1].phase_inc;
        let inc_s2 = opn.channels[2].ops[2].phase_inc;
        let inc_s4 = opn.channels[2].ops[3].phase_inc;
        assert!(inc_s1 < inc_s3 && inc_s3 < inc_s2 && inc_s2 < inc_s4);
    }

    #[test]
    fn ssg_eg_repeats_and_inverts_waveform() {
        let mut opn = Opn::new();
        opn.write_reg(0xB0, 0x07);
        opn.write_reg(0xA4, 0x24);
        opn.write_reg(0xA0, 0x10);
        opn.write_reg(0x30, 0x01);
        opn.write_reg(0x40, 0x00);
        opn.write_reg(0x50, 0x1F); // Instant attack
        opn.write_reg(0x60, 0x18); // Fast decay
        opn.write_reg(0x80, 0xF0); // SL=15
        opn.write_reg(0x90, 0x0A); // SSG-EG: Enable + Alternate (triangle loop)
        opn.write_reg(0x28, 0x10); // Key-on S1

        let mut saw_inv_false = false;
        let mut saw_inv_true = false;
        for _ in 0..4096 {
            opn.next_sample_split();
            if opn.channels[0].ops[0].ssg_inv {
                saw_inv_true = true;
            } else {
                saw_inv_false = true;
            }
        }
        assert!(saw_inv_false && saw_inv_true, "SSG-EG alternate must toggle ssg_inv");
        assert_ne!(opn.active_mask(), 0, "SSG-EG loop must remain active while key is held");
    }

    #[test]
    fn feedback_and_all_algorithms_produce_valid_output() {
        for con in 0..=7u8 {
            let mut opn = Opn::new();
            opn.write_reg(0xB0, (7 << 3) | con);
            opn.write_reg(0xA4, 0x24);
            opn.write_reg(0xA0, 0x10);
            for slot_off in [0x00u8, 0x04, 0x08, 0x0C] {
                opn.write_reg(0x30 + slot_off, 0x01);
                opn.write_reg(0x40 + slot_off, 0x00);
                opn.write_reg(0x50 + slot_off, 0x1F);
            }
            opn.write_reg(0x28, 0xF0); // Key-on all 4 slots on ch 0

            let mut sounded = false;
            for _ in 0..128 {
                if opn.next_sample_split().fm != 0 {
                    sounded = true;
                }
            }
            assert!(sounded, "CON={con} produced silence");
        }
    }

    #[test]
    fn integrated_ssg_produces_split_and_mixed_output_and_reads_back() {
        let mut opn = Opn::new();
        write_latched(&mut opn, 0x00, 16); // SSG Ch A tone period
        write_latched(&mut opn, 0x01, 0);
        write_latched(&mut opn, 0x07, 0x3E); // Enable Tone A only
        write_latched(&mut opn, 0x08, 0x0F); // Max fixed volume

        // Readback through A0=0 latch + A0=1 data read
        opn.write_addr(0x00);
        assert_eq!(opn.read_data(), 16);
        opn.write_addr(0x08);
        assert_eq!(opn.read_data(), 0x0F);

        let mut split_nonzero = false;
        let mut mixed_nonzero = false;
        for _ in 0..64 {
            let s = opn.next_sample_split();
            if s.ssg[0] > 0 {
                split_nonzero = true;
            }
            assert_eq!(s.ssg[1], 0);
            assert_eq!(s.ssg[2], 0);
        }
        for _ in 0..64 {
            let (l, r) = opn.next_sample();
            assert_eq!(l, r);
            if l != 0 {
                mixed_nonzero = true;
            }
        }
        assert!(split_nonzero);
        assert!(mixed_nonzero);
    }

    #[test]
    fn all_8_algorithms_match_silicon_reference() {
        // Hardware reference samples for simultaneous 4-slot key-on with FB=5, Block=4,
        // Fnum=0x410, DT1/MUL/TL = (1,3,12)/(2,2,16)/(5,1,10)/(0,1,4).
        const SILICON_REF: [[i16; 14]; 8] = [
            [123, 3786, 3976, 4288, 1421, -5428, 5684, 5548, 3568, 3192, 2258, 3596, -866, 3316],
            [123, 4952, -3706, 1041, 936, 2678, -1144, 88, -829, -5592, -4360, -3676, -4820, -4504],
            [266, 4676, 5624, -1961, 5776, -1005, 5428, -5072, 5716, 5256, 2488, -4688, 5356, -4288],
            [123, 4780, -4480, -1999, 3074, -194, 5032, 1627, 1828, 442, 5760, -5200, -5296, 3890],
            [217, 7026, 4862, 4604, 5760, 492, -890, -2012, -2316, -1900, -1426, -1329, -1036, -846],
            [259, 9294, -2, -2657, 8218, 4510, 7400, 10204, 10715, 9341, 5893, 596, -4165, -8036],
            [117, 3877, 226, 785, 4966, 3548, 5610, 6687, 7078, 6864, 5931, 4404, 3223, 2374],
            [41, 1119, 2399, 3915, 5278, 6126, 6521, 6919, 7408, 7812, 8166, 8456, 8751, 8994],
        ];

        for (con, expected) in SILICON_REF.iter().enumerate() {
            let mut opn = Opn::new();
            opn.write_reg(0xB0, (5 << 3) | (con as u8));
            opn.write_reg(0xA4, 0x24);
            opn.write_reg(0xA0, 0x10);
            opn.write_reg(0x30, 0x13);
            opn.write_reg(0x40, 12);
            opn.write_reg(0x50, 31);
            opn.write_reg(0x80, 0x0F);
            opn.write_reg(0x34, 0x22);
            opn.write_reg(0x44, 16);
            opn.write_reg(0x54, 31);
            opn.write_reg(0x84, 0x0F);
            opn.write_reg(0x38, 0x51);
            opn.write_reg(0x48, 10);
            opn.write_reg(0x58, 31);
            opn.write_reg(0x88, 0x0F);
            opn.write_reg(0x3C, 0x01);
            opn.write_reg(0x4C, 4);
            opn.write_reg(0x5C, 31);
            opn.write_reg(0x8C, 0x0F);
            opn.write_reg(0x28, 0xF0);

            let mut actual = [0i16; 14];
            for s in &mut actual {
                *s = opn.next_sample_split().fm;
            }
            assert_eq!(&actual, expected, "CON={con} mismatch vs hardware reference");
        }
    }

    #[test]
    fn ssg_eg_hold_modes_match_hardware() {
        // 0x09 (ATT=0,ALT=0,HOLD=1) and 0x0F (ATT=1,ALT=1,HOLD=1) hold at silence (EG_SILENT);
        // 0x0B (ATT=0,ALT=1,HOLD=1) and 0x0D (ATT=1,ALT=0,HOLD=1) hold inverted near max level.
        for ssg_mode in [0x09u8, 0x0B, 0x0D, 0x0F] {
            let mut opn = Opn::new();
            opn.write_reg(0xB0, 0x07);
            opn.write_reg(0xA4, 0x24);
            opn.write_reg(0xA0, 0x10);
            opn.write_reg(0x30, 0x01);
            opn.write_reg(0x40, 0x00);
            opn.write_reg(0x50, 31);
            opn.write_reg(0x60, 28);
            opn.write_reg(0x70, 28);
            opn.write_reg(0x80, 0x4F);
            opn.write_reg(0x90, ssg_mode);
            opn.write_reg(0x28, 0x10);

            for _ in 0..300 {
                opn.next_sample_split();
            }
            let eg = opn.channels[0].ops[0].effective_eg_level();
            if ssg_mode == 0x09 || ssg_mode == 0x0F {
                assert_eq!(eg, EG_SILENT, "SSG={ssg_mode:#04x} must hold silent");
            } else {
                // Inverted hold-up stays active (not EG_SILENT)
                assert!(
                    opn.channels[0].ops[0].is_active(),
                    "SSG={ssg_mode:#04x} must stay active in hold-up"
                );
                assert_ne!(eg, EG_SILENT, "SSG={ssg_mode:#04x} must not mute in hold-up");
            }
        }
    }

    #[test]
    fn ssg_a4_period_produces_expected_pc88_frequency() {
        let mut opn = Opn::new();
        // PC-8801 (3.9936 MHz, Div6): f = 3_993_600 / (32 * 284) = ~439.4 Hz (A4)
        opn.write_reg(0x00, (284u16 & 0xFF) as u8);
        opn.write_reg(0x01, (284u16 >> 8) as u8);
        opn.write_reg(0x07, 0x3E); // Enable Tone A only
        opn.write_reg(0x08, 0x0F); // Max volume

        let mut prev_hi = false;
        let mut cycles = 0usize;
        for i in 0..OPN_SAMPLE_RATE_PC88 {
            let hi = opn.next_sample_split().ssg[0] > 2048;
            if i > 0 && !prev_hi && hi {
                cycles += 1;
            }
            prev_hi = hi;
        }
        assert!(
            (437..=442).contains(&cycles),
            "expected ~439 Hz for SSG TP=284 at 3.9936 MHz, got {cycles} Hz"
        );
    }

    #[test]
    fn csm_triggers_only_channel_3() {
        let mut opn = Opn::new();
        for ch in 0..3u8 {
            opn.write_reg(0xB0 + ch, 0x07);
            opn.write_reg(0xA4 + ch, 0x24);
            opn.write_reg(0xA0 + ch, 0x10);
            opn.write_reg(0x30 + ch, 0x01);
            opn.write_reg(0x40 + ch, 0x00);
            opn.write_reg(0x50 + ch, 0x1F);
            opn.write_reg(0x80 + ch, 0x04);
        }
        opn.write_reg(0x24, 0xFF);
        opn.write_reg(0x25, 0x03); // TA = 1023 -> 1 sample
        opn.write_reg(0x27, 0x81); // CSM mode (bits 7..6 = 10) + Load TA

        let _ = opn.next_sample_split();
        assert_eq!(opn.active_mask(), 1 << 2, "CSM must only trigger Channel 3");
    }
}
