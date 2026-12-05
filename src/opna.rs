//! Yamaha YM2608 (OPNA) FM Operator Type-NA + SSG + ADPCM-A/B sound generator.
//!
//! Models the full YM2608 feature set:
//! - Dual-port 6-channel 4-operator FM synthesizer with stereo panning, LFO (AM/PM),
//!   Channel 3 Special Mode & CSM, full SSG-EG (`$90..$9F`), 8 algorithms with hardware
//!   `S1 -> S3 -> S2 -> S4` pipeline delays, prescaler (`$2D`/`$2E`/`$2F`), and Timer A/B + IRQ mask
//! - Integrated YM2149-compatible 3-channel SSG (`$00..$0F`, via [`crate::ssg::Ssg`])
//! - 6-channel ADPCM-A rhythm sound generator (`$10..$1F`, external 8 KB ROM via [`Opna::load_rhythm_rom`])
//! - 1-channel ADPCM-B Delta-T sampler (`port 1 $00..$10`, external up to 256 KB RAM)
//! - Split physical-output API (`OpnaSample { fm, ssg, rhythm, adpcm_b }`) plus `FmChip` stereo mix

#[cfg(feature = "alloc")]
use alloc::boxed::Box;
#[cfg(feature = "alloc")]
use alloc::vec;

use crate::common::{eval_sine_operator, DT1_TABLE, EG_OFF_LEVEL, EG_SILENT, EG_STEPHI};
use crate::ssg::Ssg;
use crate::util::filter::DcBlocker;
use crate::FmChip;

/// Master clock cycles per OPNA native FM sample at default 1/6 prescaler (`$2D`: `6 * 24`).
pub const OPNA_CLOCK_DIVIDER_DIV6: u32 = 144;

/// Master clock cycles per OPNA native FM sample at 1/3 prescaler (`$2E`: `3 * 24`).
pub const OPNA_CLOCK_DIVIDER_DIV3: u32 = 72;

/// Master clock cycles per OPNA native FM sample at 1/2 prescaler (`$2F`: `2 * 24`).
pub const OPNA_CLOCK_DIVIDER_DIV2: u32 = 48;

/// OPNA native FM sample rate at 7.9872 MHz master clock (PC-8801FA/MA, PC-9801-86: `7_987_200 / 144`).
pub const OPNA_SAMPLE_RATE_PC88: u32 = 55_467;

/// Busy duration in OPNA master clocks after a register data write.
pub const OPNA_BUSY_CLOCKS: u32 = 64;

/// Size of the YM2608 internal ADPCM-A rhythm ROM in bytes (`8 KB`).
pub const OPNA_RHYTHM_ROM_SIZE: usize = 8192;

/// Maximum external ADPCM-B RAM size supported by YM2608 (`256 KB`).
pub const OPNA_ADPCM_B_RAM_SIZE: usize = 256 * 1024;

/// Default Q8 fixed-point SSG mixing gain (`640 == 2.5x`) matching PC-8801FA/MA and PC-9801-86
/// board-level FM:SSG balance.
pub const OPNA_DEFAULT_SSG_GAIN_Q8: i32 = 640;

/// YM2608 internal clock prescaler configuration (`$2D`, `$2E`, `$2F`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpnaPrescaler {
    /// Default reset mode (`$2D`): FM = `clock / 144`, SSG internal tick = `clock / 32`.
    Div6,
    /// Medium speed (`$2E`): FM = `clock / 72`, SSG internal tick = `clock / 16`.
    Div3,
    /// High speed (`$2F`): FM = `clock / 48`, SSG internal tick = `clock / 8`.
    Div2,
}

impl OpnaPrescaler {
    /// Master clock cycles per native FM sample.
    #[inline]
    pub const fn fm_clock_divider(self) -> u32 {
        match self {
            Self::Div6 => OPNA_CLOCK_DIVIDER_DIV6,
            Self::Div3 => OPNA_CLOCK_DIVIDER_DIV3,
            Self::Div2 => OPNA_CLOCK_DIVIDER_DIV2,
        }
    }

    /// Master clock cycles per SSG internal half-period tick (tone frequency = `clock / (2 * div * TP)`).
    #[inline]
    pub const fn ssg_tick_divider(self) -> u32 {
        match self {
            Self::Div6 => 32,
            Self::Div3 => 16,
            Self::Div2 => 8,
        }
    }
}

/// Split output for one YM2608 native FM sample.
///
/// Mirrors hardware where FM, ADPCM-A rhythm, and ADPCM-B share the digital stereo DAC path
/// (YM3016) while SSG emits three unipolar analog channels (`ANALOG A/B/C`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OpnaSample {
    /// Stereo 16-bit signed FM output (`(left, right)`).
    pub fm: (i16, i16),
    /// Unipolar per-channel SSG outputs `[A, B, C]` (`0..=4095` each).
    pub ssg: [i16; 3],
    /// Stereo 16-bit signed ADPCM-A rhythm output (`(left, right)`).
    pub rhythm: (i16, i16),
    /// Stereo 16-bit signed ADPCM-B Delta-T output (`(left, right)`).
    pub adpcm_b: (i16, i16),
}

// ---------------------------------------------------------------------------
// LFO tables (YM2608 / YM2612 hardware)
// ---------------------------------------------------------------------------

const LFO_CYCLES: [u8; 8] = [108, 77, 71, 67, 62, 44, 8, 5];
const LFO_AM_SHIFT: [u8; 4] = [8, 3, 1, 0];

/// Hardware LFO PM modulation magnitude table (`[fnum_bit_group 0..7][pms 0..7]`) for quarter-wave
/// steps `0..=7`.
const LFO_PM_TABLE: [[u8; 8]; 8] = [
    [0, 0, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 1, 1, 1, 1],
    [0, 0, 0, 1, 1, 1, 2, 2],
    [0, 0, 1, 1, 2, 2, 3, 3],
    [0, 0, 1, 2, 2, 2, 3, 4],
    [0, 0, 2, 3, 4, 4, 5, 6],
    [0, 0, 4, 6, 8, 8, 10, 12],
    [0, 0, 8, 12, 16, 16, 20, 24],
];

#[inline]
const fn calc_lfo_pm_fnum(fnum: u16, pms: u8, lfo_cnt: u8) -> u16 {
    if pms == 0 {
        return fnum << 1;
    }
    let step = (lfo_cnt >> 2) & 0x1F;
    let quarter = if (step & 0x08) != 0 {
        (step ^ 0x07) & 0x07
    } else {
        step & 0x07
    };
    let mag = LFO_PM_TABLE[pms as usize][quarter as usize] as u32;
    let mut delta = 0u32;
    let f = fnum as u32;
    if (f & 0x400) != 0 {
        delta += mag;
    }
    if (f & 0x200) != 0 {
        delta += mag >> 1;
    }
    if (f & 0x100) != 0 {
        delta += mag >> 2;
    }
    if (f & 0x080) != 0 {
        delta += mag >> 3;
    }
    if (f & 0x040) != 0 {
        delta += mag >> 4;
    }
    if (f & 0x020) != 0 {
        delta += mag >> 5;
    }
    if (f & 0x010) != 0 {
        delta += mag >> 6;
    }
    let f12 = (fnum << 1) as i32;
    let out = if (step & 0x10) != 0 {
        f12 - (delta as i32)
    } else {
        f12 + (delta as i32)
    };
    (out & 0xFFF) as u16
}

// ---------------------------------------------------------------------------
// FM operator & channel (6-channel OPNA FM engine)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EgPhase {
    Off,
    Attack,
    Decay,
    Sustain,
    Release,
}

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
    dt1: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    am_en: bool,
    dr: u8,
    sr: u8,
    sl: u16,
    rr: u8,
    ssg_eg: u8,

    phase: u32,
    phase_inc: u32,
    kcode: u8,
    eg_phase: EgPhase,
    eg_level: u16,
    ssg_inv: bool,
    key_on: bool,
}

impl Operator {
    const fn new() -> Self {
        Self {
            dt1: 0,
            mul: 0,
            tl: 0,
            ks: 0,
            ar: 0,
            am_en: false,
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

    fn update_phase_inc(&mut self, block: u8, fnum: u16, pms: u8, lfo_cnt: u8) {
        self.kcode = calc_kcode(block, fnum);
        let f12 = calc_lfo_pm_fnum(fnum, pms, lfo_cnt) as u32;
        let mut basefreq = (f12 << (block & 0x07)) >> 2;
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
                    return;
                } else {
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
    fn compute_sample(&mut self, modulation: i32, am_atten: u16) -> i32 {
        let phase_10 = (((self.phase >> 10) as i32 + modulation) & 0x3FF) as u32;
        self.phase = (self.phase + self.phase_inc) & 0xFFFFF;

        let eg = self.effective_eg_level();
        let am = if self.am_en { am_atten } else { 0 };
        let total_eg = (eg + ((self.tl as u16) << 3) + am).min(EG_SILENT);
        eval_sine_operator(phase_10, total_eg)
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
    pan: u8, // bit 1 = Left, bit 0 = Right (default 0b11 = both L+R)
    ams: u8,
    pms: u8,
    fnum: u16,
    block: u8,
    fnum_hi_latch: u8,
    op1_hist: [i32; 2],
    op2_prev: i32,
    ops: [Operator; 4], // 0: S1, 1: S3, 2: S2, 3: S4
}

impl Channel {
    const fn new() -> Self {
        Self {
            fb: 0,
            con: 0,
            pan: 0x03, // Power-on default on YM2608: both L and R enabled
            ams: 0,
            pms: 0,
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

    fn update_all_ops_pitch(&mut self, lfo_cnt: u8) {
        for op in &mut self.ops {
            op.update_phase_inc(self.block, self.fnum, self.pms, lfo_cnt);
        }
    }

    fn step_eg(&mut self, eg_counter: u32) {
        for op in &mut self.ops {
            op.step_eg(eg_counter);
        }
    }

    #[inline]
    fn eval(&mut self, lfo_am: u16) -> (i32, i32) {
        let am_atten = if self.ams == 0 {
            0
        } else {
            lfo_am >> LFO_AM_SHIFT[self.ams as usize]
        };

        let s1_prev = self.op1_hist[0];
        let s2_prev = self.op2_prev;

        let fb = if self.fb == 0 {
            0
        } else {
            (self.op1_hist[0] + self.op1_hist[1]) >> (10 - self.fb)
        };
        let s1 = self.ops[0].compute_sample(fb, am_atten);

        let s3_mod = match self.con {
            0 | 2 => s2_prev >> 1,
            1 => (s1_prev + s2_prev) >> 1,
            5 => s1_prev >> 1,
            _ => 0,
        };
        let s3 = self.ops[1].compute_sample(s3_mod, am_atten);

        let s2_mod = match self.con {
            0 | 3 | 4 | 5 | 6 => s1 >> 1,
            _ => 0,
        };
        let s2 = self.ops[2].compute_sample(s2_mod, am_atten);

        let s4_mod = match self.con {
            0 | 1 | 4 => s3 >> 1,
            2 => (s1 + s3) >> 1,
            3 => (s2_prev + s3) >> 1,
            5 => s1 >> 1,
            _ => 0,
        };
        let s4 = self.ops[3].compute_sample(s4_mod, am_atten);

        self.op1_hist[1] = self.op1_hist[0];
        self.op1_hist[0] = s1;
        self.op2_prev = s2;

        let out = match self.con {
            0..=3 => s4,
            4 => s2 + s4,
            5 | 6 => s2 + s3 + s4,
            _ => s1 + s2 + s3 + s4,
        };

        let left = if (self.pan & 0x02) != 0 { out } else { 0 };
        let right = if (self.pan & 0x01) != 0 { out } else { 0 };
        (left, right)
    }
}

// ---------------------------------------------------------------------------
// ADPCM-A (YM2608 6-channel Rhythm Sound Generator)
// ---------------------------------------------------------------------------

/// Fixed start/end byte offsets inside the 8 KB YM2608 internal rhythm ROM (BD, SD, TOP, HH, TOM, RIM).
const RHYTHM_ROM_RANGES: [(usize, usize); 6] = [
    (0x0000, 0x01BF), // BD  (Bass Drum)
    (0x01C0, 0x043F), // SD  (Snare Drum)
    (0x0440, 0x1B7F), // TOP (Top Cymbal)
    (0x1B80, 0x1CFF), // HH  (High Hat)
    (0x1D00, 0x1F7F), // TOM (Tom Tom)
    (0x1F80, 0x1FFF), // RIM (Rim Shot)
];

const ADPCM_A_STEP_TABLE: [i32; 49] = [
    16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411,
    1552,
];

const ADPCM_A_STEP_INC: [isize; 8] = [-1, -1, -1, -1, 2, 5, 7, 9];

/// 0.75 dB/step attenuation multiplier table (Q10, `1024 == 1.0`) for ADPCM-A (`0..=63`).
const ADPCM_A_ATTEN_TABLE: [i32; 64] = [
    1024, 939, 861, 790, 724, 664, 609, 559,
    512, 470, 431, 395, 362, 332, 305, 279,
    256, 235, 215, 197, 181, 166, 152, 140,
    128, 117, 108, 99, 91, 83, 76, 70,
    64, 59, 54, 49, 45, 42, 38, 35,
    32, 29, 27, 25, 23, 21, 19, 17,
    16, 15, 13, 12, 11, 10, 10, 9,
    8, 7, 7, 6, 6, 5, 5, 4,
];

#[derive(Debug, Clone)]
struct RhythmChannel {
    pan: u8,   // bit 1 = Left, bit 0 = Right
    level: u8, // 0..=31 (31 = max volume, 0 = min)
    playing: bool,
    addr: usize,
    end: usize,
    low_nibble: bool,
    cur_byte: u8,
    accum: i32,
    step_idx: usize,
}

impl RhythmChannel {
    const fn new() -> Self {
        Self {
            pan: 0x03,
            level: 0x1F,
            playing: false,
            addr: 0,
            end: 0,
            low_nibble: false,
            cur_byte: 0,
            accum: 0,
            step_idx: 0,
        }
    }

    fn key_on(&mut self, start: usize, end: usize) {
        self.playing = true;
        self.addr = start;
        self.end = end;
        self.low_nibble = false;
        self.cur_byte = 0;
        self.accum = 0;
        self.step_idx = 0;
    }

    fn dump(&mut self) {
        self.playing = false;
        self.accum = 0;
    }

    fn step(&mut self, rom: &[u8; OPNA_RHYTHM_ROM_SIZE]) {
        if !self.playing {
            return;
        }
        let nibble = if !self.low_nibble {
            if self.addr > self.end || self.addr >= rom.len() {
                self.playing = false;
                self.accum = 0;
                return;
            }
            self.cur_byte = rom[self.addr];
            self.low_nibble = true;
            self.cur_byte >> 4
        } else {
            self.addr += 1;
            self.low_nibble = false;
            self.cur_byte & 0x0F
        };

        let step = ADPCM_A_STEP_TABLE[self.step_idx];
        let mut delta = step >> 3;
        if (nibble & 1) != 0 {
            delta += step >> 2;
        }
        if (nibble & 2) != 0 {
            delta += step >> 1;
        }
        if (nibble & 4) != 0 {
            delta += step;
        }
        if (nibble & 8) != 0 {
            self.accum -= delta;
        } else {
            self.accum += delta;
        }
        // 12-bit signed wrap matching YM2608 ADPCM-A silicon
        self.accum = (self.accum << 20) >> 20;
        self.step_idx =
            (self.step_idx as isize + ADPCM_A_STEP_INC[(nibble & 7) as usize]).clamp(0, 48)
                as usize;
    }

    #[inline]
    fn output(&self, total_level: u8) -> (i32, i32) {
        if !self.playing {
            return (0, 0);
        }
        // YM2608: higher level register = louder (TL 0..63, IL 0..31)
        let atten = (63 - (total_level & 0x3F)) as usize + (31 - (self.level & 0x1F)) as usize;
        if atten >= 64 {
            return (0, 0);
        }
        // Scale 12-bit accum (±2048) to match FM DAC range (±8192 max)
        let sample = (self.accum * ADPCM_A_ATTEN_TABLE[atten]) >> 8;
        let l = if (self.pan & 0x02) != 0 { sample } else { 0 };
        let r = if (self.pan & 0x01) != 0 { sample } else { 0 };
        (l, r)
    }
}

// ---------------------------------------------------------------------------
// ADPCM-B (YM2608 1-channel Delta-T Sampler, up to 256 KB external RAM)
// ---------------------------------------------------------------------------

const ADPCM_B_STEP_MIN: i32 = 127;
const ADPCM_B_STEP_MAX: i32 = 24_576;
const ADPCM_B_STEP_SCALE: [i32; 8] = [57, 57, 57, 57, 77, 102, 128, 153];

#[derive(Debug, Clone)]
struct AdpcmB {
    ctrl1: u8,
    ctrl2: u8,
    start: u16,
    stop: u16,
    limit: u16,
    delta_n: u16,
    level: u8,

    playing: bool,
    cur_addr: u32,
    low_nibble: bool,
    cur_byte: u8,
    position: u32,
    accum: i32,
    prev_accum: i32,
    step_size: i32,
    read_dummy: bool,

    // Status bits exposed via port 1 status (EOS=bit2, BRDY=bit3, ZERO=bit4)
    eos: bool,
    brdy: bool,
    zero: bool,
}

impl AdpcmB {
    const fn new() -> Self {
        Self {
            ctrl1: 0,
            ctrl2: 0,
            start: 0,
            stop: 0,
            limit: 0xFFFF,
            delta_n: 0,
            level: 0,
            playing: false,
            cur_addr: 0,
            low_nibble: false,
            cur_byte: 0,
            position: 0,
            accum: 0,
            prev_accum: 0,
            step_size: ADPCM_B_STEP_MIN,
            read_dummy: false,
            eos: false,
            brdy: false,
            zero: false,
        }
    }

    #[inline]
    const fn addr_shift(&self) -> u32 {
        // bit 0 = ROM/RAM, bit 1 = 8-bit/1-bit DRAM
        if (self.ctrl2 & 0x03) != 0 { 5 } else { 2 }
    }

    fn load_start(&mut self) {
        let shift = self.addr_shift();
        self.cur_addr = (self.start as u32) << shift;
        self.low_nibble = false;
        self.cur_byte = 0;
        self.position = 0;
        self.accum = 0;
        self.prev_accum = 0;
        self.step_size = ADPCM_B_STEP_MIN;
        self.eos = false;
        self.zero = false;
    }

    fn write_reg(&mut self, reg: u8, val: u8, ram: Option<&mut [u8]>) {
        match reg {
            0x00 => {
                self.ctrl1 = val;
                if (val & 0x01) != 0 {
                    // Reset
                    self.playing = false;
                    self.accum = 0;
                    self.prev_accum = 0;
                    self.step_size = ADPCM_B_STEP_MIN;
                    self.brdy = false;
                    self.eos = false;
                    self.zero = false;
                } else if (val & 0x80) != 0 {
                    // Start playback
                    self.load_start();
                    self.playing = (val & 0x20) != 0; // External memory playback
                    self.brdy = !self.playing;
                } else if (val & 0x60) == 0x60 {
                    // CPU memory write mode (REC + MEMDATA)
                    self.playing = false;
                    self.load_start();
                    self.brdy = true;
                } else if (val & 0x60) == 0x20 {
                    // CPU memory read mode (MEMDATA)
                    self.playing = false;
                    self.load_start();
                    self.read_dummy = true;
                    self.brdy = true;
                } else {
                    self.playing = false;
                }
            }
            0x01 => self.ctrl2 = val,
            0x02 => self.start = (self.start & 0xFF00) | (val as u16),
            0x03 => self.start = (self.start & 0x00FF) | ((val as u16) << 8),
            0x04 => self.stop = (self.stop & 0xFF00) | (val as u16),
            0x05 => self.stop = (self.stop & 0x00FF) | ((val as u16) << 8),
            0x08 => {
                // CPU -> external RAM write when REC + MEMDATA
                if (self.ctrl1 & 0x60) == 0x60 {
                    if let Some(mem) = ram {
                        if !mem.is_empty() {
                            let idx = (self.cur_addr as usize) % mem.len();
                            mem[idx] = val;
                        }
                    }
                    self.cur_addr = (self.cur_addr + 1) & 0x3_FFFF;
                    let stop_end = (((self.stop as u32) + 1) << self.addr_shift()) - 1;
                    if self.cur_addr > stop_end {
                        self.eos = true;
                    }
                    self.brdy = true;
                }
            }
            0x09 => self.delta_n = (self.delta_n & 0xFF00) | (val as u16),
            0x0A => self.delta_n = (self.delta_n & 0x00FF) | ((val as u16) << 8),
            0x0B => self.level = val,
            0x0C => self.limit = (self.limit & 0xFF00) | (val as u16),
            0x0D => self.limit = (self.limit & 0x00FF) | ((val as u16) << 8),
            _ => {}
        }
    }

    fn read_data(&mut self, ram: Option<&[u8]>) -> u8 {
        if (self.ctrl1 & 0x60) != 0x20 {
            return 0;
        }
        if self.read_dummy {
            self.read_dummy = false;
            return 0;
        }
        let val = ram
            .and_then(|m| {
                if m.is_empty() {
                    None
                } else {
                    Some(m[(self.cur_addr as usize) % m.len()])
                }
            })
            .unwrap_or(0);
        self.cur_addr = (self.cur_addr + 1) & 0x3_FFFF;
        val
    }

    fn decode_nibble(&mut self, nibble: u8) {
        self.prev_accum = self.accum;
        let step = self.step_size;
        let mut delta = step >> 3;
        if (nibble & 1) != 0 {
            delta += step >> 2;
        }
        if (nibble & 2) != 0 {
            delta += step >> 1;
        }
        if (nibble & 4) != 0 {
            delta += step;
        }
        if (nibble & 8) != 0 {
            self.accum = (self.accum - delta).clamp(-32768, 32767);
        } else {
            self.accum = (self.accum + delta).clamp(-32768, 32767);
        }
        self.step_size = ((self.step_size * ADPCM_B_STEP_SCALE[(nibble & 7) as usize]) >> 6)
            .clamp(ADPCM_B_STEP_MIN, ADPCM_B_STEP_MAX);
    }

    fn step_sample(&mut self, ram: Option<&[u8]>) -> (i16, i16) {
        if !self.playing {
            return (0, 0);
        }

        self.position += self.delta_n as u32;
        if self.position >= 0x1_0000 {
            self.position -= 0x1_0000;

            let shift = self.addr_shift();
            let stop_addr = (((self.stop as u32) + 1) << shift).saturating_sub(1);
            let limit_addr = (((self.limit as u32) + 1) << shift).saturating_sub(1);

            let nibble = if !self.low_nibble {
                if self.cur_addr > stop_addr {
                    self.eos = true;
                    if (self.ctrl1 & 0x10) != 0 {
                        // Repeat
                        self.load_start();
                    } else {
                        self.playing = false;
                        return (0, 0);
                    }
                }
                self.cur_byte = ram
                    .and_then(|m| {
                        if m.is_empty() {
                            None
                        } else {
                            Some(m[(self.cur_addr as usize) % m.len()])
                        }
                    })
                    .unwrap_or(0);
                self.low_nibble = true;
                self.cur_byte >> 4
            } else {
                self.cur_addr += 1;
                if self.cur_addr > limit_addr {
                    self.cur_addr = 0;
                }
                self.low_nibble = false;
                self.cur_byte & 0x0F
            };

            self.decode_nibble(nibble);
        }

        // Linear interpolation between previous and current decoded sample
        let pos = self.position as i64;
        let interp = ((self.prev_accum as i64 * (0x1_0000 - pos) + self.accum as i64 * pos) >> 16)
            as i32;
        let scaled = ((interp * (self.level as i32)) >> 9).clamp(i16::MIN as i32, i16::MAX as i32)
            as i16;
        let left = if (self.ctrl2 & 0x80) != 0 { scaled } else { 0 };
        let right = if (self.ctrl2 & 0x40) != 0 { scaled } else { 0 };
        (left, right)
    }
}

// ---------------------------------------------------------------------------
// Yamaha YM2608 (OPNA) top-level chip
// ---------------------------------------------------------------------------

/// Yamaha YM2608 FM Operator Type-NA (OPNA) with SSG, ADPCM-A rhythm, and ADPCM-B sampler.
#[derive(Debug, Clone)]
pub struct Opna {
    addr_latch: [u8; 2],
    regs: [[u8; 256]; 2],
    prescaler: OpnaPrescaler,
    status_timer: u8,
    irq_mask: u8,
    flag_ctrl: u8,
    busy_clocks: u32,
    timer_a_sub: u32,
    timer_b_sub: u32,

    eg_div: u8,
    eg_counter: u32,
    lfo_div: u8,
    lfo_cnt: u8,

    channels: [Channel; 6],
    ch3_fnum: [u16; 3],
    ch3_block: [u8; 3],
    ch3_hi_latch: [u8; 3],
    active_mask: u8,

    ssg: Ssg,
    ssg_clock_acc: u32,

    rhythm_rom: [u8; OPNA_RHYTHM_ROM_SIZE],
    rhythm_rom_loaded: bool,
    rhythm_tl: u8,
    rhythm_div: u8,
    rhythm_ch: [RhythmChannel; 6],

    adpcm_b: AdpcmB,
    #[cfg(feature = "alloc")]
    internal_ram: Option<Box<[u8]>>,

    mix_dc_blocker: DcBlocker,
}

impl Default for Opna {
    fn default() -> Self {
        Self::new()
    }
}

impl FmChip for Opna {
    fn reset(&mut self) {
        Opna::reset(self);
    }

    #[inline]
    fn write_reg(&mut self, port: u8, reg: u8, val: u8) {
        Opna::write_reg(self, port, reg, val);
    }

    #[inline]
    fn next_sample(&mut self) -> (i16, i16) {
        Opna::next_sample(self)
    }
}

impl Opna {
    /// Creates a new YM2608 instance in its power-on reset state (1/6 prescaler, no internal ADPCM-B RAM).
    pub const fn new() -> Self {
        Self {
            addr_latch: [0; 2],
            regs: [[0; 256]; 2],
            prescaler: OpnaPrescaler::Div6,
            status_timer: 0,
            irq_mask: 0x1F,
            flag_ctrl: 0x1C,
            busy_clocks: 0,
            timer_a_sub: 0,
            timer_b_sub: 0,
            eg_div: 0,
            eg_counter: 0,
            lfo_div: 0,
            lfo_cnt: 0,
            channels: [
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
                Channel::new(),
            ],
            ch3_fnum: [0; 3],
            ch3_block: [0; 3],
            ch3_hi_latch: [0; 3],
            active_mask: 0,
            ssg: Ssg::new(),
            ssg_clock_acc: 0,
            rhythm_rom: [0; OPNA_RHYTHM_ROM_SIZE],
            rhythm_rom_loaded: false,
            rhythm_tl: 0x3F,
            rhythm_div: 0,
            rhythm_ch: [
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
            ],
            adpcm_b: AdpcmB::new(),
            #[cfg(feature = "alloc")]
            internal_ram: None,
            mix_dc_blocker: DcBlocker::new(0.9977),
        }
    }

    /// Creates a new YM2608 instance with an allocated 256 KB internal ADPCM-B RAM buffer (`alloc`).
    #[cfg(feature = "alloc")]
    pub fn new_with_ram() -> Self {
        let mut opna = Self::new();
        opna.internal_ram = Some(vec![0u8; OPNA_ADPCM_B_RAM_SIZE].into_boxed_slice());
        opna
    }

    /// Resets the chip to its power-on state while preserving any loaded rhythm ROM and internal RAM allocation.
    pub fn reset(&mut self) {
        let rom = self.rhythm_rom;
        let rom_loaded = self.rhythm_rom_loaded;
        #[cfg(feature = "alloc")]
        let ram = self.internal_ram.take().map(|mut b| {
            b.fill(0);
            b
        });
        *self = Self::new();
        self.rhythm_rom = rom;
        self.rhythm_rom_loaded = rom_loaded;
        #[cfg(feature = "alloc")]
        {
            self.internal_ram = ram;
        }
    }

    /// Loads the 8 KB YM2608 ADPCM-A rhythm ROM (`ym2608_adpcm_rom.bin`).
    pub fn load_rhythm_rom(&mut self, rom: &[u8]) {
        self.rhythm_rom.fill(0);
        let len = rom.len().min(OPNA_RHYTHM_ROM_SIZE);
        self.rhythm_rom[..len].copy_from_slice(&rom[..len]);
        self.rhythm_rom_loaded = len > 0;
    }

    /// Returns `true` if a rhythm ROM has been loaded via [`Self::load_rhythm_rom`].
    #[inline]
    pub const fn has_rhythm_rom(&self) -> bool {
        self.rhythm_rom_loaded
    }

    /// Returns a shared slice of the allocated internal ADPCM-B RAM, if enabled (`alloc`).
    #[cfg(feature = "alloc")]
    #[inline]
    pub fn internal_ram(&self) -> Option<&[u8]> {
        self.internal_ram.as_deref()
    }

    /// Returns a mutable slice of the allocated internal ADPCM-B RAM, if enabled (`alloc`).
    #[cfg(feature = "alloc")]
    #[inline]
    pub fn internal_ram_mut(&mut self) -> Option<&mut [u8]> {
        self.internal_ram.as_deref_mut()
    }

    /// Returns the active clock prescaler (`$2D` / `$2E` / `$2F`).
    #[inline]
    pub const fn prescaler(&self) -> OpnaPrescaler {
        self.prescaler
    }

    /// Returns the master clock divider per native FM sample (`144`, `72`, or `48`).
    #[inline]
    pub const fn fm_clock_divider(&self) -> u32 {
        self.prescaler.fm_clock_divider()
    }

    /// Returns a shared reference to the integrated [`Ssg`] core.
    #[inline]
    pub const fn ssg(&self) -> &Ssg {
        &self.ssg
    }

    /// Returns a mutable reference to the integrated [`Ssg`] core.
    #[inline]
    pub fn ssg_mut(&mut self) -> &mut Ssg {
        &mut self.ssg
    }

    /// Latches the target register address for `port` (`0` or `1`).
    #[inline]
    pub fn write_addr(&mut self, port: u8, addr: u8) {
        let p = (port & 1) as usize;
        self.addr_latch[p] = addr;
        if p == 0 {
            match addr {
                0x2D => self.prescaler = OpnaPrescaler::Div6,
                0x2E => self.prescaler = OpnaPrescaler::Div3,
                0x2F => self.prescaler = OpnaPrescaler::Div2,
                _ => {}
            }
        }
    }

    /// Writes `val` to the latched register on `port` (`0` or `1`) and sets the Busy flag.
    #[inline]
    pub fn write_data(&mut self, port: u8, val: u8) {
        let p = port & 1;
        let r = self.addr_latch[p as usize];
        self.busy_clocks = OPNA_BUSY_CLOCKS;
        self.write_reg(p, r, val);
    }

    /// Writes `val` to register `reg` on `port` (`0` or `1`) using internal RAM (if allocated under `alloc`).
    #[inline]
    pub fn write_reg(&mut self, port: u8, reg: u8, val: u8) {
        #[cfg(feature = "alloc")]
        {
            let mut ram = self.internal_ram.take();
            self.write_reg_inner(port, reg, val, ram.as_deref_mut());
            self.internal_ram = ram;
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.write_reg_inner(port, reg, val, None);
        }
    }

    /// Writes `val` to register `reg` on `port` (`0` or `1`) with an explicit external ADPCM-B RAM buffer (`no_std`).
    #[inline]
    pub fn write_reg_with_ram(&mut self, port: u8, reg: u8, val: u8, ram: &mut [u8]) {
        self.write_reg_inner(port, reg, val, Some(ram));
    }

    /// Reads the YM2608 status register on `port`:
    /// - `port 0`: bit 7 = Busy, bit 1 = Timer B, bit 0 = Timer A
    /// - `port 1`: bit 7 = Busy, bit 4 = ADPCM-B ZERO, bit 3 = BRDY, bit 2 = EOS, bit 1 = Timer B, bit 0 = Timer A
    #[inline]
    pub const fn read_status(&self, port: u8) -> u8 {
        let busy = if self.busy_clocks != 0 { 0x80 } else { 0 };
        if (port & 1) == 0 {
            (self.status_timer & 0x03) | busy
        } else {
            let mut st = self.status_timer & 0x03;
            if self.adpcm_b.eos {
                st |= 0x04;
            }
            if self.adpcm_b.brdy {
                st |= 0x08;
            }
            if self.adpcm_b.zero {
                st |= 0x10;
            }
            (st & !self.flag_ctrl) | busy
        }
    }

    /// Reads the latched register data on `port` (`0`: SSG `$00..$0F` and ID `$FF` = `0x01`; `1`: ADPCM-B `$08`).
    pub fn read_data(&mut self, port: u8) -> u8 {
        #[cfg(feature = "alloc")]
        {
            let ram = self.internal_ram.take();
            let val = self.read_data_inner(port, ram.as_deref());
            self.internal_ram = ram;
            val
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.read_data_inner(port, None)
        }
    }

    /// Reads the latched register data on `port` using an explicit external ADPCM-B RAM slice (`no_std`).
    pub fn read_data_with_ram(&mut self, port: u8, ram: &[u8]) -> u8 {
        self.read_data_inner(port, Some(ram))
    }

    fn read_data_inner(&mut self, port: u8, ram: Option<&[u8]>) -> u8 {
        let p = (port & 1) as usize;
        let addr = self.addr_latch[p];
        if p == 0 {
            if addr <= 0x0F {
                self.ssg.read_reg(addr)
            } else if addr == 0xFF {
                0x01 // YM2608 chip ID
            } else {
                0
            }
        } else if addr == 0x08 {
            self.adpcm_b.read_data(ram)
        } else {
            0
        }
    }

    /// Returns `true` if any unmasked IRQ flag is active.
    #[inline]
    pub const fn irq_active(&self) -> bool {
        let mut flags = self.status_timer & 0x03;
        if self.adpcm_b.eos {
            flags |= 0x04;
        }
        if self.adpcm_b.brdy {
            flags |= 0x08;
        }
        if self.adpcm_b.zero {
            flags |= 0x10;
        }
        (flags & self.irq_mask & !self.flag_ctrl) != 0
    }

    /// Returns a bitmask of currently active FM channels (`bits 0..5`).
    #[inline]
    pub const fn active_mask(&self) -> u8 {
        self.active_mask
    }

    /// Advances Busy counter and Timer A/B by `opna_clocks` master clock cycles.
    ///
    /// Returns `true` if Timer A overflowed with Channel 3 CSM mode enabled.
    #[inline]
    pub fn advance_timers(&mut self, opna_clocks: u32) -> bool {
        if self.busy_clocks != 0 {
            self.busy_clocks = self.busy_clocks.saturating_sub(opna_clocks);
        }

        let ctrl = self.regs[0][0x27];
        if (ctrl & 0x03) == 0 {
            return false;
        }

        let fm_div = self.prescaler.fm_clock_divider();
        let mut csm_trigger = false;

        if (ctrl & 0x01) != 0 {
            let ta = ((self.regs[0][0x24] as u32) << 2) | ((self.regs[0][0x25] & 0x03) as u32);
            let period_clocks = (1024 - ta).max(1) * fm_div;
            self.timer_a_sub = self.timer_a_sub.saturating_add(opna_clocks);
            if self.timer_a_sub >= period_clocks {
                self.timer_a_sub -= period_clocks;
                if self.timer_a_sub >= period_clocks {
                    self.timer_a_sub %= period_clocks;
                }
                if (ctrl & 0x04) != 0 {
                    self.status_timer |= 0x01;
                }
                if ((ctrl >> 6) & 0x03) == 2 {
                    csm_trigger = true;
                }
            }
        }

        if (ctrl & 0x02) != 0 {
            let tb = self.regs[0][0x26] as u32;
            let period_clocks = (256 - tb).max(1) * (fm_div * 16);
            self.timer_b_sub = self.timer_b_sub.saturating_add(opna_clocks);
            if self.timer_b_sub >= period_clocks {
                self.timer_b_sub -= period_clocks;
                if self.timer_b_sub >= period_clocks {
                    self.timer_b_sub %= period_clocks;
                }
                if (ctrl & 0x08) != 0 {
                    self.status_timer |= 0x02;
                }
            }
        }

        csm_trigger
    }

    /// Triggers CSM key-on on Channel 3.
    pub fn trigger_csm(&mut self) {
        let ch = &mut self.channels[2];
        for op in &mut ch.ops {
            op.csm_key_on();
        }
        if ch.is_active() {
            self.active_mask |= 1 << 2;
        }
    }

    /// Renders one native FM sample with split outputs using internal ADPCM-B RAM (if allocated).
    #[inline]
    pub fn render_sample_split(&mut self) -> OpnaSample {
        #[cfg(feature = "alloc")]
        {
            let ram = self.internal_ram.take();
            let sample = self.render_sample_split_inner(ram.as_deref());
            self.internal_ram = ram;
            sample
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.render_sample_split_inner(None)
        }
    }

    /// Renders one native FM sample with split outputs using an explicit external ADPCM-B RAM slice (`no_std`).
    #[inline]
    pub fn render_sample_split_with_ram(&mut self, ram: &[u8]) -> OpnaSample {
        self.render_sample_split_inner(Some(ram))
    }

    /// Advances timers/Busy and renders one native FM sample with split outputs.
    #[inline]
    pub fn next_sample_split(&mut self) -> OpnaSample {
        if self.advance_timers(self.prescaler.fm_clock_divider()) {
            self.trigger_csm();
        }
        self.render_sample_split()
    }

    /// Advances timers/Busy and renders one native FM sample with split outputs using external RAM (`no_std`).
    #[inline]
    pub fn next_sample_split_with_ram(&mut self, ram: &[u8]) -> OpnaSample {
        if self.advance_timers(self.prescaler.fm_clock_divider()) {
            self.trigger_csm();
        }
        self.render_sample_split_with_ram(ram)
    }

    /// Renders one native sample mixed to stereo `(left, right)` with PC-8801FA/MA / PC-9801-86 balance.
    #[inline]
    pub fn render_sample(&mut self) -> (i16, i16) {
        let split = self.render_sample_split();
        self.mix_split_default(split)
    }

    /// Advances timers/Busy and returns one mixed stereo `(left, right)` sample.
    #[inline]
    pub fn next_sample(&mut self) -> (i16, i16) {
        if self.advance_timers(self.prescaler.fm_clock_divider()) {
            self.trigger_csm();
        }
        self.render_sample()
    }

    #[inline]
    fn mix_split_default(&mut self, split: OpnaSample) -> (i16, i16) {
        let ssg_raw = (split.ssg[0] as i32 + split.ssg[1] as i32 + split.ssg[2] as i32) as i16;
        let ssg_ac = self.mix_dc_blocker.process(ssg_raw) as i32;
        let ssg_scaled = (ssg_ac * OPNA_DEFAULT_SSG_GAIN_Q8) >> 8;

        let l = (split.fm.0 as i32 + split.rhythm.0 as i32 + split.adpcm_b.0 as i32 + ssg_scaled)
            .clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        let r = (split.fm.1 as i32 + split.rhythm.1 as i32 + split.adpcm_b.1 as i32 + ssg_scaled)
            .clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        (l, r)
    }

    fn render_sample_split_inner(&mut self, ram: Option<&[u8]>) -> OpnaSample {
        let fm = self.step_fm_sample();
        let ssg = self.step_ssg_for_fm_sample();
        let rhythm = self.step_rhythm_sample();
        let adpcm_b = self.adpcm_b.step_sample(ram);
        OpnaSample {
            fm,
            ssg,
            rhythm,
            adpcm_b,
        }
    }

    #[inline]
    fn step_lfo(&mut self) -> bool {
        let reg22 = self.regs[0][0x22];
        if (reg22 & 0x08) == 0 {
            let changed = self.lfo_cnt != 0;
            self.lfo_cnt = 0;
            self.lfo_div = 0;
            return changed;
        }
        let target = LFO_CYCLES[(reg22 & 0x07) as usize];
        self.lfo_div += 1;
        if self.lfo_div >= target {
            self.lfo_div = 0;
            self.lfo_cnt = (self.lfo_cnt + 1) & 0x7F;
            return true;
        }
        false
    }

    #[inline]
    const fn lfo_am(&self) -> u16 {
        if (self.lfo_cnt & 0x40) != 0 {
            ((self.lfo_cnt & 0x3F) as u16) << 1
        } else {
            (((self.lfo_cnt ^ 0x3F) & 0x3F) as u16) << 1
        }
    }

    fn step_fm_sample(&mut self) -> (i16, i16) {
        let lfo_changed = self.step_lfo();

        self.eg_div += 1;
        let run_eg = if self.eg_div >= 3 {
            self.eg_div = 0;
            self.eg_counter = self.eg_counter.wrapping_add(1);
            true
        } else {
            false
        };

        if self.active_mask == 0 {
            return (0, 0);
        }

        let lfo_am = self.lfo_am();
        let lfo_cnt = self.lfo_cnt;
        let mut left_acc: i32 = 0;
        let mut right_acc: i32 = 0;
        let mut new_active: u8 = 0;

        for ch_idx in 0..6 {
            if (self.active_mask & (1 << ch_idx)) == 0 {
                continue;
            }
            if lfo_changed && self.channels[ch_idx].pms != 0 {
                if ch_idx == 2 && self.ch3_special_mode() {
                    self.update_ch3_pitches();
                } else {
                    self.channels[ch_idx].update_all_ops_pitch(lfo_cnt);
                }
            }
            let ch = &mut self.channels[ch_idx];
            if run_eg {
                ch.step_eg(self.eg_counter);
            }
            let (l, r) = ch.eval(lfo_am);
            left_acc += l;
            right_acc += r;
            if ch.is_active() {
                new_active |= 1 << ch_idx;
            }
        }
        self.active_mask = new_active;

        (
            left_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16,
            right_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16,
        )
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

    #[inline]
    fn step_rhythm_sample(&mut self) -> (i16, i16) {
        if !self.rhythm_rom_loaded {
            return (0, 0);
        }
        // ADPCM-A clocks at FM_rate / 3 (~18.5 kHz @ 7.9872 MHz)
        self.rhythm_div += 1;
        let advance = if self.rhythm_div >= 3 {
            self.rhythm_div = 0;
            true
        } else {
            false
        };

        let mut l_acc = 0i32;
        let mut r_acc = 0i32;
        for ch in &mut self.rhythm_ch {
            if advance {
                ch.step(&self.rhythm_rom);
            }
            let (l, r) = ch.output(self.rhythm_tl);
            l_acc += l;
            r_acc += r;
        }
        (
            l_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16,
            r_acc.clamp(i16::MIN as i32, i16::MAX as i32) as i16,
        )
    }

    #[inline]
    const fn ch3_special_mode(&self) -> bool {
        (self.regs[0][0x27] & 0xC0) != 0
    }

    fn update_ch3_pitches(&mut self) {
        let lfo_cnt = self.lfo_cnt;
        if self.ch3_special_mode() {
            let ch = &mut self.channels[2];
            let pms = ch.pms;
            ch.ops[0].update_phase_inc(self.ch3_block[1], self.ch3_fnum[1], pms, lfo_cnt);
            ch.ops[1].update_phase_inc(self.ch3_block[0], self.ch3_fnum[0], pms, lfo_cnt);
            ch.ops[2].update_phase_inc(self.ch3_block[2], self.ch3_fnum[2], pms, lfo_cnt);
            ch.ops[3].update_phase_inc(ch.block, ch.fnum, pms, lfo_cnt);
        } else {
            self.channels[2].update_all_ops_pitch(lfo_cnt);
        }
    }

    fn update_op_pitch(&mut self, ch_idx: usize, slot: usize) {
        let lfo_cnt = self.lfo_cnt;
        if ch_idx == 2 && self.ch3_special_mode() {
            let (block, fnum) = match slot {
                0 => (self.ch3_block[1], self.ch3_fnum[1]),
                1 => (self.ch3_block[0], self.ch3_fnum[0]),
                2 => (self.ch3_block[2], self.ch3_fnum[2]),
                _ => (self.channels[2].block, self.channels[2].fnum),
            };
            let pms = self.channels[2].pms;
            self.channels[2].ops[slot].update_phase_inc(block, fnum, pms, lfo_cnt);
        } else {
            let ch = &mut self.channels[ch_idx];
            ch.ops[slot].update_phase_inc(ch.block, ch.fnum, ch.pms, lfo_cnt);
        }
    }

    fn write_reg_inner(&mut self, port: u8, reg: u8, val: u8, ram: Option<&mut [u8]>) {
        let p = (port & 1) as usize;
        self.regs[p][reg as usize] = val;

        if p == 0 {
            match reg {
                0x00..=0x0F => {
                    self.ssg.write_reg(reg, val);
                    return;
                }
                0x10 => {
                    let dump = (val & 0x80) != 0;
                    for (i, ch) in self.rhythm_ch.iter_mut().enumerate() {
                        if (val & (1 << i)) != 0 {
                            if dump {
                                ch.dump();
                            } else {
                                let (start, end) = RHYTHM_ROM_RANGES[i];
                                ch.key_on(start, end);
                            }
                        }
                    }
                    return;
                }
                0x11 => {
                    self.rhythm_tl = val & 0x3F;
                    return;
                }
                0x18..=0x1D => {
                    let idx = (reg - 0x18) as usize;
                    self.rhythm_ch[idx].pan = (val >> 6) & 0x03;
                    self.rhythm_ch[idx].level = val & 0x1F;
                    return;
                }
                0x22 => {
                    if (val & 0x08) == 0 {
                        self.lfo_cnt = 0;
                        self.lfo_div = 0;
                    }
                    return;
                }
                0x27 => {
                    if (val & 0x10) != 0 {
                        self.status_timer &= !0x01;
                    }
                    if (val & 0x20) != 0 {
                        self.status_timer &= !0x02;
                    }
                    self.update_ch3_pitches();
                    return;
                }
                0x28 => {
                    let raw_ch = val & 0x07;
                    let ch_idx = match raw_ch {
                        0..=2 => raw_ch as usize,
                        4..=6 => (raw_ch - 1) as usize, // 4->3, 5->4, 6->5
                        _ => return,
                    };
                    let ch = &mut self.channels[ch_idx];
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
                    return;
                }
                0x29 => {
                    self.irq_mask = val & 0x1F;
                    return;
                }
                0x2D => {
                    self.prescaler = OpnaPrescaler::Div6;
                    return;
                }
                0x2E => {
                    self.prescaler = OpnaPrescaler::Div3;
                    return;
                }
                0x2F => {
                    self.prescaler = OpnaPrescaler::Div2;
                    return;
                }
                _ => {}
            }
        } else {
            match reg {
                0x00..=0x0D => {
                    self.adpcm_b.write_reg(reg, val, ram);
                    return;
                }
                0x10 => {
                    if (val & 0x80) != 0 {
                        self.status_timer = 0;
                        self.adpcm_b.eos = false;
                        self.adpcm_b.brdy = false;
                        self.adpcm_b.zero = false;
                    } else {
                        self.flag_ctrl = val & 0x1F;
                    }
                    return;
                }
                _ => {}
            }
        }

        // Common FM channel/operator registers (port 0 -> ch 0..2, port 1 -> ch 3..5)
        let ch_base = p * 3;
        match reg {
            0x30..=0x3F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let ch_idx = ch_base + c;
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_idx].ops[slot];
                op.dt1 = (val >> 4) & 0x07;
                op.mul = val & 0x0F;
                self.update_op_pitch(ch_idx, slot);
            }
            0x40..=0x4F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_base + c].ops[slot].tl = val & 0x7F;
            }
            0x50..=0x5F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_base + c].ops[slot];
                op.ks = (val >> 6) & 0x03;
                op.ar = val & 0x1F;
            }
            0x60..=0x6F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_base + c].ops[slot];
                op.am_en = (val & 0x80) != 0;
                op.dr = val & 0x1F;
            }
            0x70..=0x7F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_base + c].ops[slot].sr = val & 0x1F;
            }
            0x80..=0x8F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                let op = &mut self.channels[ch_base + c].ops[slot];
                let sl = (val >> 4) & 0x0F;
                op.sl = if sl == 15 { 0x3E0 } else { (sl as u16) << 5 };
                op.rr = val & 0x0F;
            }
            0x90..=0x9F => {
                let c = (reg & 0x03) as usize;
                if c >= 3 {
                    return;
                }
                let slot = ((reg >> 2) & 0x03) as usize;
                self.channels[ch_base + c].ops[slot].ssg_eg = val & 0x0F;
            }
            0xA0..=0xA2 => {
                let c = (reg & 0x03) as usize;
                let ch_idx = ch_base + c;
                let hi = self.channels[ch_idx].fnum_hi_latch;
                self.channels[ch_idx].block = (hi >> 3) & 0x07;
                self.channels[ch_idx].fnum = (((hi & 0x07) as u16) << 8) | (val as u16);
                if ch_idx == 2 {
                    self.update_ch3_pitches();
                } else {
                    let lfo_cnt = self.lfo_cnt;
                    self.channels[ch_idx].update_all_ops_pitch(lfo_cnt);
                }
            }
            0xA4..=0xA6 => {
                let c = (reg & 0x03) as usize;
                self.channels[ch_base + c].fnum_hi_latch = val & 0x3F;
            }
            0xA8..=0xAA if p == 0 => {
                let idx = (reg & 0x03) as usize;
                let hi = self.ch3_hi_latch[idx];
                self.ch3_block[idx] = (hi >> 3) & 0x07;
                self.ch3_fnum[idx] = (((hi & 0x07) as u16) << 8) | (val as u16);
                if self.ch3_special_mode() {
                    self.update_ch3_pitches();
                }
            }
            0xAC..=0xAE if p == 0 => {
                let idx = (reg & 0x03) as usize;
                self.ch3_hi_latch[idx] = val & 0x3F;
            }
            0xB0..=0xB2 => {
                let c = (reg & 0x03) as usize;
                let ch = &mut self.channels[ch_base + c];
                ch.fb = (val >> 3) & 0x07;
                ch.con = val & 0x07;
            }
            0xB4..=0xB6 => {
                let c = (reg & 0x03) as usize;
                let ch_idx = ch_base + c;
                let ch = &mut self.channels[ch_idx];
                ch.pan = (val >> 6) & 0x03;
                ch.ams = (val >> 4) & 0x03;
                ch.pms = val & 0x07;
                if ch_idx == 2 {
                    self.update_ch3_pitches();
                } else {
                    let lfo_cnt = self.lfo_cnt;
                    self.channels[ch_idx].update_all_ops_pitch(lfo_cnt);
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chip_id_and_dual_port_6ch_panning_work() {
        let mut opna = Opna::new();
        opna.write_addr(0, 0xFF);
        assert_eq!(opna.read_data(0), 0x01, "YM2608 ID must be 0x01");

        // Program Ch 4 (port 1, ch 0 -> internal ch 3), Left-only pan, CON=7
        opna.write_reg(1, 0xB0, 0x07);
        opna.write_reg(1, 0xB4, 0x80); // Left only
        opna.write_reg(1, 0xA4, 0x24);
        opna.write_reg(1, 0xA0, 0x10);
        opna.write_reg(1, 0x30, 0x01);
        opna.write_reg(1, 0x40, 0x00);
        opna.write_reg(1, 0x50, 0x1F);
        opna.write_reg(0, 0x28, 0x14); // Key-on S1 on Ch 4 (raw ch = 4)

        let mut any_left = false;
        for _ in 0..64 {
            let fm = opna.next_sample_split().fm;
            if fm.0 != 0 {
                any_left = true;
            }
            assert_eq!(fm.1, 0, "right channel must be silent");
        }
        assert!(any_left);
    }

    #[test]
    fn rhythm_adpcm_a_plays_loaded_rom_with_panning() {
        let mut opna = Opna::new();
        let mut rom = [0u8; OPNA_RHYTHM_ROM_SIZE];
        // Fill BD range (0x0000..=0x01BF) with alternating high-step nibbles
        for b in &mut rom[0..=0x01BF] {
            *b = 0x7F;
        }
        opna.load_rhythm_rom(&rom);
        assert!(opna.has_rhythm_rom());

        opna.write_reg(0, 0x11, 0x3F); // Max total level
        opna.write_reg(0, 0x18, 0x40 | 0x1F); // BD: Right-only, max ch level
        opna.write_reg(0, 0x10, 0x01); // Key-on BD

        let mut any_right = false;
        for _ in 0..32 {
            let r = opna.next_sample_split().rhythm;
            assert_eq!(r.0, 0, "BD panned right-only must keep left silent");
            if r.1 != 0 {
                any_right = true;
            }
        }
        assert!(any_right, "BD rhythm channel must produce non-zero audio");
    }

    #[test]
    fn adpcm_b_cpu_write_and_playback_work_with_external_ram() {
        let mut opna = Opna::new();
        let mut ram = [0u8; 1024];

        // Configure 1-bit DRAM (shift = 2 -> 4-byte units), write 32 bytes at start=0
        opna.write_reg_with_ram(1, 0x01, 0xC0, &mut ram); // L+R, 1-bit DRAM
        opna.write_reg_with_ram(1, 0x02, 0x00, &mut ram);
        opna.write_reg_with_ram(1, 0x03, 0x00, &mut ram);
        opna.write_reg_with_ram(1, 0x04, 0x07, &mut ram); // stop = 7 -> 32 bytes
        opna.write_reg_with_ram(1, 0x05, 0x00, &mut ram);
        opna.write_reg_with_ram(1, 0x00, 0x60, &mut ram); // REC + MEMDATA
        for _ in 0..32 {
            opna.write_reg_with_ram(1, 0x08, 0x77, &mut ram);
        }
        assert_eq!(ram[0], 0x77);
        assert_eq!(ram[31], 0x77);

        // Play back from external RAM
        opna.write_reg_with_ram(1, 0x09, 0x00, &mut ram);
        opna.write_reg_with_ram(1, 0x0A, 0x80, &mut ram); // Delta-N = 0x8000 (half rate)
        opna.write_reg_with_ram(1, 0x0B, 0xFF, &mut ram); // Max volume
        opna.write_reg_with_ram(1, 0x00, 0xA0, &mut ram); // START + MEMDATA

        let mut peak = 0i16;
        for _ in 0..64 {
            let s = opna.next_sample_split_with_ram(&ram).adpcm_b;
            assert_eq!(s.0, s.1);
            peak = peak.max(s.0.abs());
        }
        assert!(peak > 100, "ADPCM-B playback produced silence (peak={peak})");
    }

    #[test]
    fn opna_ssg_a4_matches_7987200hz_clock() {
        let mut opna = Opna::new();
        // PC-8801FA/MA (7.9872 MHz, Div6): f = 7_987_200 / (64 * 284) = ~439.4 Hz
        opna.write_reg(0, 0x00, (284u16 & 0xFF) as u8);
        opna.write_reg(0, 0x01, (284u16 >> 8) as u8);
        opna.write_reg(0, 0x07, 0x3E);
        opna.write_reg(0, 0x08, 0x0F);

        let mut prev_hi = false;
        let mut cycles = 0usize;
        for i in 0..OPNA_SAMPLE_RATE_PC88 {
            let hi = opna.next_sample_split().ssg[0] > 2048;
            if i > 0 && !prev_hi && hi {
                cycles += 1;
            }
            prev_hi = hi;
        }
        assert!((437..=442).contains(&cycles), "expected ~439 Hz, got {cycles} Hz");
    }
}
