//! Example S98 / VGM / VGZ player using `fmpack` (YM2203 OPN, YM2151 OPM, YM2149 SSG).
//!
//! Demonstrates:
//! - Driving `Opn`, `Opm`, and `Ssg` from register-dump logs (S98v1/v3 and VGM/VGZ)
//! - Board-level analog filtering (`DcBlocker`, `OnePoleLpf`) and mixing (`StereoMixer`)
//! - Zero-drift clock stepping (`ClockDivider`) and real-time audio via `cpal` or WAV export
//!
//! Usage:
//!   cargo run --release --example player -- <file.s98|file.vgm|file.vgz> [options]
//!
//! Options:
//!   --wav <path>         Render to a 16-bit stereo WAV file instead of real-time playback
//!   --rate <hz>          Output sample rate (default: 48000 for WAV, device rate for playback)
//!   --ssg-gain <f32>     SSG gain multiplier (default: 2.5, PC-8801/PC-9801 balance)
//!   --rhythm-rom <path>  Path to 8 KB YM2608 rhythm ROM (auto-loads ./ym2608_adpcm_rom.bin)
//!   --loops <n>          Number of loops after the first pass (default: 1, 0 = play once)
//!   --max-sec <sec>      Optional hard cap in seconds (default: unlimited)
//!   --fade <sec>         Fade-out duration in seconds at end (default: 3.0)

use std::env;
use std::fs::{self, File};
use std::io::{BufWriter, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use flate2::read::GzDecoder;

use fmpack::opm::{Opm, OPM_CLOCK_DIVIDER};
use fmpack::opn::{Opn, OPN_DEFAULT_SSG_GAIN_Q8};
use fmpack::opna::Opna;
use fmpack::ssg::Ssg;
use fmpack::util::clock::ClockDivider;
use fmpack::util::filter::{DcBlocker, OnePoleLpf};
use fmpack::util::mixer::{gain_from_f32, StereoMixer, GAIN_UNITY};
use fmpack::util::resampler::RationalResampler;

// ---------------------------------------------------------------------------
// Chip instances wrapped with exact rational resampling to host output rate
// ---------------------------------------------------------------------------

struct OpnInstance {
    chip: Opn,
    clock_hz: u32,
    resampler: RationalResampler,
    last_fm_div: u32,
    ssg_gain_q8: i32,
    dc_blocker: [DcBlocker; 3],
    ssg_lpf: [OnePoleLpf; 3],
}

impl OpnInstance {
    fn new(clock_hz: u32, out_rate: u32, ssg_gain_q8: i32) -> Self {
        let chip = Opn::new();
        let fm_div = chip.fm_clock_divider();
        let native_rate = (clock_hz as f32) / (fm_div as f32);
        Self {
            chip,
            clock_hz,
            resampler: RationalResampler::new(clock_hz, fm_div * out_rate),
            last_fm_div: fm_div,
            ssg_gain_q8,
            dc_blocker: [
                DcBlocker::from_cutoff(20.0, native_rate),
                DcBlocker::from_cutoff(20.0, native_rate),
                DcBlocker::from_cutoff(20.0, native_rate),
            ],
            ssg_lpf: [
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
            ],
        }
    }

    fn write_reg(&mut self, reg: u8, val: u8, out_rate: u32) {
        self.chip.write_reg(reg, val);
        let fm_div = self.chip.fm_clock_divider();
        if fm_div != self.last_fm_div {
            self.last_fm_div = fm_div;
            self.resampler = RationalResampler::new(self.clock_hz, fm_div * out_rate);
        }
    }

    fn next_out_sample(&mut self) -> (i16, i16) {
        let mut frame = [(0i16, 0i16); 1];
        let chip = &mut self.chip;
        let dc_blocker = &mut self.dc_blocker;
        let ssg_lpf = &mut self.ssg_lpf;
        let ssg_gain_q8 = self.ssg_gain_q8;
        self.resampler.fill_stereo(
            || {
                let split = chip.next_sample_split();
                let mut mix = StereoMixer::new();
                mix.add_mono(split.fm, GAIN_UNITY);
                for ch in 0..3 {
                    let ac = dc_blocker[ch].process(split.ssg[ch]);
                    let filt = ssg_lpf[ch].process(ac);
                    mix.add_mono(filt, ssg_gain_q8);
                }
                Some(mix.finish())
            },
            &mut frame,
        );
        frame[0]
    }
}

struct OpmInstance {
    chip: Opm,
    resampler: RationalResampler,
}

impl OpmInstance {
    fn new(clock_hz: u32, out_rate: u32) -> Self {
        Self {
            chip: Opm::new(),
            resampler: RationalResampler::new(clock_hz, OPM_CLOCK_DIVIDER * out_rate),
        }
    }

    fn write_reg(&mut self, reg: u8, val: u8) {
        self.chip.write_reg(reg, val);
    }

    fn next_out_sample(&mut self) -> (i16, i16) {
        let mut frame = [(0i16, 0i16); 1];
        let chip = &mut self.chip;
        self.resampler.fill_stereo(|| Some(chip.next_sample()), &mut frame);
        frame[0]
    }
}

struct SsgInstance {
    chip: Ssg,
    tick_div: ClockDivider,
    ssg_gain_q8: i32,
    dc_blocker: [DcBlocker; 3],
    current: (i16, i16),
}

impl SsgInstance {
    fn new(clock_hz: u32, out_rate: u32, ssg_gain_q8: i32) -> Self {
        // YM2149 internal half-period divider is clock / 8 (exact rational ratio)
        Self {
            chip: Ssg::new(),
            tick_div: ClockDivider::new(clock_hz as u64, 8 * (out_rate as u64)),
            ssg_gain_q8,
            dc_blocker: [
                DcBlocker::from_cutoff(20.0, out_rate as f32),
                DcBlocker::from_cutoff(20.0, out_rate as f32),
                DcBlocker::from_cutoff(20.0, out_rate as f32),
            ],
            current: (0, 0),
        }
    }

    fn write_reg(&mut self, reg: u8, val: u8) {
        self.chip.write_reg(reg, val);
    }

    fn next_out_sample(&mut self) -> (i16, i16) {
        let ticks = self.tick_div.advance(1);
        if ticks > 0 {
            let mut acc = [0i32; 3];
            for _ in 0..ticks {
                let out = self.chip.next_tick();
                acc[0] += out[0] as i32;
                acc[1] += out[1] as i32;
                acc[2] += out[2] as i32;
            }
            let t = ticks as i32;
            let mut mix = StereoMixer::new();
            for (ch, &sum) in acc.iter().enumerate() {
                let ac = self.dc_blocker[ch].process((sum / t) as i16);
                mix.add_mono(ac, self.ssg_gain_q8);
            }
            self.current = mix.finish();
        }
        self.current
    }
}

struct OpnaInstance {
    chip: Opna,
    clock_hz: u32,
    resampler: RationalResampler,
    last_fm_div: u32,
    ssg_gain_q8: i32,
    dc_blocker: [DcBlocker; 3],
    ssg_lpf: [OnePoleLpf; 3],
}

impl OpnaInstance {
    fn new(clock_hz: u32, out_rate: u32, ssg_gain_q8: i32, rhythm_rom: Option<&[u8]>) -> Self {
        let mut chip = Opna::new_with_ram();
        if let Some(rom) = rhythm_rom {
            chip.load_rhythm_rom(rom);
        }
        let fm_div = chip.fm_clock_divider();
        let native_rate = (clock_hz as f32) / (fm_div as f32);
        Self {
            chip,
            clock_hz,
            resampler: RationalResampler::new(clock_hz, fm_div * out_rate),
            last_fm_div: fm_div,
            ssg_gain_q8,
            dc_blocker: [
                DcBlocker::from_cutoff(20.0, native_rate),
                DcBlocker::from_cutoff(20.0, native_rate),
                DcBlocker::from_cutoff(20.0, native_rate),
            ],
            ssg_lpf: [
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
                OnePoleLpf::from_cutoff(12_000.0, native_rate),
            ],
        }
    }

    fn write_reg(&mut self, port: u8, reg: u8, val: u8, out_rate: u32) {
        self.chip.write_reg(port, reg, val);
        let fm_div = self.chip.fm_clock_divider();
        if fm_div != self.last_fm_div {
            self.last_fm_div = fm_div;
            self.resampler = RationalResampler::new(self.clock_hz, fm_div * out_rate);
        }
    }

    fn load_adpcm_b_data(&mut self, start_addr: usize, payload: &[u8]) {
        if let Some(ram) = self.chip.internal_ram_mut() {
            for (i, &b) in payload.iter().enumerate() {
                let idx = (start_addr + i) % ram.len();
                ram[idx] = b;
            }
        }
    }

    fn next_out_sample(&mut self) -> (i16, i16) {
        let mut frame = [(0i16, 0i16); 1];
        let chip = &mut self.chip;
        let dc_blocker = &mut self.dc_blocker;
        let ssg_lpf = &mut self.ssg_lpf;
        let ssg_gain_q8 = self.ssg_gain_q8;
        self.resampler.fill_stereo(
            || {
                let split = chip.next_sample_split();
                let mut mix = StereoMixer::new();
                mix.add_stereo(split.fm, GAIN_UNITY);
                mix.add_stereo(split.rhythm, GAIN_UNITY);
                mix.add_stereo(split.adpcm_b, GAIN_UNITY);
                for ch in 0..3 {
                    let ac = dc_blocker[ch].process(split.ssg[ch]);
                    let filt = ssg_lpf[ch].process(ac);
                    mix.add_mono(filt, ssg_gain_q8);
                }
                Some(mix.finish())
            },
            &mut frame,
        );
        frame[0]
    }
}

enum SoundDevice {
    Opn(Box<OpnInstance>),
    Opna(Box<OpnaInstance>),
    Opm(Box<OpmInstance>),
    Ssg(Box<SsgInstance>),
    Unsupported,
}

impl SoundDevice {
    fn write(&mut self, port: u8, reg: u8, val: u8, out_rate: u32) {
        match self {
            Self::Opn(opn) if port == 0 => opn.write_reg(reg, val, out_rate),
            Self::Opna(opna) => opna.write_reg(port, reg, val, out_rate),
            Self::Opm(opm) if port == 0 => opm.write_reg(reg, val),
            Self::Ssg(ssg) if port == 0 => ssg.write_reg(reg, val),
            _ => {}
        }
    }

    fn next_out_sample(&mut self) -> (i16, i16) {
        match self {
            Self::Opn(opn) => opn.next_out_sample(),
            Self::Opna(opna) => opna.next_out_sample(),
            Self::Opm(opm) => opm.next_out_sample(),
            Self::Ssg(ssg) => ssg.next_out_sample(),
            Self::Unsupported => (0, 0),
        }
    }
}

// ---------------------------------------------------------------------------
// Unified S98 / VGM sequencer
// ---------------------------------------------------------------------------

enum FormatState {
    S98 {
        data: Vec<u8>,
        pos: usize,
        loop_offset: Option<usize>,
        sync_num: u64,
        sync_den: u64,
        sync_acc: u64,
        wait_syncs: u64,
    },
    Vgm {
        data: Vec<u8>,
        pos: usize,
        loop_offset: Option<usize>,
        opn_dev: Option<usize>,
        opna_dev: Option<usize>,
        opm_dev: Option<usize>,
        ssg_dev: Option<usize>,
        vgm_div: ClockDivider,
        wait_vgm_samples: u64,
    },
}

struct Player {
    devices: Vec<SoundDevice>,
    format: FormatState,
    out_rate: u32,
    loops_remaining: u32,
    max_samples: Option<u64>,
    fade_samples: u64,
    rendered_samples: u64,
    fading_start: Option<u64>,
    finished: bool,
}

fn read_u16_le(data: &[u8], off: usize) -> u16 {
    if off + 2 <= data.len() {
        u16::from_le_bytes([data[off], data[off + 1]])
    } else {
        0
    }
}

fn read_u32_le(data: &[u8], off: usize) -> u32 {
    if off + 4 <= data.len() {
        u32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
    } else {
        0
    }
}

impl Player {
    fn from_bytes(
        raw: &[u8],
        out_rate: u32,
        ssg_gain_q8: i32,
        rhythm_rom: Option<&[u8]>,
        loops: u32,
        max_sec: Option<f64>,
        fade_sec: f64,
    ) -> Result<Self, String> {
        let data = if raw.len() >= 2 && raw[0] == 0x1F && raw[1] == 0x8B {
            let mut dec = GzDecoder::new(raw);
            let mut out = Vec::new();
            dec.read_to_end(&mut out)
                .map_err(|e| format!("gzip decompression failed: {e}"))?;
            out
        } else {
            raw.to_vec()
        };

        if data.len() < 4 {
            return Err("file too short".into());
        }
        if &data[0..3] == b"S98" {
            Self::parse_s98(data, out_rate, ssg_gain_q8, rhythm_rom, loops, max_sec, fade_sec)
        } else if &data[0..4] == b"Vgm " {
            Self::parse_vgm(data, out_rate, ssg_gain_q8, rhythm_rom, loops, max_sec, fade_sec)
        } else {
            Err("unsupported format (expected S98 or VGM/VGZ)".into())
        }
    }

    fn parse_s98(
        data: Vec<u8>,
        out_rate: u32,
        ssg_gain_q8: i32,
        rhythm_rom: Option<&[u8]>,
        loops: u32,
        max_sec: Option<f64>,
        fade_sec: f64,
    ) -> Result<Self, String> {
        if data.len() < 0x20 {
            return Err("S98 header truncated".into());
        }
        let ver = data[3];
        if ver != b'1' && ver != b'3' {
            return Err(format!("unsupported S98 version '{}'", ver as char));
        }

        let mut sync_num = read_u32_le(&data, 0x04) as u64;
        if sync_num == 0 {
            sync_num = 10;
        }
        let mut sync_den = read_u32_le(&data, 0x08) as u64;
        if sync_den == 0 {
            sync_den = 1000;
        }
        let dump_offset = read_u32_le(&data, 0x14) as usize;
        let loop_raw = read_u32_le(&data, 0x18) as usize;
        let loop_offset = if loop_raw != 0 && loop_raw < data.len() {
            Some(loop_raw)
        } else {
            None
        };
        let device_count = if ver == b'3' {
            read_u32_le(&data, 0x1C) as usize
        } else {
            0
        };

        let mut devices = Vec::new();
        if device_count == 0 {
            // S98 default: YM2608 (OPNA) @ 7.9872 MHz
            eprintln!("S98v{}: default YM2608 (OPNA) @ 7987200 Hz", ver as char);
            devices.push(SoundDevice::Opna(Box::new(OpnaInstance::new(
                7_987_200,
                out_rate,
                ssg_gain_q8,
                rhythm_rom,
            ))));
        } else {
            for i in 0..device_count {
                let base = 0x20 + i * 16;
                if base + 16 > data.len() {
                    break;
                }
                let dev_type = read_u32_le(&data, base);
                let clock = read_u32_le(&data, base + 4);
                match dev_type {
                    1 => {
                        let clk = if clock == 0 { 1_996_800 } else { clock };
                        eprintln!("S98 dev {i}: YM2149 (SSG) @ {clk} Hz");
                        devices.push(SoundDevice::Ssg(Box::new(SsgInstance::new(
                            clk,
                            out_rate,
                            ssg_gain_q8,
                        ))));
                    }
                    2 => {
                        let clk = if clock == 0 { 3_993_600 } else { clock };
                        eprintln!("S98 dev {i}: YM2203 (OPN) @ {clk} Hz");
                        devices.push(SoundDevice::Opn(Box::new(OpnInstance::new(
                            clk,
                            out_rate,
                            ssg_gain_q8,
                        ))));
                    }
                    4 => {
                        let clk = if clock == 0 { 7_987_200 } else { clock };
                        eprintln!("S98 dev {i}: YM2608 (OPNA) @ {clk} Hz");
                        devices.push(SoundDevice::Opna(Box::new(OpnaInstance::new(
                            clk,
                            out_rate,
                            ssg_gain_q8,
                            rhythm_rom,
                        ))));
                    }
                    5 => {
                        let clk = if clock == 0 { 4_000_000 } else { clock };
                        eprintln!("S98 dev {i}: YM2151 (OPM) @ {clk} Hz");
                        devices.push(SoundDevice::Opm(Box::new(OpmInstance::new(clk, out_rate))));
                    }
                    other => {
                        eprintln!("S98 dev {i}: unsupported type {other} (ignored)");
                        devices.push(SoundDevice::Unsupported);
                    }
                }
            }
        }

        if dump_offset >= data.len() {
            return Err("S98 dump offset out of bounds".into());
        }

        Ok(Self {
            devices,
            format: FormatState::S98 {
                data,
                pos: dump_offset,
                loop_offset,
                sync_num,
                sync_den,
                sync_acc: 0,
                wait_syncs: 0,
            },
            out_rate,
            loops_remaining: loops,
            max_samples: max_sec.map(|s| (s * out_rate as f64) as u64),
            fade_samples: (fade_sec * out_rate as f64) as u64,
            rendered_samples: 0,
            fading_start: None,
            finished: false,
        })
    }

    fn parse_vgm(
        data: Vec<u8>,
        out_rate: u32,
        ssg_gain_q8: i32,
        rhythm_rom: Option<&[u8]>,
        loops: u32,
        max_sec: Option<f64>,
        fade_sec: f64,
    ) -> Result<Self, String> {
        if data.len() < 0x40 {
            return Err("VGM header truncated".into());
        }
        let version = read_u32_le(&data, 0x08);
        let loop_rel = read_u32_le(&data, 0x1C) as usize;
        let loop_offset = if loop_rel != 0 && 0x1C + loop_rel < data.len() {
            Some(0x1C + loop_rel)
        } else {
            None
        };
        let data_offset = if version >= 0x150 {
            let rel = read_u32_le(&data, 0x34) as usize;
            if rel == 0 { 0x40 } else { 0x34 + rel }
        } else {
            0x40
        };
        if data_offset >= data.len() {
            return Err("VGM data offset out of bounds".into());
        }

        let mut devices = Vec::new();
        let mut opm_dev = None;
        let mut opn_dev = None;
        let mut opna_dev = None;
        let mut ssg_dev = None;

        let opm_clk = read_u32_le(&data, 0x30) & 0x3FFF_FFFF;
        if opm_clk != 0 {
            eprintln!("VGM: YM2151 (OPM) @ {opm_clk} Hz");
            opm_dev = Some(devices.len());
            devices.push(SoundDevice::Opm(Box::new(OpmInstance::new(opm_clk, out_rate))));
        }

        if version >= 0x151 && data_offset >= 0x48 {
            let opn_clk = read_u32_le(&data, 0x44) & 0x3FFF_FFFF;
            if opn_clk != 0 {
                eprintln!("VGM: YM2203 (OPN) @ {opn_clk} Hz");
                opn_dev = Some(devices.len());
                devices.push(SoundDevice::Opn(Box::new(OpnInstance::new(
                    opn_clk,
                    out_rate,
                    ssg_gain_q8,
                ))));
            }
        }

        if version >= 0x151 && data_offset >= 0x4C {
            let opna_clk = read_u32_le(&data, 0x48) & 0x3FFF_FFFF;
            if opna_clk != 0 {
                eprintln!("VGM: YM2608 (OPNA) @ {opna_clk} Hz");
                opna_dev = Some(devices.len());
                devices.push(SoundDevice::Opna(Box::new(OpnaInstance::new(
                    opna_clk,
                    out_rate,
                    ssg_gain_q8,
                    rhythm_rom,
                ))));
            }
        }

        if version >= 0x151 && data_offset >= 0x78 {
            let ssg_clk = read_u32_le(&data, 0x74) & 0x3FFF_FFFF;
            if ssg_clk != 0 {
                eprintln!("VGM: AY8910 / YM2149 (SSG) @ {ssg_clk} Hz");
                ssg_dev = Some(devices.len());
                devices.push(SoundDevice::Ssg(Box::new(SsgInstance::new(
                    ssg_clk,
                    out_rate,
                    ssg_gain_q8,
                ))));
            }
        }

        if devices.is_empty() {
            return Err("VGM contains no supported chips (YM2203 / YM2608 / YM2151 / AY8910)".into());
        }

        Ok(Self {
            devices,
            format: FormatState::Vgm {
                data,
                pos: data_offset,
                loop_offset,
                opn_dev,
                opna_dev,
                opm_dev,
                ssg_dev,
                vgm_div: ClockDivider::new(44_100, out_rate as u64),
                wait_vgm_samples: 0,
            },
            out_rate,
            loops_remaining: loops,
            max_samples: max_sec.map(|s| (s * out_rate as f64) as u64),
            fade_samples: (fade_sec * out_rate as f64) as u64,
            rendered_samples: 0,
            fading_start: None,
            finished: false,
        })
    }

    fn pump_events(&mut self) {
        if self.finished {
            return;
        }
        match &mut self.format {
            FormatState::S98 {
                data,
                pos,
                loop_offset,
                sync_num,
                sync_den,
                sync_acc,
                wait_syncs,
            } => {
                // Advance fractional sync ticks for 1 output sample: (sync_den / sync_num) / out_rate
                *sync_acc += *sync_den;
                let denom = (*sync_num) * (self.out_rate as u64);
                let elapsed_syncs = *sync_acc / denom;
                *sync_acc %= denom;
                *wait_syncs = wait_syncs.saturating_sub(elapsed_syncs);

                while *wait_syncs == 0 && !self.finished {
                    if *pos >= data.len() {
                        self.finished = true;
                        break;
                    }
                    let cmd = data[*pos];
                    *pos += 1;
                    match cmd {
                        0x00..=0x7F => {
                            if *pos + 2 > data.len() {
                                self.finished = true;
                                break;
                            }
                            let reg = data[*pos];
                            let val = data[*pos + 1];
                            *pos += 2;
                            let dev_idx = (cmd >> 1) as usize;
                            let port = cmd & 1;
                            if let Some(dev) = self.devices.get_mut(dev_idx) {
                                dev.write(port, reg, val, self.out_rate);
                            }
                        }
                        0xFF => *wait_syncs += 1,
                        0xFE => {
                            let mut n = 0u64;
                            let mut shift = 0u32;
                            while *pos < data.len() {
                                let b = data[*pos];
                                *pos += 1;
                                n |= ((b & 0x7F) as u64) << shift;
                                if (b & 0x80) == 0 {
                                    break;
                                }
                                shift = shift.saturating_add(7);
                            }
                            *wait_syncs += n + 2;
                        }
                        0xFD => {
                            if let Some(lpos) = *loop_offset {
                                if self.loops_remaining > 0 {
                                    self.loops_remaining -= 1;
                                    *pos = lpos;
                                } else if self.fading_start.is_none() && self.fade_samples > 0 {
                                    self.fading_start = Some(self.rendered_samples);
                                    *pos = lpos;
                                } else {
                                    self.finished = true;
                                }
                            } else {
                                self.finished = true;
                            }
                        }
                        _ => {}
                    }
                }
            }
            FormatState::Vgm {
                data,
                pos,
                loop_offset,
                opn_dev,
                opna_dev,
                opm_dev,
                ssg_dev,
                vgm_div,
                wait_vgm_samples,
            } => {
                let elapsed = vgm_div.advance(1);
                *wait_vgm_samples = wait_vgm_samples.saturating_sub(elapsed);

                while *wait_vgm_samples == 0 && !self.finished {
                    if *pos >= data.len() {
                        self.finished = true;
                        break;
                    }
                    let cmd = data[*pos];
                    *pos += 1;
                    match cmd {
                        0x54 => {
                            if *pos + 2 <= data.len() {
                                let (r, v) = (data[*pos], data[*pos + 1]);
                                *pos += 2;
                                if let Some(idx) = *opm_dev {
                                    self.devices[idx].write(0, r, v, self.out_rate);
                                }
                            }
                        }
                        0x55 => {
                            if *pos + 2 <= data.len() {
                                let (r, v) = (data[*pos], data[*pos + 1]);
                                *pos += 2;
                                if let Some(idx) = *opn_dev {
                                    self.devices[idx].write(0, r, v, self.out_rate);
                                }
                            }
                        }
                        0x56 | 0x57 => {
                            if *pos + 2 <= data.len() {
                                let (r, v) = (data[*pos], data[*pos + 1]);
                                *pos += 2;
                                let port = cmd - 0x56;
                                if let Some(idx) = *opna_dev {
                                    self.devices[idx].write(port, r, v, self.out_rate);
                                }
                            }
                        }
                        0xA0 => {
                            if *pos + 2 <= data.len() {
                                let (r, v) = (data[*pos], data[*pos + 1]);
                                *pos += 2;
                                if let Some(idx) = *ssg_dev {
                                    self.devices[idx].write(0, r, v, self.out_rate);
                                }
                            }
                        }
                        0x61 => {
                            *wait_vgm_samples += read_u16_le(data, *pos) as u64;
                            *pos = (*pos + 2).min(data.len());
                        }
                        0x62 => *wait_vgm_samples += 735,
                        0x63 => *wait_vgm_samples += 882,
                        0x66 => {
                            if let Some(lpos) = *loop_offset {
                                if self.loops_remaining > 0 {
                                    self.loops_remaining -= 1;
                                    *pos = lpos;
                                } else if self.fading_start.is_none() && self.fade_samples > 0 {
                                    self.fading_start = Some(self.rendered_samples);
                                    *pos = lpos;
                                } else {
                                    self.finished = true;
                                }
                            } else {
                                self.finished = true;
                            }
                        }
                        0x67 => {
                            // Data block: 0x66 <type> <u32 size> <bytes>
                            if *pos + 6 <= data.len() {
                                let block_type = data[*pos + 1];
                                let size = read_u32_le(data, *pos + 2) as usize;
                                let payload_start = *pos + 6;
                                let payload_end = (payload_start + size).min(data.len());
                                // Type 0x81 = YM2608 DELTA-T ROM/RAM data (<u32 rom_size><u32 start_addr><bytes>)
                                if block_type == 0x81 && payload_start + 8 <= payload_end {
                                    let start_addr = read_u32_le(data, payload_start + 4) as usize;
                                    if let Some(idx) = *opna_dev {
                                        if let SoundDevice::Opna(opna) = &mut self.devices[idx] {
                                            opna.load_adpcm_b_data(
                                                start_addr,
                                                &data[payload_start + 8..payload_end],
                                            );
                                        }
                                    }
                                }
                                *pos = payload_end;
                            } else {
                                self.finished = true;
                            }
                        }
                        0x70..=0x7F => *wait_vgm_samples += ((cmd & 0x0F) + 1) as u64,
                        0x80..=0x8F => *wait_vgm_samples += (cmd & 0x0F) as u64,
                        0x4F | 0x50 => *pos = (*pos + 1).min(data.len()),
                        0x51..=0x53 | 0x58..=0x5F | 0xA1..=0xBF => {
                            *pos = (*pos + 2).min(data.len());
                        }
                        0xC0..=0xDF => *pos = (*pos + 3).min(data.len()),
                        0xE0..=0xFF => *pos = (*pos + 4).min(data.len()),
                        _ => {}
                    }
                }
            }
        }
    }

    fn next_sample(&mut self) -> (i16, i16) {
        if self.finished {
            return (0, 0);
        }
        if let Some(max) = self.max_samples {
            if self.rendered_samples >= max {
                self.finished = true;
                return (0, 0);
            }
        }

        self.pump_events();
        let mut mix = StereoMixer::new();
        for dev in &mut self.devices {
            mix.add_stereo(dev.next_out_sample(), GAIN_UNITY);
        }
        let (mut l, mut r) = mix.finish();

        if let Some(start) = self.fading_start {
            let elapsed = self.rendered_samples.saturating_sub(start);
            if elapsed >= self.fade_samples {
                self.finished = true;
                return (0, 0);
            }
            let gain = ((self.fade_samples - elapsed) * 256 / self.fade_samples) as i32;
            l = ((l as i32 * gain) >> 8) as i16;
            r = ((r as i32 * gain) >> 8) as i16;
        }

        self.rendered_samples += 1;
        (l, r)
    }
}

// ---------------------------------------------------------------------------
// WAV writer & cpal real-time playback
// ---------------------------------------------------------------------------

fn write_wav(path: &str, rate: u32, player: &mut Player) -> Result<(), String> {
    let mut samples = Vec::new();
    while !player.finished {
        let (l, r) = player.next_sample();
        samples.push(l);
        samples.push(r);
    }

    let data_bytes = (samples.len() * 2) as u32;
    let file = File::create(path).map_err(|e| format!("failed to create {path}: {e}"))?;
    let mut w = BufWriter::new(file);
    let write_all = |w: &mut BufWriter<File>, b: &[u8]| {
        w.write_all(b).map_err(|e| format!("WAV write error: {e}"))
    };

    write_all(&mut w, b"RIFF")?;
    write_all(&mut w, &(36 + data_bytes).to_le_bytes())?;
    write_all(&mut w, b"WAVE")?;
    write_all(&mut w, b"fmt ")?;
    write_all(&mut w, &16u32.to_le_bytes())?;
    write_all(&mut w, &1u16.to_le_bytes())?; // PCM
    write_all(&mut w, &2u16.to_le_bytes())?; // Stereo
    write_all(&mut w, &rate.to_le_bytes())?;
    write_all(&mut w, &(rate * 4).to_le_bytes())?;
    write_all(&mut w, &4u16.to_le_bytes())?;
    write_all(&mut w, &16u16.to_le_bytes())?;
    write_all(&mut w, b"data")?;
    write_all(&mut w, &data_bytes.to_le_bytes())?;
    for s in samples {
        write_all(&mut w, &s.to_le_bytes())?;
    }
    w.flush().map_err(|e| format!("WAV flush error: {e}"))?;

    let secs = player.rendered_samples as f64 / rate as f64;
    eprintln!("Wrote {path} ({secs:.2} s @ {rate} Hz)");
    Ok(())
}

fn play_realtime(
    raw: &[u8],
    requested_rate: Option<u32>,
    ssg_gain_q8: i32,
    rhythm_rom: Option<&[u8]>,
    loops: u32,
    max_sec: Option<f64>,
    fade_sec: f64,
) -> Result<(), String> {
    let host = cpal::default_host();
    let device = host
        .default_output_device()
        .ok_or("no audio output device found")?;
    let default_cfg = device
        .default_output_config()
        .map_err(|e| format!("failed to query output config: {e}"))?;

    let sample_rate = requested_rate.unwrap_or(default_cfg.sample_rate().0);
    let channels = default_cfg.channels() as usize;
    let config = cpal::StreamConfig {
        channels: default_cfg.channels(),
        sample_rate: cpal::SampleRate(sample_rate),
        buffer_size: cpal::BufferSize::Default,
    };

    let player = Arc::new(Mutex::new(Player::from_bytes(
        raw,
        sample_rate,
        ssg_gain_q8,
        rhythm_rom,
        loops,
        max_sec,
        fade_sec,
    )?));
    let done = Arc::new(AtomicBool::new(false));
    let err_fn = |err| eprintln!("audio stream error: {err}");

    let p_cb = Arc::clone(&player);
    let d_cb = Arc::clone(&done);

    let stream = match default_cfg.sample_format() {
        cpal::SampleFormat::F32 => device
            .build_output_stream(
                &config,
                move |out: &mut [f32], _| {
                    let mut p = p_cb.lock().unwrap();
                    for frame in out.chunks_mut(channels) {
                        let (l, r) = p.next_sample();
                        if channels >= 2 {
                            frame[0] = l as f32 / 32768.0;
                            frame[1] = r as f32 / 32768.0;
                            for extra in &mut frame[2..] {
                                *extra = 0.0;
                            }
                        } else if !frame.is_empty() {
                            frame[0] = ((l as i32 + r as i32) / 2) as f32 / 32768.0;
                        }
                    }
                    if p.finished {
                        d_cb.store(true, Ordering::Relaxed);
                    }
                },
                err_fn,
                None,
            )
            .map_err(|e| format!("failed to build f32 stream: {e}"))?,
        cpal::SampleFormat::I16 => device
            .build_output_stream(
                &config,
                move |out: &mut [i16], _| {
                    let mut p = p_cb.lock().unwrap();
                    for frame in out.chunks_mut(channels) {
                        let (l, r) = p.next_sample();
                        if channels >= 2 {
                            frame[0] = l;
                            frame[1] = r;
                            for extra in &mut frame[2..] {
                                *extra = 0;
                            }
                        } else if !frame.is_empty() {
                            frame[0] = ((l as i32 + r as i32) / 2) as i16;
                        }
                    }
                    if p.finished {
                        d_cb.store(true, Ordering::Relaxed);
                    }
                },
                err_fn,
                None,
            )
            .map_err(|e| format!("failed to build i16 stream: {e}"))?,
        other => return Err(format!("unsupported cpal sample format: {other:?}")),
    };

    stream
        .play()
        .map_err(|e| format!("failed to start playback: {e}"))?;
    eprintln!("Playing @ {sample_rate} Hz ({channels} ch)... Press Ctrl+C to stop.");

    while !done.load(Ordering::Relaxed) {
        thread::sleep(Duration::from_millis(50));
    }
    Ok(())
}

fn print_usage() {
    eprintln!("Usage: player <input.s98|input.vgm|input.vgz> [options]");
    eprintln!("  --wav <path>         Render to 16-bit stereo WAV file");
    eprintln!("  --rate <hz>          Output sample rate (default: 48000 for WAV, device default for audio)");
    eprintln!("  --ssg-gain <f32>     SSG gain multiplier (default: 2.5, PC-8801/PC-9801 balance)");
    eprintln!("  --rhythm-rom <path>  Path to 8 KB YM2608 rhythm ROM (auto-loads ./ym2608_adpcm_rom.bin if present)");
    eprintln!("  --loops <n>          Loop count after initial pass (default: 1)");
    eprintln!("  --max-sec <sec>      Optional hard cap in seconds (default: unlimited)");
    eprintln!("  --fade <sec>         Fade-out duration in seconds (default: 3.0)");
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "-h" || a == "--help") {
        print_usage();
        return;
    }

    let mut input: Option<String> = None;
    let mut wav_out: Option<String> = None;
    let mut rate: Option<u32> = None;
    let mut ssg_gain_q8: i32 = OPN_DEFAULT_SSG_GAIN_Q8;
    let mut rhythm_rom_path: Option<String> = None;
    let mut loops: u32 = 1;
    let mut max_sec: Option<f64> = None;
    let mut fade_sec: f64 = 3.0;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--wav" => {
                i += 1;
                wav_out = args.get(i).cloned();
            }
            "--rate" => {
                i += 1;
                rate = args.get(i).and_then(|s| s.parse().ok());
            }
            "--ssg-gain" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse::<f32>().ok()) {
                    ssg_gain_q8 = gain_from_f32(v);
                }
            }
            "--rhythm-rom" => {
                i += 1;
                rhythm_rom_path = args.get(i).cloned();
            }
            "--loops" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse().ok()) {
                    loops = v;
                }
            }
            "--max-sec" => {
                i += 1;
                max_sec = args.get(i).and_then(|s| s.parse().ok());
            }
            "--fade" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse().ok()) {
                    fade_sec = v;
                }
            }
            arg if !arg.starts_with('-') && input.is_none() => {
                input = Some(arg.to_string());
            }
            other => {
                eprintln!("Unknown argument: {other}");
                print_usage();
                std::process::exit(1);
            }
        }
        i += 1;
    }

    let Some(path) = input else {
        print_usage();
        std::process::exit(1);
    };

    let raw = match fs::read(&path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("Failed to read {path}: {e}");
            std::process::exit(1);
        }
    };

    let rhythm_rom = if let Some(rom_path) = rhythm_rom_path {
        match fs::read(&rom_path) {
            Ok(b) => {
                eprintln!("Loaded YM2608 rhythm ROM: {rom_path} ({} bytes)", b.len());
                Some(b)
            }
            Err(e) => {
                eprintln!("Failed to read rhythm ROM {rom_path}: {e}");
                std::process::exit(1);
            }
        }
    } else if let Ok(b) = fs::read("ym2608_adpcm_rom.bin") {
        eprintln!("Auto-loaded ./ym2608_adpcm_rom.bin ({} bytes)", b.len());
        Some(b)
    } else {
        None
    };

    let res = if let Some(wav_path) = wav_out {
        let out_rate = rate.unwrap_or(48_000);
        Player::from_bytes(
            &raw,
            out_rate,
            ssg_gain_q8,
            rhythm_rom.as_deref(),
            loops,
            max_sec,
            fade_sec,
        )
        .and_then(|mut p| write_wav(&wav_path, out_rate, &mut p))
    } else {
        play_realtime(
            &raw,
            rate,
            ssg_gain_q8,
            rhythm_rom.as_deref(),
            loops,
            max_sec,
            fade_sec,
        )
    };

    if let Err(e) = res {
        eprintln!("Error: {e}");
        std::process::exit(1);
    }
}
