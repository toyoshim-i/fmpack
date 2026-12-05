# Yamaha YM2608 (OPNA) Emulation

This document describes the architecture, hardware fidelity, and known differences from real Yamaha YM2608 (OPNA) + YM3016 DAC silicon in `fmpack::opna::Opna`.

---

## 1. Architecture Overview

The Yamaha YM2608 (OPNA) combines a dual-port 6-channel 4-operator FM synthesizer with LFO and stereo panning, an integrated YM2149-compatible 3-channel SSG (`fmpack::ssg::Ssg`), a 6-channel ADPCM-A rhythm generator, and a 1-channel ADPCM-B Delta-T sampler.

- **Clock Prescaler (`$2D`, `$2E`, `$2F`)**:
  - `$2D` (power-on default, 1/6): FM = `clock / 144` (e.g., **55,467 Hz** at 7.9872 MHz on PC-8801FA/MA and PC-9801-86), SSG internal tick = `clock / 32` (tone frequency = `clock / (64 * TP)`).
  - `$2E` (1/3): FM = `clock / 72`, SSG internal tick = `clock / 16`.
  - `$2F` (1/2): FM = `clock / 48`, SSG internal tick = `clock / 8`.
- **Memory & External ROM (`no_std` friendly)**:
  - **ADPCM-A Rhythm ROM (8 KB)**: Loaded externally via `load_rhythm_rom(&[u8])` (`ym2608_adpcm_rom.bin`). No copyrighted ROM data is bundled; rhythm output remains silent when no ROM is loaded.
  - **ADPCM-B External RAM (up to 256 KB)**: Passed explicitly via `write_reg_with_ram` / `read_data_with_ram` / `next_sample_split_with_ram` in `no_std` builds, or allocated internally via `Opna::new_with_ram()` when `feature = "alloc"` is enabled.
- **Split Output vs. Convenience Mix**:
  - `next_sample_split()` / `render_sample_split()` return `OpnaSample { fm, ssg, rhythm, adpcm_b }` so boards can apply custom analog filtering and mixing via `fmpack::util::{filter, mixer}`.
  - `next_sample()` (`FmChip`) sums FM, rhythm, ADPCM-B, and DC-blocked SSG at the PC-8801FA/MA / PC-9801-86 reference balance (`OPNA_DEFAULT_SSG_GAIN_Q8 = 640`).

---

## 2. Hardware-Faithful Behavior

- **6-Channel Dual-Port FM + LFO**:
  - Shares the Yamaha 1/4-wave `logsinrom` / `exprom` ROMs, 20-bit PG, 10-bit EG with full SSG-EG (`$90..$9F`), 8 algorithms with `S1 -> S3 -> S2 -> S4` pipeline delays, Channel 3 Special Mode & CSM, and hardware LFO AM/PM (`$22`, `$B4..$B6`, `$60..$6F` bit 7).
  - Chip ID readback on Port 0 `$FF` returns `0x01`, matching YM2608 hardware detection.
- **ADPCM-A Rhythm (6ch, `$10..$1F`)**:
  - Fixed 8 KB ROM sample ranges (`BD`, `SD`, `TOP`, `HH`, `TOM`, `RIM`), clocked at `FM_rate / 3` (~18.5 kHz at 7.9872 MHz), 49-step table with `[-1,-1,-1,-1,2,5,7,9]` step adaptation, 12-bit signed wrap, 0.75 dB/step total/channel attenuation, and L/R panning.
- **ADPCM-B Delta-T (1ch, Port 1 `$00..$10`)**:
  - 16-bit Delta-N phase accumulator with linear sample interpolation, 16-bit adaptive step (`127..=24576`), 1-bit/8-bit DRAM address shift, CPU RAM read/write (`$08`), Repeat/Limit/Stop handling, and `EOS`/`BRDY`/`ZERO` status flags with `$10` flag mask.

---

## 3. Known Differences from Real YM2608 Hardware

1. **YM3016 Floating-Point DAC Quantization**: Outputs full-precision 16-bit signed linear PCM rather than YM3016 floating-point mantissa truncation.
2. **Cycle-Level TDM Pipeline & Register Write Latency**: Register writes apply immediately on the next sample; undocumented test register `$21` is ignored.
3. **ADPCM-B Recording**: CPU memory write/read (`$08`) and playback are implemented; analog-to-ADPCM recording is not implemented.
4. **Busy Flag Duration**: Uses a fixed 64-master-clock Busy window (`OPNA_BUSY_CLOCKS`).
