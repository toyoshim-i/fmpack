# Yamaha YM2203 (OPN) & SSG Emulation

This document describes the architecture, hardware fidelity, and known differences from real Yamaha YM2203 (OPN) + YM3014 DAC silicon in `fmpack::opn::Opn` and `fmpack::ssg::Ssg`.

---

## 1. Architecture Overview

The Yamaha YM2203 combines a 3-channel 4-operator FM synthesizer with a YM2149-compatible 3-channel SSG (Software-Controlled Sound Generator) and two 8-bit I/O ports.

- **Clock Prescaler (`$2D`, `$2E`, `$2F`)**:
  - `$2D` (power-on default, 1/6): FM = `clock / 72` (e.g., **55,467 Hz** at 3.9936 MHz on PC-8801 / PC-9801-26K), SSG internal tick = `clock / 16` (tone frequency = `clock / (32 * TP)`).
  - `$2E` (1/3): FM = `clock / 36`, SSG internal tick = `clock / 8`.
  - `$2F` (1/2): FM = `clock / 24`, SSG internal tick = `clock / 4`.
- **Split Physical-Pin Output vs. Convenience Mix**:
  - On real hardware, YM2203 does not mix FM and SSG internally: FM is streamed digitally to an external **YM3014** mono DAC, while SSG drives three separate unipolar analog pins (`ANALOG A`, `ANALOG B`, `ANALOG C`) mixed by board-specific external analog circuitry.
  - `next_sample_split()` / `render_sample_split()` return `OpnSample { fm, ssg: [A, B, C] }` so emulators can apply board-specific gains, panning (e.g. ABC stereo), DC blocking, and RC/Butterworth filtering via `fmpack::util::{mixer, filter}`.
  - `next_sample()` / `render_sample()` (and `FmChip`) provide a ready-to-use DC-blocked FM + SSG mono mix duplicated to `(left, right)`.
- **Clock-agnostic API**:
  - `advance_timers(opn_clocks)` / `trigger_csm()` / `render_sample_split()` support fine CPU-cycle timer stepping via `fmpack::util::ClockDivider` and offloaded synthesis via `fmpack::util::EventPlayer` / `OffloadWorker`.

---

## 2. Hardware-Faithful Waveform & Control Logic

The following YM2203 / YM2149 behaviors are modeled directly from the chips' digital logic:

- **Sine / Exponential ROMs & Operator Amplitude**:
  - Shares the exact 256-entry 1/4-wave `logsinrom` (`0x859..0x000`) and `exprom` (`0x7fa..0x400`) lookup tables (`fmpack::common`), yielding 14-bit signed operator outputs (`±8168` peak) and 2-sample `S1` self-feedback (`((s1[0] + s1[1]) >> 1) >> (9 - FB)`).
- **Slot Register, Key-On Mapping & OPN Pipeline Delays**:
  - Slot register offsets `+0 / +4 / +8 / +C` map to `S1 / S3 / S2 / S4`, while Key-On register `$28` maps bits `4..7` to `S1 / S2 / S3 / S4`.
  - `Channel::eval()` evaluates slots in OPN TDM order (`S1 -> S3 -> S2 -> S4`) with 1-sample latches (`op1_hist`, `op2_prev`), preserving the silicon's inter-slot 1-sample delays across all 8 algorithms (`CON 0..7`).
- **Phase Generator (`F-Num`, `Block`, `DT1`, `MUL`) & Channel 3 Special Mode**:
  - Implements hardware 5-bit keycode calculation from `block` and `fnum[10:7]`, 17-bit `DT1` detune wraparound, `MUL` (`0` = ×0.5), and 20-bit phase accumulation.
  - `$A4..$A6` (and `$AC..$AE`) latch upper frequency/block bits until the matching low byte (`$A0..$A2` / `$A8..$AA`) is written.
  - Channel 3 Special Mode (`$27` bits `7..6 != 0`) maps `$A9/$AD -> S1`, `$A8/$AC -> S3`, `$AA/$AE -> S2`, and `$A2/$A6 -> S4`.
- **Envelope Generator & SSG-EG (`$90..$9F`)**:
  - 3-sample divider (`native_fm_rate / 3`), trailing-zero rate stepping for rates `1..47`, `EG_STEPHI` substepping for rates `48..63`, 10-bit exponential attack, instant attack at `rate >= 62`, and `0x3F0` mute cutoff.
  - Full SSG-EG support: 4x decay/sustain attenuation rate, `0x200` cycle wrap, `ATT`/`ALT`/`HOLD` inversion and phase-reset rules, and inverted-level conversion on Key-Off.
- **Timers & Channel 3 CSM**:
  - Timer A (`(1024 - TA) * fm_clock_divider`) and Timer B (`(256 - TB) * 16 * fm_clock_divider`) scale automatically with the active prescaler; CSM mode (`$27` bits `7..6 == 10`) triggers Channel 3 only.
- **Integrated YM2149-Compatible SSG (`$00..$0F`)**:
  - Three 12-bit tone dividers, 5-bit 17-bit-LFSR noise (`bit 0 ^ bit 3`, half tone clock), 16-bit 32-step logarithmic hardware envelope (~1.5 dB/step), register readback via `read_data()`, and Port A/B I/O direction control.
  - Exact fractional clock accumulation advances SSG ticks in lockstep with each FM sample and averages ticks within the sample window.

---

## 3. Known Differences from Real YM2203 (OPN) Hardware

These differences are deliberate trade-offs of the sample-level design or unimplemented edge features:

1. **YM3014 Floating-Point DAC Quantization**
   - Real hardware serializes the FM accumulator to an external **YM3014** DAC in 3-bit exponent + 10-bit mantissa floating-point format. `Opn` outputs full-precision 16-bit signed linear PCM clamped to `i16`.
2. **Cycle-Level TDM Pipeline & Register Write Latency**
   - Real hardware latches FM register writes through its internal 12-cycle TDM pipeline (producing 1–2 sample write latency) and exposes undocumented test register `$21` behaviors. `Opn` applies register writes immediately on the next sample and ignores `$21`.
3. **Prescaler `$2D`/`$2E` Two-Step Latch Sequence**
   - On real silicon, `$2D` clears the prescaler latch to 1/6 and `$2E` toggles the 1/3 latch bit relative to `$2D`. `Opn` selects `Div6` (`$2D`), `Div3` (`$2E`), and `Div2` (`$2F`) directly, which is compatible with standard `$2D`→`$2E` initialization sequences.
4. **CSM Mode When `AR < 62`**
   - On real hardware, Timer A overflow asserts a 1-sample `kon_csm` pulse that can perform one Attack step if an EG tick coincides with that sample. `Opn` jumps `eg_level` to `0` when `rate >= 62` and enters `Release` directly.
5. **Busy Flag Duration**
   - Real hardware has slightly different Busy durations for FM vs. SSG register writes and prescaler settings; `Opn` uses a fixed 32-master-clock Busy window (`OPN_BUSY_CLOCKS`).

---

## 4. Verification

Unit tests in `src/ssg.rs` and `src/opn.rs` (`cargo test`) cover:

- SSG tone period toggling, 17-bit LFSR noise generation, 32-step envelope shapes, and I/O port direction readback.
- Timer A/B overflow, Busy flag duration, prescaler switching (`$2D`/`$2E`/`$2F`), and Channel 3-only CSM triggering.
- Key-On bit mapping (`$28` bit 5 = `S2`, bit 6 = `S3`), operator peak amplitude (`±8168`), `A4` pitch accuracy (~440 Hz at 3.9936 MHz), Channel 3 Special Mode slot frequency mapping, SSG-EG inversion/looping and HOLD modes (`0x09`/`0x0B`/`0x0D`/`0x0F`), bit-exact 4-operator output across all 8 algorithms (`CON 0..7`, `FB=5`, `DT1`/`MUL`/`TL`) against silicon reference samples, and integrated SSG split/mixed output and register readback.
