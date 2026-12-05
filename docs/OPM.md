# Yamaha YM2151 (OPM) Emulation

This document describes the architecture, hardware fidelity, and known differences from real Yamaha YM2151 (OPM) + YM3012 DAC silicon in `fmpack::opm::Opm`.

---

## 1. Architecture Overview

The Yamaha YM2151 divides its master clock by 64 (`OPM_CLOCK_DIVIDER = 64`) to produce stereo output at its native sample rate (e.g., **62,500 Hz** at 4.000 MHz on Sharp X68000, or **55,930 Hz** at 3.579545 MHz on NTSC arcade boards).

Instead of simulating the chip's internal 32-cycle time-division-multiplexed (TDM) gate pipeline one clock at a time, `fmpack::opm::Opm` evaluates all active channels once per native sample while retaining the chip's arithmetic tables, bit widths, and inter-slot sample delays.

- **Clock-agnostic API**:
  - `next_sample()` advances Busy, Timer A/B, CSM, and synthesis by 1 native sample (64 master clocks).
  - `advance_timers(opm_clocks)` / `trigger_csm()` / `render_sample()` allow emulators to step timers at fine CPU-cycle granularity via `fmpack::util::ClockDivider` or run timers on the emulation thread while offloading FM synthesis via `fmpack::util::EventPlayer` / `OffloadWorker`.
- **Host resampling**: `fmpack::util::RationalResampler` converts any native rate (e.g., 62,500 Hz → 48,000 Hz at exact `125 / 96` ratio) without pitch drift.
- **Active-channel skipping**: `active_mask` tracks channels with non-`Off` operators so completely silent channels (and an idle chip via `advance_idle_samples`) skip FM synthesis while keeping EG and free-running LFO counters advanced in $O(1)$.

---

## 2. Hardware-Faithful Waveform & Control Logic

The following YM2151 hardware behaviors are modeled directly from the chip's digital logic:

- **Sine / Exponential ROMs & Operator Amplitude**:
  - Uses the exact 256-entry 1/4-wave `logsinrom` (`0x859..0x000`) and `exprom` (`0x7fa..0x400`) lookup tables (`fmpack::common`).
  - Operator outputs are 14-bit signed (`(exp << 2) >> pow`, peak `±8168`), matching hardware FM modulation depth (`±8π` radians at full scale) and 2-sample `M1` self-feedback (`((m1[0] + m1[1]) >> 1) >> (9 - FL)`).
- **Slot Register & Key-On Mapping + TDM Pipeline Delays**:
  - Slot registers `$40/$48/$50/$58` map to `M1 / M2 / C1 / C2`, while Key-On register `$08` maps bits `3..6` to `M1 / C1 / M2 / C2` (bits 4 and 5 swapped relative to slot order, as on real hardware).
  - `Channel::eval()` evaluates slots in hardware TDM order (`M1 -> M2 -> C1 -> C2`) with a 1-sample latch (`op_c1_prev`, `op1_hist`), reproducing the silicon's 1-sample delay on `C1 -> M2` (`CON=0, 1, 2`), `M1 -> M2` (`CON=1, 5`), and `C1 -> C2` (`CON=3`) while keeping 0-sample latency on `M1 -> C1` and `M2 -> C2`.
- **Phase Generator (`KC`, `KF`, `DT1`, `DT2`, `MUL`, LFO PM)**:
  - Uses the hardware 64-entry piecewise-linear F-number ROM (`PG_FREQ_TABLE`, `kc_to_fnum`) and carry-skipping keycode arithmetic (`calc_kcode`) to combine `KC`, `KF`, `DT2`, and LFO PM.
  - Applies non-linear `PMS` scaling (`channel_pm_offset`) matching the chip's PMS barrel-shifter logic.
  - Uses the post-`DT2`/PM `pg_kcode` for both `DT1` detune lookup and Envelope Generator key scaling (`KS`).
- **Envelope Generator (EG)**:
  - Runs on a 3-sample divider (`native_rate / 3`) with silicon `eg_timer` trailing-zero rate stepping for rates `1..47`, `EG_STEPHI` substepping for rates `48..63`, 10-bit exponential attack (`(~eg_level * step) >> 4`), instant attack at `rate >= 62`, and `0x3F0` mute/off cutoff.
- **LFO & Noise Generator**:
  - LFO frequency accumulator uses the 22-bit (`0x40_0000`) divisor matching the YM2151's ~60 Hz maximum rate at 4 MHz, with hardware polarity and phase for Sawtooth (`0`), Square (`1`), Triangle (`2`), and LFO-clocked Sample & Hold Noise (`3`) AM/PM waveforms, plus full 10-bit AM attenuation depth (`AMS=3, AMD=127` ≈ 96 dB).
  - 17-bit LFSR noise (taps bit 0 ^ bit 3) clocks at 2x the native sample rate (e.g. 125 kHz at 4 MHz, period `32 - NFRQ`), driving Channel 7 `C2` with linear EG attenuation (`±2046` max) rather than `EXP_TABLE`.

---

## 3. Known Differences from Real YM2151 (OPM) Hardware

These differences are deliberate trade-offs of the sample-level design or unimplemented edge features:

1. **YM3012 Floating-Point DAC Quantization & L/R Half-Sample Offset**
   - Real hardware serializes the 16-bit channel sum to an external **YM3012** DAC in 3-bit exponent + 10-bit mantissa floating-point format, truncating low-order bits at higher amplitudes (~0.1% NRMSE). `Opm` outputs full-precision 16-bit signed linear PCM clamped to `i16`.
   - Real hardware clears the Left and Right channel accumulators 16 internal cycles (half a sample) apart, so on the Left channel `M1`/`M2` and `C1`/`C2` cross a sample boundary relative to each other. `Opm` sums all 4 slots into Left and Right on the same sample.
2. **LFO Fractional Divider Jitter**
   - Real hardware derives LFO ticks from a discrete counter chain (`lfo_counter1`/`2`/`3` bit-masking) with slight step jitter; `Opm` uses a uniform phase accumulator (`(16 | lo) << hi` mod `0x40_0000`). Wave 3 (Noise) is sampled and held on LFO clock ticks, matching hardware stepped-random behavior.
3. **Register Write Pipeline Latency & Test Register (`$01`)**
   - Real hardware latches register writes through its 32-cycle TDM pipeline (1–3 sample latency before affecting output) and implements test register `$01` bits `0..7` (EG/PG test modes, serial test readback). `Opm` applies register writes immediately on the next sample and only implements `$01` bit 1 (LFO reset).
4. **CSM Mode (`$14` bit 7) When `AR < 62`**
   - On real hardware, Timer A overflow asserts an internal 1-sample `kon_csm` pulse; if an EG tick coincides with that sample and `AR < 62`, the operator performs one Attack step before entering Release on the following sample. `Opm` jumps `eg_level` to `0` when `rate >= 62` and enters `Release` directly.
5. **Ch 7 `C2` Noise Amplitude Granularity**
   - Real hardware outputs noise with 4-unit steps (`+2040 / -2044` peak via `((nc_out & ~1) << 2)`), whereas `Opm` uses 2-unit steps (`((0x3FF - total_eg) << 1)`, `±2046` peak).

---

## 4. Verification

Unit tests in `src/opm.rs` (`cargo test --lib opm`) cover:

- Timer A/B overflow, 32-clock Busy flag duration, and IRQ assertion/clearing.
- Key-On bit mapping (`$08` bit 4 = `C1`, bit 5 = `M2`) across all 4 slots.
- Pitch accuracy (`A4` `KC=$4A` → ~491.7 Hz at 4.000 MHz), `DT1`/`DT2`, and `PMS` consistency.
- Bit-exact 4-operator `CON=2` pipeline output against silicon reference samples (`[81, -2396, 740, 798, 2410, -1658]`).
- Exponential attack/decay/sustain/release progression, operator peak amplitude (`±8168`), LFO AM/PM waveforms (including wave 3 sample-and-hold) and reset, 2x noise LFSR stepping and linear amplitude, stereo panning, idle catch-up parity, and `CT1`/`CT2` pin state.
