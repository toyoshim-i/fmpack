# Oki MSM6258V ADPCM Emulation

This document describes the behavior and known limitations of `fmpack::adpcm::Msm6258v`.

---

## 1. Architecture Overview

- **`Msm6258v`**:
  - Models the 4-bit Oki ADPCM decoder with the 49-entry step-size table (`16..=1552`) and 12-bit signed output (`-2048..=2047`).
  - Packed bytes are latched via `write_data(byte)` and decoded low nibble first, then high nibble on each `step_sample()` call.
  - `dma_request()` models the hardware `DRQ` handshake (`active && !has_byte`), asserting immediately on playback start and re-asserting after both nibbles of a byte have been consumed.
  - `signal_i16()` scales the 12-bit signal by `<< 3` (`-16384..=16376`) for clean 0.50:0.50 headroom when mixed alongside 16-bit FM audio.
- **External Reconstruction Filtering**:
  - Board-level analog filtering (such as the Sharp X68000's `fc = 6,800 Hz`, `fs = 62,500 Hz` 2nd-order Butterworth filter) lives in `fmpack::util::filter::BiquadLpf::x68000_adpcm_62500hz()`, separate from the chip core.

---

## 2. Known Limitations

- **Recording / ADPCM Encoding (`write_command` bit 2)**:
  - Writing bit 2 sets `is_active() == true` and `is_recording() == true`, but PCM-to-ADPCM encoding is not implemented.
