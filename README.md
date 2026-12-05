# fmpack

High-fidelity `no_std` FM and ADPCM sound chip emulation library in Rust.

## Chips

- **Yamaha YM2151 (OPM)** (`feature = "opm"`, enabled by default) — see [docs/OPM.md](docs/OPM.md) for silicon fidelity & known hardware differences
  - Silicon-accurate 1/4-wave log-sin & `2^-x` exponential ROM lookup tables
  - 20-bit phase generator (`KC`, `KF`, `DT1`, `DT2`, `MUL`, hardware carry-skipping keycode arithmetic, LFO PM)
  - 10-bit envelope generator with 3-sample divider, key scaling (`KS`), and exponential attack
  - Hardware TDM pipeline (`M1 -> M2 -> C1 -> C2`), 2-sample self-feedback, 8 algorithms (`CON`)
  - 17-bit LFSR noise on Ch 7 C2, 4-waveform LFO, Timer A/B + CSM mode, Busy flag, `CT1`/`CT2`
  - Idle channel/chip fast-forward skipping
- **Yamaha YM2203 (OPN)** (`feature = "opn"`, enabled by default, implies `ssg`) — see [docs/OPN.md](docs/OPN.md) for silicon fidelity & known hardware differences
  - 3-channel 4-operator FM synthesizer with prescaler (`$2D`/`$2E`/`$2F`), 20-bit PG, Channel 3 Special Mode & CSM, 10-bit EG with full SSG-EG (`$90..$9F`), 8 algorithms, and Timer A/B + Busy
  - Integrated YM2149-compatible 3-channel SSG (`fmpack::ssg::Ssg`) with 32-step logarithmic envelope, 17-bit LFSR noise, and Port A/B I/O
  - Split physical-pin output (`OpnSample { fm, ssg }`) for external board-level analog mixing/filtering, plus ready-to-use `FmChip` mono mix
- **Yamaha YM2608 (OPNA)** (`feature = "opna"`, enabled by default, implies `ssg`) — see [docs/OPNA.md](docs/OPNA.md)
  - Dual-port 6-channel 4-operator FM synthesizer with stereo panning, LFO (AM/PM), SSG-EG, Channel 3 Special Mode & CSM, and prescaler (`$2D`/`$2E`/`$2F`)
  - Integrated YM2149-compatible 3-channel SSG, 6-channel ADPCM-A rhythm generator (external 8 KB ROM via `load_rhythm_rom`), and 1-channel ADPCM-B Delta-T sampler (external RAM in `no_std` or `new_with_ram()` with `alloc`)
- **Yamaha YM2149 / AY-3-8910-compatible SSG** (`feature = "ssg"`, enabled via `opn`/`opna`)
  - Standalone 3-channel tone/noise/envelope generator with unipolar `ANALOG A/B/C` outputs
- **Oki MSM6258V ADPCM** (`feature = "adpcm"`, enabled by default) — see [docs/ADPCM.md](docs/ADPCM.md)
  - 4-bit ADPCM decoder with 49-step table, 12-bit signed output, and DMA request (`DRQ`) handshake
- *(Planned: OPN2 / YM2612, etc.)*

## Utilities (`fmpack::util`)

- `ClockDivider` (`no_std`): Exact rational cycle-to-clock / cycle-to-sample accumulator
- `RationalResampler` (`no_std`): Zero-drift fixed-ratio rational stereo linear resampler
- `BiquadLpf`, `OnePoleLpf`, `DcBlocker` (`no_std`): Board-level analog reconstruction filters and AC-coupling DC blocker (including X68000 ADPCM Butterworth LPF preset)
- `StereoMixer` (`no_std`): Fixed-point Q8 stereo/mono board-level mixer with per-source gain and panning
- `RegEvent`, `SampleEvent` (`no_std`): Timestamped register and PCM level events
- `EventPlayer<C: FmChip>`, `SampleEventPlayer` (`alloc`): Sample-accurate offloaded playback with backlog skip/catch-up
- `OffloadWorker<C: FmChip>` (`std`): Dedicated background synthesis thread with buffer reuse

## Cargo Features

| Feature | Default | Description |
|---------|---------|-------------|
| `opm`   | yes     | Yamaha YM2151 (OPM) |
| `opn`   | yes     | Yamaha YM2203 (OPN, implies `ssg`) |
| `opna`  | yes     | Yamaha YM2608 (OPNA, implies `ssg`) |
| `ssg`   | via `opn`/`opna` | Yamaha YM2149 / AY-3-8910-compatible SSG |
| `adpcm` | yes     | Oki MSM6258V ADPCM |
| `alloc` | via `std` | `EventPlayer`, `SampleEventPlayer` |
| `std`   | yes     | `OffloadWorker` (implies `alloc`) |

For bare-metal / `no_std` builds:

```toml
[dependencies]
fmpack = { version = "0.1", default-features = false, features = ["opm", "opn", "adpcm"] }
```

## Example Player (`S98` / `VGM` / `VGZ`)

An example player supporting S98 (v1/v3) and VGM/VGZ register dumps for YM2203 (OPN), YM2151 (OPM), and YM2149 (SSG) is included in [examples/player.rs](examples/player.rs):

```bash
# Real-time playback (requires libasound2-dev on Linux)
cargo run --release --example player -- song.s98

# Render to 16-bit stereo WAV
cargo run --release --example player -- song.vgz --wav out.wav --loops 1
```

## License

Dual-licensed under either of:

- MIT license ([LICENSE-MIT](LICENSE-MIT))
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))

at your option.
