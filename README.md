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
- **Oki MSM6258V ADPCM** (`feature = "adpcm"`, enabled by default) — see [docs/ADPCM.md](docs/ADPCM.md)
  - 4-bit ADPCM decoder with 49-step table, 12-bit signed output, and DMA request (`DRQ`) handshake
  - `BiquadLpf` / `AdpcmLpf` 2nd-order Direct Form II Transposed Butterworth reconstruction filter
- *(Planned: OPN / YM2203, OPNA / YM2608, OPN2 / YM2612, etc.)*

## Utilities (`fmpack::util`)

- `ClockDivider` (`no_std`): Exact rational cycle-to-clock / cycle-to-sample accumulator
- `RationalResampler` (`no_std`): Zero-drift fixed-ratio rational stereo linear resampler
- `RegEvent`, `SampleEvent` (`no_std`): Timestamped register and PCM level events
- `EventPlayer<C: FmChip>`, `SampleEventPlayer` (`alloc`): Sample-accurate offloaded playback with backlog skip/catch-up
- `OffloadWorker<C: FmChip>` (`std`): Dedicated background synthesis thread with buffer reuse

## Cargo Features

| Feature | Default | Description |
|---------|---------|-------------|
| `opm`   | yes     | Yamaha YM2151 (OPM) |
| `adpcm` | yes     | Oki MSM6258V ADPCM + `BiquadLpf` |
| `alloc` | via `std` | `EventPlayer`, `SampleEventPlayer` |
| `std`   | yes     | `OffloadWorker` (implies `alloc`) |

For bare-metal / `no_std` builds:

```toml
[dependencies]
fmpack = { version = "0.1", default-features = false, features = ["opm", "adpcm"] }
```

## License

Dual-licensed under either of:

- MIT license ([LICENSE-MIT](LICENSE-MIT))
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))

at your option.
