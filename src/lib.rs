//! High-fidelity `no_std` FM, SSG, and ADPCM sound chip emulation library.
//!
//! # Features
//! - `opm` (default): Yamaha YM2151 (OPM) 8-channel 4-operator FM synthesizer
//! - `opn` (default, implies `ssg`): Yamaha YM2203 (OPN) 3-channel 4-operator FM + 3-channel SSG synthesizer
//! - `opna` (default, implies `ssg`): Yamaha YM2608 (OPNA) 6-channel FM + SSG + ADPCM-A/B synthesizer
//! - `ssg` (via `opn`/`opna`): Yamaha YM2149 / AY-3-8910-compatible 3-channel SSG core
//! - `adpcm` (default): Oki MSM6258V 4-bit ADPCM voice synthesizer
//! - `alloc`: Enables heap-backed utilities (`EventPlayer`, `SampleEventPlayer`) and `Opna::new_with_ram()`
//! - `std` (default, implies `alloc`): Enables multi-threaded `OffloadWorker`

#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;

#[cfg(feature = "std")]
extern crate std;

pub mod common;
pub mod util;

#[cfg(feature = "opm")]
pub mod opm;

#[cfg(feature = "ssg")]
pub mod ssg;

#[cfg(feature = "opn")]
pub mod opn;

#[cfg(feature = "opna")]
pub mod opna;

#[cfg(feature = "adpcm")]
pub mod adpcm;

/// Common interface implemented by FM sound chips in `fmpack`.
pub trait FmChip {
    /// Resets the chip to its power-on state.
    fn reset(&mut self);

    /// Writes `val` to register `reg` on `port`.
    ///
    /// Single-port chips such as YM2151 (OPM) use `port == 0`; dual-port chips
    /// (e.g., future OPNA / OPN2) use `port == 0` or `1`.
    fn write_reg(&mut self, port: u8, reg: u8, val: u8);

    /// Advances the chip by one native output sample and returns `(left, right)` stereo PCM.
    fn next_sample(&mut self) -> (i16, i16);

    /// Fills `out` with consecutive native stereo `(left, right)` samples.
    fn generate(&mut self, out: &mut [(i16, i16)]) {
        for dst in out {
            *dst = self.next_sample();
        }
    }

    /// Fills `out` with consecutive interleaved `[L, R, L, R, ...]` stereo samples.
    fn generate_interleaved(&mut self, out: &mut [i16]) {
        for frame in out.chunks_exact_mut(2) {
            let (l, r) = self.next_sample();
            frame[0] = l;
            frame[1] = r;
        }
    }
}
