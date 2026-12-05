//! Utility building blocks for driving FM/ADPCM chips in emulators and audio pipelines.

pub mod clock;
pub mod event;
pub mod resampler;

#[cfg(feature = "std")]
pub mod offload;

pub use clock::{gcd, ClockDivider};
pub use event::{RegEvent, SampleEvent};
pub use resampler::RationalResampler;

#[cfg(feature = "alloc")]
pub use event::{EventPlayer, SampleEventPlayer};

#[cfg(feature = "std")]
pub use offload::OffloadWorker;
