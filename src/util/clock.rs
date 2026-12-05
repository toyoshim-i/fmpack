//! Exact rational clock/cycle divider (`no_std`).

/// Computes the greatest common divisor of `a` and `b`.
pub const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a
}

/// Accumulates input clock ticks (e.g. CPU cycles) and emits exact output ticks
/// (e.g. sound-chip master clocks or native audio samples) at ratio `out_rate / in_rate`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockDivider {
    num: u64,
    den: u64,
    acc: u64,
}

impl ClockDivider {
    /// Creates a divider converting ticks from `in_rate` Hz to `out_rate` Hz.
    ///
    /// # Panics
    /// Panics if `in_rate == 0`.
    pub const fn new(out_rate: u64, in_rate: u64) -> Self {
        assert!(in_rate > 0, "in_rate must be non-zero");
        let g = gcd(out_rate, in_rate);
        Self {
            num: out_rate / g,
            den: in_rate / g,
            acc: 0,
        }
    }

    /// Resets the fractional remainder accumulator to zero.
    #[inline]
    pub fn reset(&mut self) {
        self.acc = 0;
    }

    /// Advances by `in_ticks` input ticks and returns the exact number of output ticks elapsed.
    #[inline]
    pub fn advance(&mut self, in_ticks: u64) -> u64 {
        let total = self.acc + in_ticks * self.num;
        let out = total / self.den;
        self.acc = total % self.den;
        out
    }

    /// Returns the reduced rational ratio `(num, den)`.
    #[inline]
    pub const fn ratio(&self) -> (u64, u64) {
        (self.num, self.den)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn x68000_10mhz_to_opm_4mhz_and_62500hz_are_exact() {
        let mut to_opm_clk = ClockDivider::new(4_000_000, 10_000_000);
        assert_eq!(to_opm_clk.ratio(), (2, 5));
        // 80 cycles at 10 MHz = 32 OPM clocks (Busy duration)
        assert_eq!(to_opm_clk.advance(80), 32);
        // 160 cycles at 10 MHz = 64 OPM clocks (1 native sample)
        assert_eq!(to_opm_clk.advance(160), 64);

        let mut to_samples = ClockDivider::new(62_500, 10_000_000);
        assert_eq!(to_samples.ratio(), (1, 160));
        assert_eq!(to_samples.advance(159), 0);
        assert_eq!(to_samples.advance(1), 1);
        assert_eq!(to_samples.advance(160 * 10), 10);
    }
}
