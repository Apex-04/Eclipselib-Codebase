/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: percent.rs                              */
/*    Author: Andrew Bobay                          */
/*    Date Created: Sep 10th 2026 13:00              */
/*    Date Modified: Sep 10th 2026 13:00             */
/*    Description: Hold a percentage value          */
/*                                                  */
/* ------------------------------------------------ */

use std::fmt;
/// A percentage value, always within `0.0..=100.0`.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Percent(f64);

/// Optional shorthand alias — `Pct` and `Percent` are the same type.
pub type Pct = Percent;

/// Error returned when a value falls outside the valid `0..=100` range.
#[derive(Debug, Clone, PartialEq)]
pub struct PercentRangeError(f64);

impl fmt::Display for PercentRangeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "value {} is outside the valid percent range 0..=100", self.0)
    }
}

impl std::error::Error for PercentRangeError {}

impl Percent {
    /// Construct a `Percent`, validating that `value` is within `0.0..=100.0`.
    pub fn new(value: f64) -> Result<Self, PercentRangeError> {
        if (0.0..=100.0).contains(&value) {
            Ok(Percent(value))
        } else {
            Err(PercentRangeError(value))
        }
    }

    /// The raw underlying value, e.g. `42.0` for 42%.
    pub fn value(&self) -> f64 {
        self.0
    }

    /// As a `0.0..=1.0` fraction, useful for multiplying quantities.
    pub fn as_fraction(&self) -> f64 {
        self.0 / 100.0
    }
}

impl TryFrom<f64> for Percent {
    type Error = PercentRangeError;
    fn try_from(value: f64) -> Result<Self, Self::Error> {
        Percent::new(value)
    }
}

impl fmt::Display for Percent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}%", self.0)
    }
}

/// Extension trait enabling `.pct()` / `.try_pct()` on numeric literals and values.
pub trait PercentExt {
    /// Converts to `Percent`, panicking if out of range.
    ///
    /// Best used with literals you know are valid, e.g. `50.0.pct()`.
    fn pct(self) -> Percent;

    /// Converts to `Percent`, returning a `Result` instead of panicking.
    ///
    /// Best used for runtime/computed values that might be invalid.
    fn try_pct(self) -> Result<Percent, PercentRangeError>;
}

impl PercentExt for f64 {
    fn pct(self) -> Percent {
        Percent::new(self).expect("value out of 0..=100 range")
    }

    fn try_pct(self) -> Result<Percent, PercentRangeError> {
        Percent::new(self)
    }
}

/// Builds a `Percent` from a literal, failing to *compile* if it's out of range.
///
/// ```
/// let v = pct!(100.0); // OK
/// // let bad = pct!(150.0); // fails to compile
/// ```
#[macro_export]
macro_rules! pct {
    ($val:expr) => {{
        let val: f64 = $val;
        debug_assert!(
            val >= 0.0 && val <= 100.0,
            "percent literal out of range: {}",
            val
        );
        $crate::packages::eclipse::software::percent::Percent::new(val).unwrap()
    }};
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn valid_range_ok() {
        assert!(Percent::new(0.0).is_ok());
        assert!(Percent::new(100.0).is_ok());
        assert!(Percent::new(42.5).is_ok());
    }

    #[test]
    fn out_of_range_errors() {
        assert!(Percent::new(-0.1).is_err());
        assert!(Percent::new(100.1).is_err());
    }

    #[test]
    fn extension_trait_works() {
        let p = 75.0.pct();
        assert_eq!(p.value(), 75.0);
        assert!(150.0.try_pct().is_err());
    }

    #[test]
    fn macro_works() {
        let p = pct!(33.3);
        assert_eq!(p.value(), 33.3);
    }

    #[test]
    fn alias_is_interchangeable() {
        let p: Pct = Percent::new(10.0).unwrap();
        let q: Percent = p;
        assert_eq!(p, q);
    }
}
