/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: heading.rs                              */
/*    Author: Andrew Bobay                          */
/*    Date Created: Mar 24th 2026 7:30PM            */
/*    Date Modified: Mar 24th 2026 7:30PM           */
/*    Description: Handling sensor Headings         */
/*                                                  */
/* ------------------------------------------------ */
pub struct Heading {
    angle: f64, // in Degrees, normalized to [-180, 180]
}

impl Heading {
    // --- Constructors ---

    /// Create from degrees (auto-normalizes)
    pub fn from_degrees(deg: f64) -> Self {
        Self {
            angle: Self::normalize_angle(deg),
        }
    }

    /// Create from radians
    pub fn from_radians(rad: f64) -> Self {
        Self::from_degrees(rad.to_degrees())
    }

    // --- Conversions ---

    /// Returns angle in degrees
    pub fn to_degrees(&self) -> f64 {
        self.angle
    }

    /// Returns angle in radians
    pub fn to_radians(&self) -> f64 {
        self.angle.to_radians()
    }

    /// Returns the compass cardinal/intercardinal label
    pub fn to_compass(&self) -> &'static str {
        let deg = self.angle.rem_euclid(360.0) as u32;
        match deg {
            338..=360 | 0..=22 => "N",
            23..=67 => "NE",
            68..=112 => "E",
            113..=157 => "SE",
            158..=202 => "S",
            203..=247 => "SW",
            248..=292 => "W",
            293..=337 => "NW",
            _ => "N",
        }
    }

    // --- Operations ---

    /// Normalize an angle to [-180, 180]
    pub fn normalize_angle(angle: f64) -> f64 {
        ((angle + 180.0).rem_euclid(360.0)) - 180.0
    }

    /// Add a rotation in degrees and return a new Heading
    pub fn add_angle(&self, delta: f64) -> Self {
        Self::from_degrees(self.angle + delta)
    }

    /// Shortest signed angular difference to another heading (in degrees)
    /// Positive = counterclockwise, Negative = clockwise
    pub fn angle_to(&self, other: &Heading) -> f64 {
        Self::normalize_angle(other.angle - self.angle)
    }

    /// Absolute angular distance to another heading (always positive)
    pub fn distance_to(&self, other: &Heading) -> f64 {
        self.angle_to(other).abs()
    }

    /// Check if this heading is approximately equal within a tolerance (in degrees)
    pub fn approx_eq(&self, other: &Heading, tolerance: f64) -> bool {
        self.distance_to(other) <= tolerance
    }
}
