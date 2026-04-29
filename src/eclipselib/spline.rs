/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: spline.rs                               */
/*    Author: Andrew Bobay                          */
/*    Date Created: Sep 23rd 2025 12:00PM           */
/*    Date Modified: Apr 29th 2026 8:30AM           */
/*    Description: Spline Movement System           */
/*                                                  */
/* ------------------------------------------------ */
use core::f64::consts::PI;

// Spline Coordinate are based on Red alliance, Right corner
pub struct Spline {
    north: f64, // Towards blue alliance
    west: f64,  // Towards Head Ref station
    up: f64,    // Vertical position (Unused in Vex Override)
    // Previous position for velocity/derivative calculation
    previous_north: f64,
    previous_west: f64,
    previous_up: f64,
}

#[allow(unused)]
impl Spline {
    pub fn new(north: f64, west: f64, up: f64) -> Self {
        Self {
            north,
            west,
            up,
            previous_north: north,
            previous_west: west,
            previous_up: up,
        }
    }

    /// Create a Spline from polar coordinates (2D, up = 0)
    /// `radius` is distance from origin, `theta` is angle in radians
    /// 0 = north (towards blue alliance), increases counter-clockwise towards west
    pub fn from_polar(radius: f64, theta: f64) -> Self {
        let north = radius * theta.cos();
        let west = radius * theta.sin();
        Self::new(north, west, 0.0)
    }

    /// Convert current 2D position to polar coordinates
    /// Returns `(radius, theta)` where theta is in radians,
    /// 0 = north, increasing counter-clockwise towards west
    pub fn to_polar(&self) -> (f64, f64) {
        let radius = (self.north.powi(2) + self.west.powi(2)).sqrt();
        let theta = self.west.atan2(self.north);
        (radius, theta)
    }

    /// Update position using polar coordinates (2D, up unchanged)
    /// Returns the Cartesian velocity `(delta_north, delta_west, delta_up)`
    pub fn update_polar(&mut self, radius: f64, theta: f64) -> (f64, f64, f64) {
        let north = radius * theta.cos();
        let west = radius * theta.sin();
        self.update(north, west, self.up)
    }

    pub fn update(&mut self, north: f64, west: f64, up: f64) -> (f64, f64, f64) {
        let delta_north = north - self.north;
        let delta_west = west - self.west;
        let delta_up = up - self.up;
        self.previous_north = self.north;
        self.previous_west = self.west;
        self.previous_up = self.up;
        self.north = north;
        self.west = west;
        self.up = up;
        (delta_north, delta_west, delta_up)
    }
    pub fn position(&self) -> (f64, f64, f64) {
        (self.north, self.west, self.up)
    }
    pub fn previous_position(&self) -> (f64, f64, f64) {
        (self.previous_north, self.previous_west, self.previous_up)
    }
    pub fn west(&self) -> f64 {
        self.west
    }
    pub fn north(&self) -> f64 {
        self.north
    }
    pub fn up(&self) -> f64 {
        self.up
    }
    pub fn distance_to(&self, other: &Spline) -> f64 {
        let north_diff = other.north - self.north;
        let west_diff = other.west - self.west;
        (north_diff.powi(2) + west_diff.powi(2)).sqrt()
    }
    pub fn angle_to(&self, other: &Spline) -> f64 {
        let north_diff = other.north - self.north;
        let west_diff = other.west - self.west;
        north_diff.atan2(west_diff)
    }
    pub fn is_near(&self, other: &Spline, tolerance: f64) -> bool {
        self.distance_to(other) < tolerance
    }
}

pub fn spline(north: f64, west: f64, up: f64) -> Spline {
    Spline::new(north, west, up)
}

/// Convenience constructor: create a Spline from 2D polar coordinates
pub fn spline_polar(radius: f64, theta: f64) -> Spline {
    Spline::from_polar(radius, theta)
}
