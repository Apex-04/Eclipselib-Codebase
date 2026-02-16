/* ------------------------------------------------ */
/*                                                  */
/*    Project: vexide-eclipselib                    */
/*    File: spline.rs                               */
/*    Author: Andrew Bobay                          */
/*    Date Created: Sep 23rd 2025 12:00PM           */
/*    Date Modified: Feb 16th 2025 5:30PM           */
/*    Description: Spline Movement System           */
/*                                                  */
/* ------------------------------------------------ */

use core::f64::consts::PI;

// Spline Coordinate are based on Red alliance, Right corner
pub struct Spline {
    north: f64, // Towards blue alliance
    west: f64,  // Towards Head Ref station
    up: f64,    // Vertical position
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

    /// Update the spline position and return the change (velocity)
    pub fn update(&mut self, north: f64, west: f64, up: f64) -> (f64, f64, f64) {
        // Calculate change in position
        let delta_north = north - self.north;
        let delta_west = west - self.west;
        let delta_up = up - self.up;
        // Store previous position
        self.previous_north = self.north;
        self.previous_west = self.west;
        self.previous_up = self.up;
        // Update current position
        self.north = north;
        self.west = west;
        self.up = up;
        // Return velocity (change in position)
        (delta_north, delta_west, delta_up)
    }

    /// Get current position
    pub fn position(&self) -> (f64, f64, f64) {
        (self.north, self.west, self.up)
    }

    /// Get previous position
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

    /// Calculate the 2D distance to another spline (ignoring up/vertical)
    pub fn distance_to(&self, other: &Spline) -> f64 {
        let north_diff = other.north - self.north;
        let west_diff = other.west - self.west;
        (north_diff.powi(2) + west_diff.powi(2)).sqrt()
    }

    /// Calculate the 3D distance to another spline
    pub fn distance_to_3d(&self, other: &Spline) -> f64 {
        let north_diff = other.north - self.north;
        let west_diff = other.west - self.west;
        let up_diff = other.up - self.up;
        (north_diff.powi(2) + west_diff.powi(2) + up_diff.powi(2)).sqrt()
    }

    /// Calculate the angle (heading) from this spline to another
    /// Returns angle in radians, 0 = north, increases clockwise
    pub fn angle_to(&self, other: &Spline) -> f64 {
        let north_diff = other.north - self.north;
        let west_diff = other.west - self.west;
        north_diff.atan2(west_diff)
    }

    /// Check if this spline is within tolerance of another spline (2D)
    pub fn near(&self, other: &Spline, tolerance: f64) -> bool {
        self.distance_to(other) < tolerance
    }
}

/// Normalize an angle to the range [-π, π]
pub fn normalize_angle(angle: f64) -> f64 {
    ((angle + PI) % (2.0 * PI)) - PI
}

pub fn spline(north: f64, west: f64, up: f64) -> Spline {
    Spline::new(north, west, up)
}
