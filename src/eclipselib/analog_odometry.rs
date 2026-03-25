/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: odometry.rs                             */
/*    Author: Andrew Bobay                          */
/*    Date Created: Oct 21st 2025 11:20AM           */
/*    Date Modified: Feb 16th 2026 5:30PM           */
/*    Description: Eclipselib Odometry              */
/*                 definitions                      */
/*                                                  */
/* ------------------------------------------------ */
use vexide::{
    math::Angle,
    prelude::*,
    smart::{PortError, imu::InertialError},
};

use crate::eclipselib;

pub struct AnalogOdometry {
    rotation_back: RotationSensor,
    rotation_front: RotationSensor,
    inertial: InertialSensor,

    // Position tracking
    x: f64, // Global X position (inches)
    y: f64, // Global Y position (inches)

    // Previous sensor readings for delta calculations
    prev_back: f64,    // Previous back tracking wheel position (radians)
    prev_front: f64,   // Previous front tracking wheel position (radians)
    prev_heading: f64, // Previous heading (radians)

    // Robot dimensions
    back_offset: f64,  // Distance from tracking center to back wheel (inches)
    front_offset: f64, // Distance from tracking center to front wheel (inches)

    // Wheel specifications
    wheel_diameter: f64, // Tracking wheel diameter (inches)
}

#[allow(unused)]
impl AnalogOdometry {
    pub fn new(
        rotation_back: RotationSensor,
        rotation_front: RotationSensor,
        inertial: InertialSensor,
        back_offset: f64,
        front_offset: f64,
        wheel_diameter: f64,
    ) -> Self {
        Self {
            rotation_back,
            rotation_front,
            inertial,
            x: 0.0,
            y: 0.0,
            prev_back: 0.0,
            prev_front: 0.0,
            prev_heading: 0.0,
            back_offset,
            front_offset,
            wheel_diameter,
        }
    }

    /// Updates the robot's global position based on sensor readings
    pub fn update_position(&mut self) -> Result<(), Box<dyn core::error::Error>> {
        // Get current sensor readings
        let current_back = self.rotation_back.position()?.as_radians();
        let current_front = self.rotation_front.position()?.as_radians();
        let current_heading = self.inertial.heading()?.as_radians();

        // Calculate change in sensor values (deltas)
        let delta_back = current_back - self.prev_back;
        let delta_front = current_front - self.prev_front;
        let delta_heading = current_heading - self.prev_heading;

        // Convert wheel rotations to linear distance traveled
        let wheel_radius = self.wheel_diameter / 2.0;
        let delta_back_distance = delta_back * wheel_radius;
        let delta_front_distance = delta_front * wheel_radius;

        // Calculate local offset (how much the robot moved sideways and forward in its own frame)
        let local_x_offset = if delta_heading.abs() < 1e-6 {
            // If heading change is negligible, use simple calculation
            delta_front_distance
        } else {
            // Arc calculation for curved motion
            2.0 * (delta_front_distance / delta_heading) * (delta_heading / 2.0).sin()
        };

        let local_y_offset = if delta_heading.abs() < 1e-6 {
            // If heading change is negligible, use simple calculation
            delta_back_distance
        } else {
            // Arc calculation for curved motion
            2.0 * (delta_back_distance / delta_heading) * (delta_heading / 2.0).sin()
        };

        // Calculate average orientation during the movement
        let avg_heading = self.prev_heading + (delta_heading / 2.0);

        // Convert local offsets to global coordinate system
        let global_x_offset =
            local_x_offset * avg_heading.cos() - local_y_offset * avg_heading.sin();
        let global_y_offset =
            local_x_offset * avg_heading.sin() + local_y_offset * avg_heading.cos();

        // Update global position
        self.x += global_x_offset;
        self.y += global_y_offset;

        // Store current readings as previous for next iteration
        self.prev_back = current_back;
        self.prev_front = current_front;
        self.prev_heading = current_heading;

        Ok(())
    }

    /// Returns the current X position (inches)
    pub fn get_x(&self) -> f64 {
        self.x
    }

    /// Returns the current Y position (inches)
    pub fn get_y(&self) -> f64 {
        self.y
    }

    /// Returns the current position as a tuple (x, y)
    pub fn get_position(&self) -> (f64, f64) {
        (self.x, self.y)
    }

    /// Returns the current position as a Spline (maps x->west, y->north)
    pub fn get_position_as_spline(&self) -> eclipselib::spline::Spline {
        eclipselib::spline::spline(self.y, self.x, 0.0)
    }

    /// Sets the robot's position manually
    pub fn set_position(&mut self, x: f64, y: f64) {
        self.x = x;
        self.y = y;
    }

    /// Sets the robot's position from a Spline (maps west->x, north->y)
    pub fn set_position_from_spline(&mut self, spline: &eclipselib::spline::Spline) {
        self.x = spline.west();
        self.y = spline.north();
    }

    pub fn get_heading(&mut self) -> Result<Angle, InertialError> {
        self.inertial.heading()
    }

    pub fn get_back_position(&mut self) -> Result<Angle, PortError> {
        self.rotation_back.position()
    }

    pub fn get_front_position(&mut self) -> Result<Angle, PortError> {
        self.rotation_front.position()
    }

    /// Resets all sensors and position tracking to zero
    pub fn reset(&mut self) {
        let _ = self.rotation_back.set_position(Angle::from_degrees(0.0));
        let _ = self.rotation_front.set_position(Angle::from_degrees(0.0));
        let _ = self.inertial.set_heading(Angle::from_degrees(0.0));

        // Reset position tracking
        self.x = 0.0;
        self.y = 0.0;
        self.prev_back = 0.0;
        self.prev_front = 0.0;
        self.prev_heading = 0.0;
    }
}
