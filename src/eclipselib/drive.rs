/* ------------------------------------------------ */
/*                                                  */
/*    Project: vexide-eclipselib                    */
/*    File: drive.rs                                */
/*    Author: Andrew Bobay                          */
/*    Date Created: Oct 21st 2025 11:20AM           */
/*    Date Modified: Feb 16th 2025 5:30PM           */
/*    Description: Eclipselib smart drivetrain      */
/*                 definitions                      */
/*                                                  */
/* ------------------------------------------------ */

use vexide::{controller::ControllerState, prelude::*, smart::PortError};

use crate::eclipselib;
/// Base structure containing common tank drive components
pub struct TankDriveBase {
    pub left_drive: eclipselib::motor::MotorGroup,
    pub right_drive: eclipselib::motor::MotorGroup,
    pub gear_ratio: f64,
    pub wheel_size: f64,
    pub gear_set: Gearset,
}

impl TankDriveBase {
    pub fn new(
        left_drive: eclipselib::motor::MotorGroup,
        right_drive: eclipselib::motor::MotorGroup,
        gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
    ) -> Self {
        Self {
            left_drive,
            right_drive,
            gear_ratio,
            wheel_size,
            gear_set,
        }
    }

    /// Operator control drive using controller input
    pub fn opc_drive(&mut self, controller_state: ControllerState) {
        // Get joystick values
        let left_y = controller_state.left_stick.y();
        let right_y = controller_state.right_stick.y();

        // Set motor voltages based on joystick input
        let _ = self.left_drive.set_voltage((left_y * 12000.0));
        let _ = self.right_drive.set_voltage((right_y * 12000.0));
    }

    /// Set motor voltages directly (used by PID controllers)
    pub fn set_voltages(&mut self, left_voltage: f64, right_voltage: f64) -> Result<(), PortError> {
        let left_clamped = left_voltage.clamp(-12000.0, 12000.0);
        let right_clamped = right_voltage.clamp(-12000.0, 12000.0);

        self.left_drive.set_voltage(left_clamped)?;
        self.right_drive.set_voltage(right_clamped)?;

        Ok(())
    }

    /// Stop all motors
    pub fn stop(&mut self) -> Result<(), PortError> {
        self.left_drive.set_voltage(0.0)?;
        self.right_drive.set_voltage(0.0)?;
        Ok(())
    }
}

/// Simple tank drive with basic motor control
pub struct SimpleDrive {
    base: TankDriveBase,
    inertial: InertialSensor,
    forward_pid: eclipselib::pid::PIDController,
    turn_pid: eclipselib::pid::PIDController,
}

/// Advanced tank drive with odometry capabilities
pub struct OdomDrive {
    base: TankDriveBase,
    odom: eclipselib::odometry::Odometry,

    // Separate PIDs for different control axes
    forward_pid: eclipselib::pid::PIDController,
    turn_pid: eclipselib::pid::PIDController,
}

impl SimpleDrive {
    pub fn new(
        left_drive: eclipselib::motor::MotorGroup,
        right_drive: eclipselib::motor::MotorGroup,
        gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
        inertial: InertialSensor,
        forward_pid: eclipselib::pid::PIDController,
        turn_pid: eclipselib::pid::PIDController,
    ) -> Self {
        Self {
            base: TankDriveBase::new(left_drive, right_drive, gear_ratio, wheel_size, gear_set),
            inertial,
            forward_pid,
            turn_pid,
        }
    }

    pub fn opc_drive(&mut self, controller_state: ControllerState) {
        self.base.opc_drive(controller_state);
    }

    /// Drive forward a specific distance using PID control
    pub fn drive_to(&mut self, distance: f64) -> Result<(), Box<dyn core::error::Error>> {
        // Get initial motor positions
        let initial_left = self.base.left_drive.position()? as f64;
        let initial_right = self.base.right_drive.position()? as f64;

        // Calculate target positions
        let target_position = distance; // Simplified - you'd convert based on wheel_size and gear_ratio

        // Get current average position
        let current_left = self.base.left_drive.position()? as f64;
        let current_right = self.base.right_drive.position()? as f64;
        let current_avg = ((current_left - initial_left) + (current_right - initial_right)) / 2.0;

        // Use PID to calculate output
        self.forward_pid.set_target(target_position);
        let output = self.forward_pid.calculate(current_avg);

        // Apply to both sides
        self.base.set_voltages(output, output)?;

        Ok(())
    }

    /// Turn to a specific angle using PID control
    pub fn turn_to(&mut self, target_angle: f64) -> Result<(), Box<dyn core::error::Error>> {
        let current_heading = self.inertial.heading()?.as_degrees();

        // Normalize the angle error
        let angle_error =
            eclipselib::spline::normalize_angle((target_angle - current_heading).to_radians())
                .to_degrees();

        // Use PID to calculate turn output
        self.turn_pid.set_target(0.0);
        let turn_output = self.turn_pid.calculate(-angle_error);

        // Apply differential to motors (left opposite of right)
        self.base.set_voltages(turn_output, -turn_output)?;

        Ok(())
    }

    /// Reset PIDs when starting a new movement
    pub fn reset_pids(&mut self) {
        self.forward_pid.reset();
        self.turn_pid.reset();
    }

    /// Check if at target distance (within tolerance)
    pub fn at_distance_target(
        &self,
        target: f64,
        tolerance: f64,
    ) -> Result<bool, Box<dyn core::error::Error>> {
        let current_left = self.base.left_drive.position()? as f64;
        let current_right = self.base.right_drive.position()? as f64;
        let current_avg = (current_left + current_right) / 2.0;

        Ok((target - current_avg).abs() < tolerance)
    }
}

impl OdomDrive {
    pub fn new(
        left_drive: eclipselib::motor::MotorGroup,
        right_drive: eclipselib::motor::MotorGroup,
        gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
        odom: eclipselib::odometry::Odometry,
        forward_pid: eclipselib::pid::PIDController,
        turn_pid: eclipselib::pid::PIDController,
    ) -> Self {
        Self {
            base: TankDriveBase::new(left_drive, right_drive, gear_ratio, wheel_size, gear_set),
            odom,
            forward_pid,
            turn_pid,
        }
    }

    pub fn opc_drive(&mut self, controller_state: ControllerState) {
        self.base.opc_drive(controller_state);

        // Update odometry with current motor positions
        let _ = self.odom.update_position();
    }

    /// Drive to a target spline coordinate using odometry and PID
    pub fn drive_to_spline(
        &mut self,
        target: &eclipselib::spline::Spline,
        target_heading: f64,
    ) -> Result<(), Box<dyn core::error::Error>> {
        // Update odometry to get current position
        self.odom.update_position()?;

        // Get current state from odometry as a spline
        let current_position = self.odom.get_position_as_spline();
        let current_heading = self.odom.get_heading()?.as_radians();

        // Calculate position errors in global frame
        let global_north_error = target.north() - current_position.north();
        let global_west_error = target.west() - current_position.west();

        // Convert global errors to robot's local frame
        // North error is forward/backward, West error is left/right
        let local_forward_error =
            global_north_error * current_heading.cos() + global_west_error * current_heading.sin();

        // Calculate heading error and normalize
        let heading_error = eclipselib::spline::normalize_angle(target_heading - current_heading);

        // Use PIDs to calculate control outputs
        self.forward_pid.set_target(0.0); // Target is 0 error
        self.turn_pid.set_target(0.0);

        let forward_output = self.forward_pid.calculate(-local_forward_error);
        let turn_output = self.turn_pid.calculate(-heading_error);

        // For tank drive: combine forward and turn
        let left_power = forward_output + turn_output;
        let right_power = forward_output - turn_output;

        // Apply to motors using base method
        self.base.set_voltages(left_power, right_power)?;

        Ok(())
    }

    /// Check if the robot has reached the target spline (within tolerance)
    pub fn at_target_spline(
        &self,
        target: &eclipselib::spline::Spline,
        position_tolerance: f64,
    ) -> bool {
        let current_position = self.odom.get_position_as_spline();
        current_position.near(target, position_tolerance)
    }

    /// Get the current position as a spline
    pub fn get_position_spline(&self) -> eclipselib::spline::Spline {
        self.odom.get_position_as_spline()
    }

    /// Set the initial position using a spline
    pub fn set_position_spline(&mut self, position: &eclipselib::spline::Spline) {
        self.odom.set_position_from_spline(position);
    }

    /// Reset PIDs when starting a new movement
    pub fn reset_pids(&mut self) {
        self.forward_pid.reset();
        self.turn_pid.reset();
    }

    /// Stop all motors
    pub fn stop(&mut self) -> Result<(), PortError> {
        self.base.stop()
    }

    pub fn drive_to(&mut self, distance: f64) {
        // TODO: Implement odometry-based PID control to drive to distance
    }
}

pub struct XDrive {
    pub east_drive: eclipselib::motor::MotorGroup, // Front Left && Back Right
    pub west_drive: eclipselib::motor::MotorGroup, // Front Right && Back Left
    pub gear_ratio: f64,
    pub wheel_size: f64,
    pub gear_set: Gearset,
    pub position: eclipselib::spline::Spline,

    // PIDs for autonomous control
    pub forward_pid: eclipselib::pid::PIDController,
    pub strafe_pid: eclipselib::pid::PIDController,
    pub turn_pid: eclipselib::pid::PIDController,
}

#[allow(unused)]
impl XDrive {
    pub fn new(
        east_drive: eclipselib::motor::MotorGroup,
        west_drive: eclipselib::motor::MotorGroup,
        gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
        forward_pid: eclipselib::pid::PIDController,
        strafe_pid: eclipselib::pid::PIDController,
        turn_pid: eclipselib::pid::PIDController,
    ) -> Self {
        Self {
            east_drive,
            west_drive,
            gear_ratio,
            wheel_size,
            gear_set,
            position: eclipselib::spline::spline(0.0, 0.0, 0.0),
            forward_pid,
            strafe_pid,
            turn_pid,
        }
    }

    pub fn opc_drive(&mut self, controller_state: ControllerState) {
        let forward = controller_state.left_stick.y();
        let strafe = controller_state.left_stick.x();
        let turn = controller_state.right_stick.x();

        // X-Drive kinematics
        let east_power = forward + strafe + turn;
        let west_power = forward - strafe - turn;

        let _ = self.east_drive.set_voltage((east_power * 12000.0));
        let _ = self.west_drive.set_voltage((west_power * 12000.0));
    }

    pub fn drive_to_coordinates(
        &mut self,
        target: &eclipselib::spline::Spline,
    ) -> Result<(), Box<dyn core::error::Error>> {
        // Calculate errors
        let north_error = target.north() - self.position.north();
        let west_error = target.west() - self.position.west();

        // Use PIDs to calculate outputs
        self.forward_pid.set_target(0.0);
        self.strafe_pid.set_target(0.0);

        let forward_output = self.forward_pid.calculate(-north_error);
        let strafe_output = self.strafe_pid.calculate(-west_error);

        // X-Drive kinematics
        let east_power = forward_output + strafe_output;
        let west_power = forward_output - strafe_output;

        // Clamp and apply
        let east_voltage = east_power.clamp(-12000.0, 12000.0);
        let west_voltage = west_power.clamp(-12000.0, 12000.0);

        self.east_drive.set_voltage(east_voltage)?;
        self.west_drive.set_voltage(west_voltage)?;

        Ok(())
    }

    /// Check if at target
    pub fn at_target(&self, target: &eclipselib::spline::Spline, tolerance: f64) -> bool {
        self.position.near(target, tolerance)
    }

    /// Update position (would use odometry in real implementation)
    pub fn update_position(&mut self, north: f64, west: f64) {
        self.position.update(north, west, 0.0);
    }

    /// Reset PIDs
    pub fn reset_pids(&mut self) {
        self.forward_pid.reset();
        self.strafe_pid.reset();
        self.turn_pid.reset();
    }

    /// Stop all motors
    pub fn stop(&mut self) -> Result<(), PortError> {
        self.east_drive.set_voltage(0.0)?;
        self.west_drive.set_voltage(0.0)?;
        Ok(())
    }
}
