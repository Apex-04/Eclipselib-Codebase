// THIS IS INTENTIONALLY DEAD CODE
// it is here for referernce while I implement the new drivetrain code

/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: x-drive.rs                              */
/*    Author: Andrew Bobay                          */
/*    Date Created: Mar 8th 2026 9:00PM             */
/*    Date Modified: Mar 8th 2026 9:00PM            */
/*    Description: X-Drive                          */
/*                                                  */
/* ------------------------------------------------ */

use vexide::{controller::ControllerState, prelude::*, smart::PortError};

use crate::eclipselib;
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
        let forward = controller_state.right_stick.y();
        let strafe = controller_state.right_stick.x();
        let turn = controller_state.left_stick.x();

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
        self.position.is_near(target, tolerance)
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
