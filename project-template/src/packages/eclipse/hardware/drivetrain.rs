/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: drivetain.rs                            */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Dec 7th 2026 10:50             */
/*    Description: Drivetrains                      */
/*                                                  */
/* ------------------------------------------------ */
// src/packages/eclipse/hardware/drivetrain.rs

/* Modules and SubModules
 * Drivetrain: the obstantiated object
 * Individual Type Kinematics: Holds the MotorGroups used on the Drivetrain functions passed into the drivetrain will be pushed to the Kinematics Portion automatically
 */

/* Example Implementation
 * Important Note: it is recommended not to use exp motors on the drivetrain
* let mut drivetrain = Drivetrain::new(
    TankKinematics::new(left_motors, right_motors, None),
    60.0 / 42.0, // external gear ratio (motor turns per wheel turn)
    3.25,        // wheel diameter in inches
    gear_set,
);
drivetrain.set_track_width(12.5); // inches, needed for turn_for
drivetrain.drive_for(24.0, Direction::Forward).await?;
drivetrain.turn_for(90.0).await?; // positive is clockwise
*/

use core::{f64::consts::PI, time::Duration};
use std::time::Instant;

use vexide::{
    controller::ControllerState,
    math::{Angle, Direction, Direction::Forward},
    prelude::*,
    smart::motor::BrakeMode::{self, Coast},
};

use crate::packages::eclipse::{
    hardware::motor_group::MotorGroup,
    software::{measurements::inches_to_degrees, pid::PIDController, spline::Spline},
};

// Tuning for drive_for and turn_for
const AUTO_MAX_VOLTS: f64 = 12.0;
const AUTO_MIN_VOLTS: f64 = 1.5; // Lowest voltage that still moves the robot
const AUTO_KP: f64 = 0.05; // Volts per degree of error
const AUTO_TOLERANCE_DEG: f64 = 10.0; // Motor degrees. About 0.2 inches on 3.25 in wheels
const AUTO_SETTLE_TIME: Duration = Duration::from_millis(150);
const AUTO_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveError {
    /// This drive style can't do drive or turn moves yet
    Unsupported,
    /// Call set_track_width before turn_for
    MissingTrackWidth,
}

// Which movement a closed loop is controlling
enum Axis {
    Drive,
    Turn,
}

// ── The part that differs between drive styles:
// how motor inputs get computed from stick input / desired heading/distance.
pub trait Kinematics {
    /// Set to true if the drive style can run drive and turn moves
    const SUPPORTS_AUTO: bool = false;

    fn opc_drive(&mut self, state: &ControllerState);
    fn stop(&mut self);
    fn set_voltage(&mut self, voltage: f64);

    /// Spin the robot in place. Positive is clockwise.
    fn turn_voltage(&mut self, _volts: f64) {}
    /// Set the wheel positions back to zero
    fn reset_encoders(&mut self) {}
    /// Straight distance since the last reset, in motor degrees. Forward is positive.
    fn drive_travel(&self) -> f64 {
        0.0
    }
    /// Turn amount since the last reset, in motor degrees. Clockwise is positive.
    fn turn_travel(&self) -> f64 {
        0.0
    }

    // fn turn_to(&mut self, target_heading: Angle);
    // fn drive_to(&mut self, target: Spline);
}

pub struct TankKinematics {
    left: MotorGroup,
    right: MotorGroup,
    left_drive_bool: bool,
    right_drive_bool: bool,
    motor_controller: Option<PIDController>,
}

impl TankKinematics {
    pub fn new(
        left: MotorGroup,
        right: MotorGroup,
        motor_controller: Option<PIDController>,
    ) -> Self {
        Self {
            left,
            right,
            left_drive_bool: false,
            right_drive_bool: false,
            motor_controller,
        }
    }
}

impl Kinematics for TankKinematics {
    const SUPPORTS_AUTO: bool = true;

    fn opc_drive(&mut self, controller_state: &ControllerState) {
        // Stick values are -1.0 to 1.0. Deadzone is 5 percent.
        const DEADZONE: f64 = 0.05;
        const MAX_VOLTAGE: f64 = 12.0;

        // Arcade drive (axis 3 and 1)
        let axis3 = controller_state.left_stick.y();
        let axis1 = controller_state.right_stick.x();

        let right_drive_speed = axis3 - axis1;
        let left_drive_speed = axis3 + axis1;

        // Right side
        if right_drive_speed.abs() < DEADZONE {
            if self.right_drive_bool {
                self.right.stop(Some(BrakeMode::Coast));
                self.right_drive_bool = false;
            }
            // else: already stopped, leave it alone
        } else {
            self.right_drive_bool = true;
            let volts = (right_drive_speed * MAX_VOLTAGE).clamp(-MAX_VOLTAGE, MAX_VOLTAGE);
            self.right.set_voltage(volts);
        }

        // Left side
        if left_drive_speed.abs() < DEADZONE {
            if self.left_drive_bool {
                self.left.stop(Some(BrakeMode::Coast));
                self.left_drive_bool = false;
            }
        } else {
            self.left_drive_bool = true;
            let volts = (left_drive_speed * MAX_VOLTAGE).clamp(-MAX_VOLTAGE, MAX_VOLTAGE);
            self.left.set_voltage(volts);
        }
    }

    fn stop(&mut self) {
        self.left.stop(Some(BrakeMode::Coast));
        self.right.stop(Some(BrakeMode::Coast));
    }

    fn set_voltage(&mut self, voltage: f64) {
        self.left.set_voltage(voltage);
        self.right.set_voltage(voltage);
    }

    fn turn_voltage(&mut self, volts: f64) {
        // Clockwise: left side forward, right side backward
        self.left.set_voltage(volts);
        self.right.set_voltage(-volts);
    }

    fn reset_encoders(&mut self) {
        self.left.reset_position();
        self.right.reset_position();
    }

    fn drive_travel(&self) -> f64 {
        (self.left.position_degrees() + self.right.position_degrees()) / 2.0
    }

    fn turn_travel(&self) -> f64 {
        (self.left.position_degrees() - self.right.position_degrees()) / 2.0
    }
}

pub struct XKinematics {
    east: MotorGroup,
    west: MotorGroup,
}

// SUPPORTS_AUTO stays false here. Two groups (east and west) can't say
// which way is forward or how to turn, so drive_for and turn_for
// return DriveError::Unsupported.
impl Kinematics for XKinematics {
    fn opc_drive(&mut self, state: &ControllerState) {}

    fn stop(&mut self) {
        self.east.stop(Some(BrakeMode::Brake));
        self.west.stop(Some(BrakeMode::Brake));
    }

    fn set_voltage(&mut self, voltage: f64) {
        self.east.set_voltage(voltage);
        self.west.set_voltage(voltage);
    }
}

pub struct MecanumKinematics {
    left: MotorGroup,
    right: MotorGroup,
}

// Forward and turning use the left and right groups, same as tank.
// Strafing is not covered here.
impl Kinematics for MecanumKinematics {
    const SUPPORTS_AUTO: bool = true;

    fn opc_drive(&mut self, state: &ControllerState) {}

    fn stop(&mut self) {
        self.left.stop(None);
        self.right.stop(None);
    }

    fn set_voltage(&mut self, voltage: f64) {
        self.left.set_voltage(voltage);
        self.right.set_voltage(voltage);
    }

    fn turn_voltage(&mut self, volts: f64) {
        self.left.set_voltage(volts);
        self.right.set_voltage(-volts);
    }

    fn reset_encoders(&mut self) {
        self.left.reset_position();
        self.right.reset_position();
    }

    fn drive_travel(&self) -> f64 {
        (self.left.position_degrees() + self.right.position_degrees()) / 2.0
    }

    fn turn_travel(&self) -> f64 {
        (self.left.position_degrees() - self.right.position_degrees()) / 2.0
    }
}

// /// Drivetrain with 4 Mechanums and (At least) 2 Omnis
// pub struct MecomniKinematics {
//     pub left_mechanum: MotorGroup,
//     pub left_drive: MotorGroup,
//     pub right_mechanum: MotorGroup,
//     pub right_drive: MotorGroup,
// }

// impl Kinematics for MecomniKinematics {
//     fn stop(&mut self) { /* ... */
//     }

//     fn set_voltage(&mut self, voltage: f64) {
//         self.left_mechanum.set_voltage(voltage);
//         self.right_mechanum.set_voltage(voltage);
//         self.left_drive.set_voltage(voltage);
//         self.right_drive.set_voltage(voltage);
//     }
// }

pub struct Drivetrain<K: Kinematics> {
    kinematics: K,
    external_gear_ratio: f64, // Motor turns per wheel turn
    wheel_size: f64,          // Wheel diameter in inches
    gear_set: Gearset,
    track_width: Option<f64>, // Inches between the left and right wheels
    pid: Option<PIDController>,
    heading: Option<Angle>, // Initialized on Use
    spline: Option<Spline>, // Initialized on Use
}

impl<K: Kinematics> Drivetrain<K> {
    // Global Drivetrain Functions
    pub fn new(
        kinematics: K,
        external_gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
    ) -> Self {
        Self {
            kinematics,
            external_gear_ratio,
            wheel_size,
            gear_set,
            track_width: None,
            pid: None,
            heading: None,
            spline: None,
        }
    }

    pub fn opc_drive(&mut self, controller_state: &ControllerState) {
        self.kinematics.opc_drive(controller_state);
    }

    pub fn stop(&mut self) {
        self.kinematics.stop();
    }

    pub fn set_voltage(&mut self, voltage: f64) {
        self.kinematics.set_voltage(voltage);
    }

    pub fn set_pid(&mut self, pid: PIDController) {
        self.pid = Some(pid);
    }

    pub fn set_heading(&mut self, heading: Angle) {
        self.heading = Some(heading);
    }

    pub fn set_spline(&mut self, spline: Spline) {
        self.spline = Some(spline);
    }

    /// Distance between the left and right wheels, in inches
    pub fn set_track_width(&mut self, inches: f64) {
        self.track_width = Some(inches);
    }

    /* ----------------- Autonomous ----------------- */
    // NOTE THESE ARE UN-TESTED and only apply to tank drive

    /// Start driving in a direction. Call stop() to end it.
    pub fn drive(&mut self, dir: Direction) -> Result<(), DriveError> {
        if !K::SUPPORTS_AUTO {
            return Err(DriveError::Unsupported);
        }
        let volts = match dir {
            Direction::Forward => AUTO_MAX_VOLTS,
            Direction::Reverse => -AUTO_MAX_VOLTS,
        };
        self.kinematics.set_voltage(volts);
        Ok(())
    }

    /// Drive a distance in inches, then stop
    pub async fn drive_for(&mut self, inches: f64, dir: Direction) -> Result<(), DriveError> {
        if !K::SUPPORTS_AUTO {
            return Err(DriveError::Unsupported);
        }
        let degrees = inches_to_degrees(
            inches.abs(),
            Some(self.wheel_size / 2.0),
            self.external_gear_ratio,
        );
        let target = match dir {
            Direction::Forward => degrees,
            Direction::Reverse => -degrees,
        };
        self.run_axis(Axis::Drive, target).await;
        Ok(())
    }

    /// Turn in place by an angle in degrees. Positive is clockwise.
    pub async fn turn_for(&mut self, degrees: f64) -> Result<(), DriveError> {
        if !K::SUPPORTS_AUTO {
            return Err(DriveError::Unsupported);
        }
        let track_width = self.track_width.ok_or(DriveError::MissingTrackWidth)?;
        // Each wheel drives along a circle with the track width as its diameter
        let arc_inches = PI * track_width * degrees / 360.0;
        let target = inches_to_degrees(
            arc_inches,
            Some(self.wheel_size / 2.0),
            self.external_gear_ratio,
        );
        self.run_axis(Axis::Turn, target).await;
        Ok(())
    }

    // Move until the target is reached, then stop.
    // Target is in motor degrees. Uses a simple P loop.
    async fn run_axis(&mut self, axis: Axis, target: f64) {
        self.kinematics.reset_encoders();

        let start = Instant::now();
        let mut settled_since: Option<Instant> = None;

        loop {
            let position = match axis {
                Axis::Drive => self.kinematics.drive_travel(),
                Axis::Turn => self.kinematics.turn_travel(),
            };
            let error = target - position;

            let volts = if error.abs() < AUTO_TOLERANCE_DEG {
                // Close enough. Stop pushing and wait to see if it stays here.
                let since = *settled_since.get_or_insert_with(Instant::now);
                if since.elapsed() >= AUTO_SETTLE_TIME {
                    break;
                }
                0.0
            } else {
                settled_since = None;
                let p = (error * AUTO_KP).clamp(-AUTO_MAX_VOLTS, AUTO_MAX_VOLTS);
                if p.abs() < AUTO_MIN_VOLTS {
                    AUTO_MIN_VOLTS * error.signum()
                } else {
                    p
                }
            };

            match axis {
                Axis::Drive => self.kinematics.set_voltage(volts),
                Axis::Turn => self.kinematics.turn_voltage(volts),
            }

            if start.elapsed() >= AUTO_TIMEOUT {
                break;
            }
            sleep(Motor::WRITE_INTERVAL).await;
        }

        self.kinematics.stop();
    }
}
