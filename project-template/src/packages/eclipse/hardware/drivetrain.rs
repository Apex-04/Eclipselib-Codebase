/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: drivetain.rs                            */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 10th 2026 3:00             */
/*    Description: Drivetrains                      */
/*                                                  */
/* ------------------------------------------------ */
/* Modules and SubModules
 * Drivetrain: the obstantiated object
 * Idividual Type Kinematics: Holds the MotorGroups used on the Drivetain functions passed into the drivetain will be pushed to the Kinematics Portion automatically
 */

 /* Example Usage
 * let mut drivetrain = Drivetrain::new(
     TankKinematics { left: left_motors, right: right_motors },
     gear_ratio,
     wheel_size,
     gear_set,
 );
 */

use vexide::{controller::ControllerState, prelude::*};
use crate::packages::eclipse::{hardware::motor_group::MotorGroup, software::pid::MotorController};

// ── The part that differs between drive styles:
// how motor inputs get computed from stick input / desired heading/distance.
pub trait Kinematics {
    fn opc_drive(&mut self, controller_state: &ControllerState);
    fn stop(&mut self);
    /// `current_heading` is supplied by the caller (from whatever sensor they're using)
    fn turn(&mut self, target_heading: f64, current_heading: f64);
    /// `distance_traveled` is supplied by the caller (from whatever sensor they're using)
    fn drive(&mut self, target_distance: f64, distance_traveled: f64);
}

pub struct TankKinematics {
    pub left: MotorGroup,
    pub right: MotorGroup,
}
impl Kinematics for TankKinematics {
    fn opc_drive(&mut self, controller_state: &ControllerState) {
        // Arcade drive (axis 3 and 1)
    }
    fn stop(&mut self) { /* ... */ }
    fn turn(&mut self, target_heading: f64, current_heading: f64) { /* ... */ }
    fn drive(&mut self, target_distance: f64, distance_traveled: f64) { /* ... */ }
}

pub struct XKinematics {
    pub east: MotorGroup,
    pub west: MotorGroup,
}
impl Kinematics for XKinematics {
    fn opc_drive(&mut self, controller_state: &ControllerState) {
        // Field-oriented control (axis 3, 4, translation on axis 1)
    }
    fn stop(&mut self) { /* ... */ }
    fn turn(&mut self, target_heading: f64, current_heading: f64) { /* ... */ }
    fn drive(&mut self, target_distance: f64, distance_traveled: f64) { /* ... */ }
}

pub struct MecanumKinematics {
    pub left: MotorGroup,
    pub right: MotorGroup,
}
impl Kinematics for MecanumKinematics {
    fn opc_drive(&mut self, controller_state: &ControllerState) { /* ... */ }
    fn stop(&mut self) { /* ... */ }
    fn turn(&mut self, target_heading: f64, current_heading: f64) { /* ... */ }
    fn drive(&mut self, target_distance: f64, distance_traveled: f64) { /* ... */ }
}

pub struct MecomniKinematics {
    pub left: MotorGroup,
    pub right: MotorGroup,
}
impl Kinematics for MecomniKinematics {
    fn opc_drive(&mut self, controller_state: &ControllerState) { /* ... */ }
    fn stop(&mut self) { /* ... */ }
    fn turn(&mut self, target_heading: f64, current_heading: f64) { /* ... */ }
    fn drive(&mut self, target_distance: f64, distance_traveled: f64) { /* ... */ }
}

// ── One generic Drivetrain, parameterized only by drive style
pub struct Drivetrain<K: Kinematics> {
    kinematics: K,
    gear_ratio: f64,
    wheel_size: f64,
    gear_set: Gearset,
    pid: Option<MotorController>,
}

impl<K: Kinematics> Drivetrain<K> { //Global Drivetrain Functions
    pub fn new(kinematics: K, gear_ratio: f64, wheel_size: f64, gear_set: Gearset) -> Self {
        Self { kinematics, gear_ratio, wheel_size, gear_set, pid: None }
    }

    pub fn opc_drive(&mut self, controller_state: &ControllerState) {
        self.kinematics.opc_drive(controller_state);
    }
    pub fn stop(&mut self) {
        self.kinematics.stop();
    }
    /// Caller supplies current heading (from whatever sensor they've set up)
    pub fn turn(&mut self, target_heading: f64, current_heading: f64) {
        self.kinematics.turn(target_heading, current_heading);
    }
    /// Caller supplies distance traveled (from whatever sensor they've set up)
    pub fn drive(&mut self, target_distance: f64, distance_traveled: f64) {
        self.kinematics.drive(target_distance, distance_traveled);
    }
    pub fn set_pid(&mut self, pid: MotorController) {
        self.pid = Some(pid);
    }
    pub fn clear_pid(&mut self) {
        self.pid = None;
    }
}
