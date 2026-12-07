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
    TankKinematics { left: left_motors, right: right_motors, left_drive_bool: false, right_drive_bool: false },
    gear_ratio,
    wheel_size,
    gear_set,
);
*/

use vexide::{
    controller::ControllerState,
    math::{Angle, Direction::Forward},
    prelude::*,
    smart::motor::BrakeMode,
};

use crate::packages::eclipse::{
    hardware::motor_group::MotorGroup,
    software::{pid::PIDController, spline::Spline},
};

// ── The part that differs between drive styles:
// how motor inputs get computed from stick input / desired heading/distance.
pub trait Kinematics {
    fn opc_drive(&mut self, state: &ControllerState);
    fn stop(&mut self);
    fn set_voltage(&mut self, voltage: f64);

    // fn turn_to(&mut self, target_heading: Angle);

    // fn turn_for(&mut self, target_heading: Angle);
    // fn drive(&mut self, dir: Direction);
    // fn drive_to(&mut self, target: Spline);
    // fn drive_for(&mut self, target: f64, dir: Direction);
}

pub struct TankKinematics {
    left: MotorGroup,
    right: MotorGroup,
    left_drive_bool: bool,
    right_drive_bool: bool,
    motor_controller: Option<PIDController>,
}

impl TankKinematics {
    pub fn new(left: MotorGroup, right: MotorGroup, motor_controller: PIDController) -> Self {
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
    fn opc_drive(&mut self, controller_state: &ControllerState, deadzone: f64) {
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
                self.right.stop(None);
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
                self.left.stop(None);
                self.left_drive_bool = false;
            }
        } else {
            self.left_drive_bool = true;
            let volts = (left_drive_speed * MAX_VOLTAGE).clamp(-MAX_VOLTAGE, MAX_VOLTAGE);
            self.left.set_voltage(volts);
        }
    }

    fn stop(&mut self) {
        self.left.stop(None);
        self.right.stop(None);
    }

    fn set_voltage(&mut self, voltage: f64) {
        self.left.set_voltage(voltage);
        self.right.set_voltage(voltage);
    }
}

pub struct XKinematics {
    east: MotorGroup,
    west: MotorGroup,
}

impl Kinematics for XKinematics {
    fn opc_drive(&mut self, state: &ControllerState) {}
    fn stop(&mut self) {
        self.east.stop(BrakeMode::Brake);
        self.west.stop(BrakeMode::Brake);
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

impl Kinematics for MecanumKinematics {
    fn opc_drive(&mut self, state: &ControllerState) {}
    fn stop(&mut self) { /* ... */
    }

    fn set_voltage(&mut self, voltage: f64) {
        self.left.set_voltage(voltage);
        self.right.set_voltage(voltage);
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
    external_gear_ratio: f64,
    wheel_size: f64,
    gear_set: Gearset,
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

    // fn drive(&mut self, dir: Direction);
    // fn drive_to(&mut self, target: Spline);
    // fn drive_for(&mut self, target: f64, dir: Direction);
}
