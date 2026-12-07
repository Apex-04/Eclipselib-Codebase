/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: opcontrol.rs                            */
/*    Author: Andrew Bobay                          */
/*    Date Created: Dec 6th 2026 20:44              */
/*    Date Modified: Dec 7th 2026 10:50             */
/*    Description: User control helper functions    */
/*                                                  */
/* ------------------------------------------------ */
use vexide::{prelude::*, smart::motor::BrakeMode};

use crate::packages::eclipse::hardware::{
    drivetrain,
    motor::{self, SmartMotor},
    motor_group,
    pneumatics::{Solonoid, SolonoidGroup},
};

/// Basic hold-to-run control for a MotorGroup
pub fn mtr_controller(
    motor: &mut motor_group::MotorGroup,
    forward: bool,
    reverse: bool,
    moving: &mut bool,
    brake_mode: BrakeMode,
) {
    if forward {
        motor.spin(false);
        *moving = true;
    } else if reverse {
        motor.spin(true);
        *moving = true;
    } else if *moving {
        // Hold once. Holding every loop would keep resetting the hold position.
        motor.stop(Some(brake_mode));
        *moving = false;
    }
}
/// Basic hold-to-run control for a single Motor
pub fn mtr_controller(
    motor: &mut SmartMotor,
    forward: bool,
    reverse: bool,
    moving: &mut bool,
    brake_mode: BrakeMode,
) {
    if forward {
        motor.spin(false);
        *moving = true;
    } else if reverse {
        motor.spin(true);
        *moving = true;
    } else if *moving {
        // Hold once. Holding every loop would keep resetting the hold position.
        motor.stop(Some(brake_mode));
        *moving = false;
    }
}
pub fn mtr_toggle(
    motor: &mut motor_group::MotorGroup,
    btn: bool,
    is_moving: &mut bool,
    brake_mode: BrakeMode,
) {
}

pub fn mtr_toggle(motor: &mut SmartMotor, btn: bool, is_moving: &mut bool, brake_mode: BrakeMode) {}

pub fn pneu_controller(solonoid: &mut Solonoid, btn_open: bool, btn_close: bool) {}
pub fn pneu_toggle(solonoid: &mut Solonoid, btn: bool) {}
pub fn pneu_controller(solonoid: &mut SolonoidGroup, btn_open: bool, btn_close: bool) {}
pub fn pneu_toggle(solonoid: &mut SolonoidGroup, btn: bool) {}

// mtr_macros set a specific Motor to bind a given distance target to a button on the controller (Helpful on a lift)
pub fn mtr_macro(motor: &mut SmartMotor, btn: bool, target: f64, encoder: Option<RotationSensor>) {}
