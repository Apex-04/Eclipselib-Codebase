/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: opcontrol.rs                            */
/*    Author: Andrew Bobay                          */
/*    Date Created: Dec 6th 2026 20:44              */
/*    Date Modified: Dec 6th 2026 20:44             */
/*    Description: User control helper functions    */
/*                                                  */
/* ------------------------------------------------ */
use crate::packages::eclipse::hardware::motor_group;
use vexide::{prelude::*, smart::motor::BrakeMode};

/// Basic hold-to-run control for one motor.
/// `forward` or `reverse` runs it. Letting go holds it in place.
pub fn basic_control(motor: &mut motor_group::MotorGroup, forward: bool, reverse: bool, moving: &mut bool, brake_mode: BrakeMode) {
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
