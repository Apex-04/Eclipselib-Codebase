/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: module.rs                               */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 1st 2026 14:00             */
/*    Description: Swerve Modules system            */
/*                                                  */
/* ------------------------------------------------ */

use vexide::smart::motor::Motor;
use crate::packages::eclipse::{software::pid::MotorController, swerve::azimuth::Azimuth};

pub struct SwerveModule{
    right_mtr: Motor,
    left_mtr: Motor,
    pid: MotorController, // Each Swerve Module has it's own PID it uses to turn to a specific heading
    azimuth: Azimuth
}
impl SwerveModule{
    pub fn new(&mut self, right_mtr: Motor, left_mtr: Motor, pid: MotorController, azimuth:Azimuth)->Self{
        Self{
            right_mtr,
            left_mtr,
            pid,
            azimuth
        }
    }
}
