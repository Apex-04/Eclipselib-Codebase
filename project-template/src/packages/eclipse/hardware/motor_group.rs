/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: motor_group.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 6th 2026 5:20              */
/*    Description: Implementing Motorgoup           */
/*                                                  */
/* ------------------------------------------------ */
use vexide::{prelude::{Motor, *}, smart::SmartPort};
use crate::packages::eclipse::{self, software::pid::MotorController};



pub struct MotorGroup {
    motors: Vec<Motor>,
    motor_controller: Option<eclipse::software::pid::MotorController>,
}
impl MotorGroup {}
