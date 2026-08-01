/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: motor_group.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 1st 2026 14:00             */
/*    Description: Implementing Motorgoup           */
/*                                                  */
/* ------------------------------------------------ */

pub struct MotorGroup {
    motors: Vec<Motor>,
    motor_controller: Option<MotorController>,
}
