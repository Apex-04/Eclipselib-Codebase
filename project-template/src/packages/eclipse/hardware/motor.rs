/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: motor.rs                                */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 6th 2026 5:20              */
/*    Description: extending functionality of       */
/*                 VEX V5 Smart Motors              */
/* ------------------------------------------------ */
use vexide::{prelude::{Motor, *}, smart::SmartPort};
use crate::packages::eclipse::{self, software::pid::MotorController};

pub struct SmartMotor {
    motor: vexide::prelude::Motor,
    motor_controller: Option<eclipse::software::pid::MotorController>,
}

impl SmartMotor {

    pub fn new(port: SmartPort, ratio:Gearset, is_reversed:bool) -> Self {

        let dir = if is_reversed {Direction::Forward} else{Direction::Reverse};
        Self {
            motor: Motor::new(port, ratio, dir),
            motor_controller: None,
        }
    }
    pub fn new_exp(port: SmartPort, is_reversed:bool)-> Self{
        let dir = if is_reversed {Direction::Forward} else{Direction::Reverse};

        Self {
            motor: Motor::new_exp(port, dir),
            motor_controller: None,
        }

    }
}
