use core::panic;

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
use vexide::{prelude::{Motor, *}, smart::{PortError, SmartPort, ai_vision::AprilTagFamily, motor::BrakeMode}};
use crate::packages::eclipse::{self, software::{percent::Pct, pid::MotorController}};

/* Example Implementation
 *
 *
 *
 *
 *
 *
 */


pub struct SmartMotor {
    motor: vexide::prelude::Motor,
    motor_controller: Option<eclipse::software::pid::MotorController>,
    encoder: Option<eclipse::hardware::rotation::RotationSensor>, // Encoder Defaults to Motor Encoder
    target_voltage: f64
}

impl SmartMotor {

    pub fn new(port: SmartPort, ratio:Gearset, is_reversed:bool, target_voltage:f64) -> Self {
        let dir = if is_reversed {Direction::Forward} else{Direction::Reverse};
        Self {
            motor: Motor::new(port, ratio, dir),
            motor_controller: None,
            encoder: None,
            target_voltage

        }
    }
    pub fn new_exp(port: SmartPort, is_reversed:bool, target_voltage:f64)-> Self{
        let dir = if is_reversed {Direction::Forward} else{Direction::Reverse};

        Self {
            motor: Motor::new_exp(port, dir),
            motor_controller: None,
            encoder: None,
            target_voltage
        }
    }

    pub fn set_voltage(&mut self, voltage:f64){
        let _ = self.motor.set_voltage(voltage);
    }

    pub fn spin(&mut self, reversed:bool){

        if reversed{
            let _ = self.motor.set_voltage(-1.0*self.target_voltage);
        } else{
            let _ = self.motor.set_voltage(self.target_voltage);
        }
    }
    pub fn stop(&mut self, mode: Option<BrakeMode>) {
        let _ = self.motor.brake(mode.unwrap_or(BrakeMode::Brake));
    }
    // ///Utilize PID to spin for a certain amount of time
    // pub fn spin_for(&mut self, ){}
    // ///Utilize PID to spin to a certain position
    // pub fn spin_to(&mut self, ){}


}
