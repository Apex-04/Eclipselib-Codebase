/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: motor_group.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Dec 6th 2026 20:44             */
/*    Description: Implementing Motorgoup           */
/*                                                  */
/* ------------------------------------------------ */
// src/packages/eclipse/hardware/motor_group.rs
use vexide::{
    prelude::{Motor, *},
    smart::{SmartPort, motor::BrakeMode},
};

use crate::packages::eclipse::{
    self,
    software::{percent::Pct, pid::PIDController},
};

/// Note for my dumb ass writing this, itterate through motors with
/// for motor in self.motors.iter_mut(){ }

// Note unintended behavior may occur if you mix V5 and EXP motors
pub struct MotorGroup {
    motors: Vec<Motor>,
    motor_controller: Option<PIDController>,
    target_voltage: f64,
    brake_mode: BrakeMode,
}

impl MotorGroup {
    /// Create a new `MotorGroup`
    pub fn new(
        motors: Vec<Motor>,
        motor_controller: Option<PIDController>,
        target_voltage: f64,
    ) -> Self {
        Self {
            motors,
            motor_controller,
            target_voltage,
            brake_mode: BrakeMode::Brake,
        }
    }

    /// Set the brake mode that `stop(None)` uses
    pub fn brake(&mut self, mode: BrakeMode) {
        self.brake_mode = mode;
    }

    pub fn set_voltage(&mut self, voltage: f64) {
        for motor in self.motors.iter_mut() {
            let _ = motor.set_voltage(voltage);
        }
    }

    pub fn spin(&mut self, reversed: bool) {
        for motor in self.motors.iter_mut() {
            if reversed {
                let _ = motor.set_voltage(-1.0 * self.target_voltage);
            } else {
                let _ = motor.set_voltage(self.target_voltage);
            }
        }
    }

    /// Stop the motors. Uses the given mode, or the stored brake mode if None.
    pub fn stop(&mut self, mode: Option<BrakeMode>) {
        let mode = mode.unwrap_or(self.brake_mode);
        for motor in self.motors.iter_mut() {
            let _ = motor.brake(mode);
        }
    }
}
