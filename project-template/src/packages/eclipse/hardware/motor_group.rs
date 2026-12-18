/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: motor_group.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Dec 17th 2026 15:00            */
/*    Description: Implementing Motorgoup           */
/*                                                  */
/* ------------------------------------------------ */
// src/packages/eclipse/hardware/motor_group.rs
use vexide::{
    prelude::{Motor, *},
    smart::motor::BrakeMode,
};

use crate::packages::eclipse::software::pid::{MoveLoop, PIDController};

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
    pub fn set_default_brake_mode(&mut self, mode: BrakeMode) {
        self.brake_mode = mode;
    }

    /// Use this PID for `spin_for` instead of the built-in P loop
    pub fn set_pid(&mut self, pid: PIDController) {
        self.motor_controller = Some(pid);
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

    /// Spin the group by a number of degrees, then stop. Negative spins in reverse.
    /// `external_gear_ratio` is motor turns per mechanism turn. None means 1.0.
    pub async fn spin_for(
        &mut self,
        degrees: f64,
        external_gear_ratio: Option<f64>,
        brake_mode: Option<BrakeMode>,
    ) {
        let target = degrees * external_gear_ratio.unwrap_or(1.0);
        // Measure from where the motors are now, so no position reset is needed
        let start_position = self.position();

        let mut mv = MoveLoop::new(self.motor_controller.as_mut());
        while let Some(volts) = mv.step(
            target,
            self.position() - start_position,
            self.motor_controller.as_mut(),
        ) {
            self.set_voltage(volts);
            sleep(Motor::WRITE_INTERVAL).await;
        }
        self.stop(brake_mode);
    }

    /// Spin the group to an absolute position in degrees, then stop.
    pub async fn spin_to(
        &mut self,
        target_degrees: f64,
        brake_mode: Option<BrakeMode>,
    ) {
        let mut mv = MoveLoop::new(self.motor_controller.as_mut());
        while let Some(volts) = mv.step(
            target_degrees,
            self.position(),
            self.motor_controller.as_mut(),
        ) {
            self.set_voltage(volts);
            sleep(Motor::WRITE_INTERVAL).await;
        }
        self.stop(brake_mode);
    }

    /// Stop the motors. Uses the given mode, or the default brake mode if None.
    pub fn stop(&mut self, mode: Option<BrakeMode>) {
        let mode = mode.unwrap_or(self.brake_mode);
        for motor in self.motors.iter_mut() {
            let _ = motor.brake(mode);
        }
    }

    /* ----------------- Op Control ----------------- */

    /// Basic hold-to-run control for a MotorGroup
    pub fn mtr_controller(
        &mut self,
        forward: bool,
        reverse: bool,
        moving: &mut bool,
        brake_mode: BrakeMode,
    ) {
        if forward {
            self.spin(false);
            *moving = true;
        } else if reverse {
            self.spin(true);
            *moving = true;
        } else if *moving {
            // Brake once. Braking every loop would keep resetting the hold position.
            self.stop(Some(brake_mode));
            *moving = false;
        }
    }

    /// Toggle the group on and off with one button
    pub fn mtr_toggle(
        &mut self,
        btn: bool,
        was_pressed: &mut bool,
        is_moving: &mut bool,
        reversed: bool,
        brake_mode: BrakeMode,
    ) {
        // Act only on a new press
        if btn && !*was_pressed {
            *is_moving = !*is_moving;
            if *is_moving {
                self.spin(reversed);
            } else {
                self.stop(Some(brake_mode));
            }
        }
        *was_pressed = btn;
    }

    // mtr_macros set a specific Motor to bind a given distance target to a button on the controller (Helpful on a lift)
    //     pub fn mtr_macro(
    //         &mut self,
    //         btn: bool,
    //         target: f64,
    //         encoder: Option<RotationSensor>,
    //     ) {
    //     }

    /* AUTON */
    /// Set every motor's position back to zero
    pub fn reset_position(&mut self) {
        for motor in self.motors.iter_mut() {
            let _ = motor.reset_position();
        }
    }

    /// Average position of all the motors, in degrees
    pub fn position(&self) -> f64 {
        if self.motors.is_empty() {
            return 0.0;
        }
        let total: f64 = self
            .motors
            .iter()
            .map(|m| m.position().map(|p| p.as_degrees()).unwrap_or(0.0))
            .sum();
        total / self.motors.len() as f64
    }
}
