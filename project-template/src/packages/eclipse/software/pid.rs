/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: pid.rs                                  */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Dec 11th 2026 11:30            */
/*    Description: PID for Motor Controllers        */
/*                                                  */
/* ------------------------------------------------ */

use core::time::Duration;
use std::time::Instant;

/// Calculate kp, ki, and kd based on Ziegler–Nichols tuning rules.
/// # Parameters
/// - `ku`: ultimate gain
/// - `tu`: oscillation period
/// - `mode`: controller type (1–7)
/// # Modes
/// 1: P controller
/// 2: PI controller
/// 3: PD controller
/// 4: Classic PID
/// 5: Pessen Integral Rule
/// 6: Some Overshoot
/// 7: No Overshoot
pub fn calc_gains(ku: f64, tu: f64, mode: i8) -> (f64, f64, f64) {
    let (mut kp, mut ki, mut kd) = (0.0, 0.0, 0.0);
    match mode {
        // 1: P controller
        1 => {
            kp = 0.5 * ku;
        }
        // 2: PI controller
        2 => {
            kp = 0.45 * ku;
            ki = (0.54 * ku) / tu;
        }
        // 3: PD controller
        3 => {
            kp = 0.8 * ku;
            kd = 0.125 * tu;
        }
        // 4: Classic PID controller
        4 => {
            kp = 0.6 * ku;
            ki = 1.2 * ku / tu;
            kd = 0.075 * ku * tu;
        }
        // 5: Pessen Integral Rule
        5 => {
            kp = 0.7 * ku;
            ki = 1.75 * ku / tu;
            kd = 0.105 * ku * tu;
        }
        // 6: Some Overshoot
        6 => {
            kp = 0.33 * ku;
            ki = 0.66 * ku / tu;
            kd = 0.11 * ku * tu;
        }
        // 7: No Overshoot
        7 => {
            kp = 0.2 * ku;
            ki = 0.4 * ku / tu;
            kd = 0.066 * ku * tu;
        }
        // default / invalid mode
        _ => {
            println!("Invalid mode: must be between 1 and 7.")
        }
    }
    (kp, ki, kd)
}

pub struct PIDController {
    kp: f64,
    ki: f64,
    kd: f64,
    target: f64,
    integral: f64,
    prv_error: f64,
}

impl PIDController {
    pub fn new(kp: f64, ki: f64, kd: f64) -> Self {
        Self {
            kp,
            ki,
            kd,
            target: 0.0,
            integral: 0.0,
            prv_error: 0.0,
        }
    }

    /// Assigns `target` to the PID object for `.calculate()` to read
    pub fn set_target(&mut self, target: f64) {
        self.target = target;
    }

    /// Calculate the output given the current position for one itteration of the loop
    pub fn calculate(&mut self, encoder_value: f64) -> f64 {
        // Calculate error
        let error = self.target - encoder_value;
        // Accumulate integral
        self.integral += error;
        // Calculate derivative
        let derivative = error - self.prv_error;
        // Store error for next iteration
        self.prv_error = error;
        // Calculate PID output
        (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
    }

    /// Reset the controller state (integral and previous error)
    pub fn reset(&mut self) {
        self.target = 0.0;
        self.integral = 0.0;
        self.prv_error = 0.0;
    }
}

/* ----------------- Closed-loop moves ----------------- */
// Shared by spin_for, drive_for, strafe_for, and turn_for.
// Targets and positions are in motor degrees.

/// Highest voltage a move will use
pub const MOVE_MAX_VOLTS: f64 = 12.0;
const MOVE_MIN_VOLTS: f64 = 1.5; // Lowest voltage that still moves things. Built-in P loop only.
const MOVE_KP: f64 = 0.05; // Built-in P loop gain: volts per degree of error
const MOVE_TOLERANCE_DEG: f64 = 10.0;
const MOVE_SETTLE_TIME: Duration = Duration::from_millis(150);
const MOVE_TIMEOUT: Duration = Duration::from_secs(5);

/// One closed-loop move. Call `step` every loop tick until it returns None.
pub struct MoveLoop {
    start: Instant,
    settled_since: Option<Instant>,
}

impl MoveLoop {
    /// Start a move. Clears the PID's old state if one is given.
    pub fn new(pid: Option<&mut PIDController>) -> Self {
        if let Some(pid) = pid {
            pid.reset();
        }
        Self {
            start: Instant::now(),
            settled_since: None,
        }
    }

    /// Voltage for this tick, or None when the move is done (arrived or timed out).
    /// Uses the PID if given, otherwise the built-in P loop.
    pub fn step(
        &mut self,
        target: f64,
        position: f64,
        pid: Option<&mut PIDController>,
    ) -> Option<f64> {
        if self.start.elapsed() >= MOVE_TIMEOUT {
            return None;
        }

        let error = target - position;
        if error.abs() < MOVE_TOLERANCE_DEG {
            // Close enough. Stop pushing and see if it stays here.
            let since = self.settled_since.get_or_insert_with(Instant::now);
            return if since.elapsed() >= MOVE_SETTLE_TIME {
                None
            } else {
                Some(0.0)
            };
        }
        self.settled_since = None;

        Some(match pid {
            Some(pid) => {
                pid.set_target(target);
                pid.calculate(position)
                    .clamp(-MOVE_MAX_VOLTS, MOVE_MAX_VOLTS)
            }
            None => (error * MOVE_KP)
                .abs()
                .clamp(MOVE_MIN_VOLTS, MOVE_MAX_VOLTS)
                .copysign(error),
        })
    }
}
