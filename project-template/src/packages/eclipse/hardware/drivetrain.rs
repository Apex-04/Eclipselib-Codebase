/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: drivetain.rs                            */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Dec 7th 2026 10:50             */
/*    Description: Drivetrains                      */
/*                                                  */
/* ------------------------------------------------ */
// src/packages/eclipse/hardware/drivetrain.rs

/* Modules and SubModules
 * Drivetrain: the obstantiated object
 * Individual Type Kinematics: Holds the MotorGroups used on the Drivetrain functions passed into the drivetrain will be pushed to the Kinematics Portion automatically
 */

/* Example Implementation
 * Important Note: it is recommended not to use exp motors on the drivetrain
* let mut drivetrain = Drivetrain::new(
    TankKinematics::new(left_motors, right_motors, None),
    60.0 / 42.0, // external gear ratio (motor turns per wheel turn)
    3.25,        // wheel diameter in inches
    gear_set,
);
drivetrain.set_track_width(12.5); // inches. Needed for turn_for
drivetrain.set_wheelbase(12.5);   // inches. Also needed for x-drive and mecanum turn_for
drivetrain.drive_for(24.0, Direction::Forward).await?;
drivetrain.turn_for(90.0).await?;                  // positive is clockwise
drivetrain.strafe_for(12.0, Side::Right).await?;   // x-drive and mecanum only
*/

use core::{
    f64::consts::{PI, SQRT_2},
    time::Duration,
};
use std::time::Instant;

use vexide::{
    controller::ControllerState,
    math::{Angle, Direction},
    prelude::*,
    smart::motor::BrakeMode,
};

use crate::packages::eclipse::{
    hardware::motor_group::MotorGroup,
    software::{measurements::inches_to_degrees, pid::PIDController, spline::Spline},
};

// Tuning for the autonomous moves
const AUTO_MAX_VOLTS: f64 = 12.0;
const AUTO_MIN_VOLTS: f64 = 1.5; // Lowest voltage that still moves the robot
const AUTO_KP: f64 = 0.05; // Volts per degree of error
const AUTO_TOLERANCE_DEG: f64 = 10.0; // Motor degrees. About 0.2 inches on 3.25 in wheels
const AUTO_SETTLE_TIME: Duration = Duration::from_millis(150);
const AUTO_TIMEOUT: Duration = Duration::from_secs(5);

// Mecanum wheels slip when strafing. 1.0 is perfect.
// Drive 24 inches sideways, measure it, and set this to measured / 24.
const MECANUM_STRAFE_EFFICIENCY: f64 = 1.0;

#[derive(Debug)]
pub enum DriveError {
    /// This drive can't move sideways
    CantStrafe,
    /// Call set_track_width (and set_wheelbase for x-drive and mecanum) first
    MissingSize,
}

/// The three ways the robot can move
#[derive(Clone, Copy)]
pub enum Axis {
    Drive,  // Forward and back
    Strafe, // Right and left
    Turn,   // Spin in place
}

pub enum Side {
    Left,
    Right,
}

impl Side {
    fn sign(&self) -> f64 {
        match self {
            Side::Right => 1.0,
            Side::Left => -1.0,
        }
    }
}

fn direction_sign(dir: Direction) -> f64 {
    match dir {
        Direction::Forward => 1.0,
        Direction::Reverse => -1.0,
    }
}

// ── The part that differs between drive styles:
// how motor inputs get computed from stick input / desired heading/distance.
pub trait Kinematics {
    /// True if this drive can move sideways
    const CAN_STRAFE: bool;

    fn opc_drive(&mut self, state: &ControllerState);
    fn stop(&mut self);

    /// Run the wheels for one kind of move.
    /// Drive: positive is forward. Strafe: positive is right. Turn: positive is clockwise.
    fn apply(&mut self, axis: Axis, volts: f64);

    /// Set the wheel positions back to zero
    fn reset_encoders(&mut self);

    /// How far the wheels have moved on this axis since the last reset, in motor degrees
    fn travel(&self, axis: Axis) -> f64;

    /// How far each wheel must roll, in inches, for a move.
    /// For Drive and Strafe the amount is inches. For Turn it is degrees.
    fn wheel_inches(
        axis: Axis,
        amount: f64,
        track_width: Option<f64>,
        wheelbase: Option<f64>,
    ) -> Result<f64, DriveError>;

    fn set_voltage(&mut self, voltage: f64) {
        self.apply(Axis::Drive, voltage);
    }

    // fn turn_to(&mut self, target_heading: Angle);
    // fn drive_to(&mut self, target: Spline);
}

/* ----------------- Tank ----------------- */

pub struct TankKinematics {
    left: MotorGroup,
    right: MotorGroup,
    left_drive_bool: bool,
    right_drive_bool: bool,
    motor_controller: Option<PIDController>,
}

impl TankKinematics {
    pub fn new(
        left: MotorGroup,
        right: MotorGroup,
        motor_controller: Option<PIDController>,
    ) -> Self {
        Self {
            left,
            right,
            left_drive_bool: false,
            right_drive_bool: false,
            motor_controller,
        }
    }
}

impl Kinematics for TankKinematics {
    const CAN_STRAFE: bool = false;

    fn opc_drive(&mut self, controller_state: &ControllerState) {
        // Stick values are -1.0 to 1.0. Deadzone is 5 percent.
        const DEADZONE: f64 = 0.05;
        const MAX_VOLTAGE: f64 = 12.0;

        // Arcade drive (axis 3 and 1)
        let axis3 = controller_state.left_stick.y();
        let axis1 = controller_state.right_stick.x();

        let right_drive_speed = axis3 - axis1;
        let left_drive_speed = axis3 + axis1;

        // Right side
        if right_drive_speed.abs() < DEADZONE {
            if self.right_drive_bool {
                self.right.stop(Some(BrakeMode::Coast));
                self.right_drive_bool = false;
            }
            // else: already stopped, leave it alone
        } else {
            self.right_drive_bool = true;
            let volts = (right_drive_speed * MAX_VOLTAGE).clamp(-MAX_VOLTAGE, MAX_VOLTAGE);
            self.right.set_voltage(volts);
        }

        // Left side
        if left_drive_speed.abs() < DEADZONE {
            if self.left_drive_bool {
                self.left.stop(Some(BrakeMode::Coast));
                self.left_drive_bool = false;
            }
        } else {
            self.left_drive_bool = true;
            let volts = (left_drive_speed * MAX_VOLTAGE).clamp(-MAX_VOLTAGE, MAX_VOLTAGE);
            self.left.set_voltage(volts);
        }
    }

    fn stop(&mut self) {
        self.left.stop(Some(BrakeMode::Coast));
        self.right.stop(Some(BrakeMode::Coast));
    }

    fn apply(&mut self, axis: Axis, volts: f64) {
        match axis {
            Axis::Drive => {
                self.left.set_voltage(volts);
                self.right.set_voltage(volts);
            }
            Axis::Turn => {
                // Clockwise: left side forward, right side backward
                self.left.set_voltage(volts);
                self.right.set_voltage(-volts);
            }
            Axis::Strafe => {}
        }
    }

    fn reset_encoders(&mut self) {
        self.left.reset_position();
        self.right.reset_position();
    }

    fn travel(&self, axis: Axis) -> f64 {
        let left = self.left.position_degrees();
        let right = self.right.position_degrees();
        match axis {
            Axis::Drive => (left + right) / 2.0,
            Axis::Turn => (left - right) / 2.0,
            Axis::Strafe => 0.0,
        }
    }

    fn wheel_inches(
        axis: Axis,
        amount: f64,
        track_width: Option<f64>,
        _wheelbase: Option<f64>,
    ) -> Result<f64, DriveError> {
        match axis {
            Axis::Drive => Ok(amount),
            Axis::Turn => {
                // Each wheel drives along a circle with the track width as its diameter
                let track = track_width.ok_or(DriveError::MissingSize)?;
                Ok(PI * track * amount / 360.0)
            }
            Axis::Strafe => Err(DriveError::CantStrafe),
        }
    }
}

/* ----------------- X-Drive ----------------- */

// Four wheels on the corners, each turned 45 degrees from the robot's front
pub struct XKinematics {
    front_left: MotorGroup,
    front_right: MotorGroup,
    back_left: MotorGroup,
    back_right: MotorGroup,
    driving: bool,
}

impl XKinematics {
    pub fn new(
        front_left: MotorGroup,
        front_right: MotorGroup,
        back_left: MotorGroup,
        back_right: MotorGroup,
    ) -> Self {
        Self {
            front_left,
            front_right,
            back_left,
            back_right,
            driving: false,
        }
    }

    fn all_wheels(&mut self) -> [&mut MotorGroup; 4] {
        [
            &mut self.front_left,
            &mut self.front_right,
            &mut self.back_left,
            &mut self.back_right,
        ]
    }

    /// Run all four wheels. Forward, right, and clockwise are positive.
    fn drive_wheels(&mut self, forward: f64, strafe: f64, turn: f64) {
        self.front_left.set_voltage(forward + strafe + turn);
        self.front_right.set_voltage(forward - strafe - turn);
        self.back_left.set_voltage(forward - strafe + turn);
        self.back_right.set_voltage(forward + strafe - turn);
    }
}

impl Kinematics for XKinematics {
    const CAN_STRAFE: bool = true;

    // Left stick drives and strafes. Right stick turns.
    fn opc_drive(&mut self, state: &ControllerState) {
        const DEADZONE: f64 = 0.05;
        const MAX_VOLTAGE: f64 = 12.0;

        let deadzone = |v: f64| if v.abs() < DEADZONE { 0.0 } else { v };
        let forward = deadzone(state.left_stick.y());
        let strafe = deadzone(state.left_stick.x());
        let turn = deadzone(state.right_stick.x());

        if forward == 0.0 && strafe == 0.0 && turn == 0.0 {
            // Stop once. Don't send the stop every loop.
            if self.driving {
                self.stop();
                self.driving = false;
            }
            return;
        }
        self.driving = true;

        // Shrink everything together so no wheel goes past full speed
        let scale = MAX_VOLTAGE / (forward.abs() + strafe.abs() + turn.abs()).max(1.0);
        self.drive_wheels(forward * scale, strafe * scale, turn * scale);
    }

    fn stop(&mut self) {
        for wheel in self.all_wheels() {
            wheel.stop(None);
        }
    }

    fn apply(&mut self, axis: Axis, volts: f64) {
        match axis {
            Axis::Drive => self.drive_wheels(volts, 0.0, 0.0),
            Axis::Strafe => self.drive_wheels(0.0, volts, 0.0),
            Axis::Turn => self.drive_wheels(0.0, 0.0, volts),
        }
    }

    fn reset_encoders(&mut self) {
        for wheel in self.all_wheels() {
            wheel.reset_position();
        }
    }

    fn travel(&self, axis: Axis) -> f64 {
        let fl = self.front_left.position_degrees();
        let fr = self.front_right.position_degrees();
        let bl = self.back_left.position_degrees();
        let br = self.back_right.position_degrees();
        match axis {
            Axis::Drive => (fl + fr + bl + br) / 4.0,
            Axis::Strafe => (fl - fr - bl + br) / 4.0,
            Axis::Turn => (fl - fr + bl - br) / 4.0,
        }
    }

    fn wheel_inches(
        axis: Axis,
        amount: f64,
        track_width: Option<f64>,
        wheelbase: Option<f64>,
    ) -> Result<f64, DriveError> {
        match axis {
            // The wheels point 45 degrees off, so they roll 1/sqrt(2) of the distance
            Axis::Drive | Axis::Strafe => Ok(amount / SQRT_2),
            Axis::Turn => {
                // Wheels move along a circle through the corners.
                // Its radius is half the diagonal of the wheel rectangle.
                let track = track_width.ok_or(DriveError::MissingSize)?;
                let wheelbase = wheelbase.ok_or(DriveError::MissingSize)?;
                let radius = (track * track + wheelbase * wheelbase).sqrt() / 2.0;
                Ok(amount * PI / 180.0 * radius)
            }
        }
    }
}

/* ----------------- Mecanum ----------------- */

// Drives the same as X-drive. Only the distance math is different,
// so this holds an XKinematics and passes the calls to it.
pub struct MecanumKinematics {
    base: XKinematics,
}

impl MecanumKinematics {
    pub fn new(
        front_left: MotorGroup,
        front_right: MotorGroup,
        back_left: MotorGroup,
        back_right: MotorGroup,
    ) -> Self {
        Self {
            base: XKinematics::new(front_left, front_right, back_left, back_right),
        }
    }
}

impl Kinematics for MecanumKinematics {
    const CAN_STRAFE: bool = true;

    fn opc_drive(&mut self, state: &ControllerState) {
        self.base.opc_drive(state);
    }

    fn stop(&mut self) {
        self.base.stop();
    }

    fn apply(&mut self, axis: Axis, volts: f64) {
        self.base.apply(axis, volts);
    }

    fn reset_encoders(&mut self) {
        self.base.reset_encoders();
    }

    fn travel(&self, axis: Axis) -> f64 {
        self.base.travel(axis)
    }

    fn wheel_inches(
        axis: Axis,
        amount: f64,
        track_width: Option<f64>,
        wheelbase: Option<f64>,
    ) -> Result<f64, DriveError> {
        match axis {
            // Wheels roll the same distance the robot moves
            Axis::Drive => Ok(amount),
            // Sideways needs extra wheel travel because the rollers slip
            Axis::Strafe => Ok(amount / MECANUM_STRAFE_EFFICIENCY),
            Axis::Turn => {
                // Wheel travel is the angle in radians times half of (track + wheelbase)
                let track = track_width.ok_or(DriveError::MissingSize)?;
                let wheelbase = wheelbase.ok_or(DriveError::MissingSize)?;
                Ok(amount * PI / 180.0 * (track + wheelbase) / 2.0)
            }
        }
    }
}

/* ----------------- Drivetrain ----------------- */

pub struct Drivetrain<K: Kinematics> {
    kinematics: K,
    external_gear_ratio: f64, // Motor turns per wheel turn
    wheel_size: f64,          // Wheel diameter in inches
    gear_set: Gearset,
    track_width: Option<f64>, // Inches between the left and right wheels
    wheelbase: Option<f64>,   // Inches between the front and back wheels
    pid: Option<PIDController>,
    heading: Option<Angle>, // Initialized on Use
    spline: Option<Spline>, // Initialized on Use
}

impl<K: Kinematics> Drivetrain<K> {
    // Global Drivetrain Functions
    pub fn new(
        kinematics: K,
        external_gear_ratio: f64,
        wheel_size: f64,
        gear_set: Gearset,
    ) -> Self {
        Self {
            kinematics,
            external_gear_ratio,
            wheel_size,
            gear_set,
            track_width: None,
            wheelbase: None,
            pid: None,
            heading: None,
            spline: None,
        }
    }

    pub fn opc_drive(&mut self, controller_state: &ControllerState) {
        self.kinematics.opc_drive(controller_state);
    }

    pub fn stop(&mut self) {
        self.kinematics.stop();
    }

    pub fn set_voltage(&mut self, voltage: f64) {
        self.kinematics.set_voltage(voltage);
    }

    pub fn set_pid(&mut self, pid: PIDController) {
        self.pid = Some(pid);
    }

    pub fn set_heading(&mut self, heading: Angle) {
        self.heading = Some(heading);
    }

    pub fn set_spline(&mut self, spline: Spline) {
        self.spline = Some(spline);
    }

    /// Distance between the left and right wheels, in inches
    pub fn set_track_width(&mut self, inches: f64) {
        self.track_width = Some(inches);
    }

    /// Distance between the front and back wheels, in inches
    pub fn set_wheelbase(&mut self, inches: f64) {
        self.wheelbase = Some(inches);
    }

    /* ----------------- Autonomous ----------------- */
    // NOTE THESE ARE UN-TESTED

    /// Start driving in a direction. Call stop() to end it.
    pub fn drive(&mut self, dir: Direction) {
        self.kinematics
            .apply(Axis::Drive, AUTO_MAX_VOLTS * direction_sign(dir));
    }

    /// Start moving sideways. Call stop() to end it.
    pub fn strafe(&mut self, side: Side) -> Result<(), DriveError> {
        if !K::CAN_STRAFE {
            return Err(DriveError::CantStrafe);
        }
        self.kinematics
            .apply(Axis::Strafe, AUTO_MAX_VOLTS * side.sign());
        Ok(())
    }

    /// Drive a distance in inches, then stop
    pub async fn drive_for(&mut self, inches: f64, dir: Direction) -> Result<(), DriveError> {
        self.move_axis(Axis::Drive, inches.abs() * direction_sign(dir))
            .await
    }

    /// Move sideways a distance in inches, then stop
    pub async fn strafe_for(&mut self, inches: f64, side: Side) -> Result<(), DriveError> {
        self.move_axis(Axis::Strafe, inches.abs() * side.sign())
            .await
    }

    /// Turn in place by an angle in degrees. Positive is clockwise.
    pub async fn turn_for(&mut self, degrees: f64) -> Result<(), DriveError> {
        self.move_axis(Axis::Turn, degrees).await
    }

    // Work out how far the wheels must turn, then run the move
    async fn move_axis(&mut self, axis: Axis, amount: f64) -> Result<(), DriveError> {
        let inches = K::wheel_inches(axis, amount, self.track_width, self.wheelbase)?;
        let target = inches_to_degrees(
            inches,
            Some(self.wheel_size / 2.0),
            self.external_gear_ratio,
        );
        self.run_axis(axis, target).await;
        Ok(())
    }

    // Move until the target is reached, then stop.
    // Target is in motor degrees. Uses a simple P loop.
    async fn run_axis(&mut self, axis: Axis, target: f64) {
        self.kinematics.reset_encoders();

        let start = Instant::now();
        let mut settled_since: Option<Instant> = None;

        while start.elapsed() < AUTO_TIMEOUT {
            let error = target - self.kinematics.travel(axis);

            if error.abs() < AUTO_TOLERANCE_DEG {
                // Close enough. Stop pushing and see if it stays here.
                let since = *settled_since.get_or_insert_with(Instant::now);
                if since.elapsed() >= AUTO_SETTLE_TIME {
                    break;
                }
                self.kinematics.apply(axis, 0.0);
            } else {
                settled_since = None;
                // Speed grows with the error, but never goes under the min or over the max
                let volts = (error * AUTO_KP)
                    .abs()
                    .clamp(AUTO_MIN_VOLTS, AUTO_MAX_VOLTS)
                    .copysign(error);
                self.kinematics.apply(axis, volts);
            }

            sleep(Motor::WRITE_INTERVAL).await;
        }

        self.kinematics.stop();
    }
}
