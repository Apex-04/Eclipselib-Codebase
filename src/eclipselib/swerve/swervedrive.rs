/* ------------------------------------------------ */
/*                                                  */
/*    Project: vexide-eclipselib / swerve           */
/*    File: swervedrive.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Sep 23rd 2025 12:00PM           */
/*    Date Modified: Feb 16th 2025 5:00PM           */
/*    Description: swerve drive module              */
/*                                                  */
/* ------------------------------------------------ */
use core::f64::consts::PI;

use vexide::{controller::ControllerState, prelude::*};

use crate::eclipselib;

pub struct SwerveBase {
    position: eclipselib::spline::Spline,
    inertial: InertialSensor,
    pid: eclipselib::pid::PIDController,
}

impl SwerveBase {
    pub fn new(inertial: InertialSensor, pid: eclipselib::pid::PIDController) -> Self {
        Self {
            position: eclipselib::spline::spline(0.0, 0.0, 0.0),
            inertial,
            pid,
        }
    }

    pub fn position(&self) -> &eclipselib::spline::Spline {
        &self.position
    }

    pub fn position_mut(&mut self) -> &mut eclipselib::spline::Spline {
        &mut self.position
    }

    pub fn update_position(&mut self, target_spline: eclipselib::spline::Spline) {
        self.position = target_spline;
    }

    pub fn calculate_approach_angle(&self, target_spline: &eclipselib::spline::Spline) -> f64 {
        let north_error = target_spline.north() - self.position.north();
        let west_error = target_spline.west() - self.position.west();
        let angle = north_error.atan2(west_error) * (180.0 / PI);
        angle
    }
}

pub struct DualSwerveDrive {
    base: SwerveBase,
    left_module: eclipselib::swerve::swervemod::SwerveModule,
    right_module: eclipselib::swerve::swervemod::SwerveModule,
}

impl DualSwerveDrive {
    pub fn new(
        left_module: eclipselib::swerve::swervemod::SwerveModule,
        right_module: eclipselib::swerve::swervemod::SwerveModule,
        inertial: InertialSensor,
        pid: eclipselib::pid::PIDController,
    ) -> Self {
        Self {
            base: SwerveBase::new(inertial, pid),
            left_module,
            right_module,
        }
    }

    pub fn position(&self) -> &eclipselib::spline::Spline {
        self.base.position()
    }

    pub fn position_mut(&mut self) -> &mut eclipselib::spline::Spline {
        self.base.position_mut()
    }

    pub fn update_position(&mut self, target_spline: eclipselib::spline::Spline) {
        self.base.update_position(target_spline);
    }

    pub fn calculate_approach_angle(&self, target_spline: &eclipselib::spline::Spline) -> f64 {
        self.base.calculate_approach_angle(target_spline)
    }

    pub async fn opc_drive(&mut self, controller_state: ControllerState) {
        let axis3 = controller_state.left_stick.x();
        let axis4 = controller_state.left_stick.y();
        let axis1 = controller_state.right_stick.x();
        // Add drive logic
    }

    pub async fn drive_to_coordinates(&mut self, target: eclipselib::spline::Spline) {
        let north_error = target.north() - self.position().north();
        let west_error = target.west() - self.position().west();
        let angle = north_error.atan2(west_error) * (180.0 / PI);
        let error = (north_error.powf(2.0) + west_error.powf(2.0)).powf(0.5);
        // Add navigation logic
    }
}

pub struct QuadSwerveDrive {
    base: SwerveBase,
    backleft_module: eclipselib::swerve::swervemod::SwerveModule,
    backright_module: eclipselib::swerve::swervemod::SwerveModule,
    frontleft_module: eclipselib::swerve::swervemod::SwerveModule,
    frontright_module: eclipselib::swerve::swervemod::SwerveModule,
}

impl QuadSwerveDrive {
    pub fn new(
        backleft_module: eclipselib::swerve::swervemod::SwerveModule,
        backright_module: eclipselib::swerve::swervemod::SwerveModule,
        frontleft_module: eclipselib::swerve::swervemod::SwerveModule,
        frontright_module: eclipselib::swerve::swervemod::SwerveModule,
        inertial: InertialSensor,
        pid: eclipselib::pid::PIDController,
    ) -> Self {
        Self {
            base: SwerveBase::new(inertial, pid),
            backleft_module,
            backright_module,
            frontleft_module,
            frontright_module,
        }
    }

    pub fn position(&self) -> &eclipselib::spline::Spline {
        self.base.position()
    }

    pub fn position_mut(&mut self) -> &mut eclipselib::spline::Spline {
        self.base.position_mut()
    }

    pub fn update_position(&mut self, target_spline: eclipselib::spline::Spline) {
        self.base.update_position(target_spline);
    }

    pub fn calculate_approach_angle(&self, target_spline: &eclipselib::spline::Spline) -> f64 {
        self.base.calculate_approach_angle(target_spline)
    }

    pub async fn opc_drive(&mut self, controller_state: ControllerState) {
        let axis3 = controller_state.left_stick.x();
        let axis4 = controller_state.left_stick.y();
        let axis1 = controller_state.right_stick.x();
        // Add your drive logic here
    }

    pub async fn drive_to_coordinates(&mut self, target: eclipselib::spline::Spline) {
        // Add your navigation logic here
    }
}
