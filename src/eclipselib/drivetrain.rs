/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: drivetrain.rs                           */
/*    Author: Andrew Bobay                          */
/*    Date Created: Apr 22nd 2026 9:00AM            */
/*    Date Modified: Jul 30th 2026 18:50            */
/*    Description: Drivetrain (with generics)       */
/*                                                  */
/* ------------------------------------------------ */

use vexide::{controller::ControllerState, prelude::*, smart::PortError};

use crate::eclipselib;

// ── Sensor slot types
pub struct NoSensor;
pub struct WithInertial(pub InertialSensor);
pub struct WithAnalogOdometry(pub eclipselib::odometry::AnalogOdometry); // has built-in inertial
pub struct WithBluebox(pub eclipselib::bluebox_receiver::Bluebox); // has built-in inertial

// ── Drivetrain macro
macro_rules! define_drivetrain {
    ($name:ident { $($field:ident : $ty:ty),* $(,)? }) => {

        pub struct $name<I, O, B> {
            $($field: $ty,)*
            inertial: I,
            odometry: O,
            bluebox:  B,
        }

        impl $name<NoSensor, NoSensor, NoSensor> {
            pub fn new($($field: $ty),*) -> Self {
                Self { $($field,)* inertial: NoSensor, odometry: NoSensor, bluebox: NoSensor }
            }
        }

        impl<I, O, B> $name<I, O, B> {
            pub fn with_inertial(self, s: InertialSensor) -> $name<WithInertial, O, B> {
                $name {
                    $($field: self.$field,)*
                    inertial: WithInertial(s),
                    odometry: self.odometry,
                    bluebox: self.bluebox,
                }
            }
            pub fn with_odometry(self, s: eclipselib::odometry::AnalogOdometry) -> $name<I, WithAnalogOdometry, B> {
                $name {
                    $($field: self.$field,)*
                    inertial: self.inertial,
                    odometry: WithAnalogOdometry(s),
                    bluebox: self.bluebox,
                }
            }
            pub fn with_bluebox(self, s: eclipselib::bluebox_receiver::Bluebox) -> $name<I, O, WithBluebox> {
                $name {
                    $($field: self.$field,)*
                    inertial: self.inertial,
                    odometry: self.odometry,
                    bluebox: WithBluebox(s),
                }
            }
        }
    };
}

// ── Drivetrain definitions
define_drivetrain!(TankDrive { left: eclipselib::motor::MotorGroup, right: eclipselib::motor::MotorGroup, gear_ratio: f64, wheel_size: f64, gear_set: Gearset, pid: Option<eclipselib::pid::PIDController> });
define_drivetrain!(XDrive    { east: eclipselib::motor::MotorGroup, west: eclipselib::motor::MotorGroup, gear_ratio: f64, wheel_size: f64, gear_set: Gearset, pid: Option<eclipselib::pid::PIDController>});
define_drivetrain!(MecanumDrive   { left: eclipselib::motor::MotorGroup, right: eclipselib::motor::MotorGroup, gear_ratio: f64, wheel_size: f64, gear_set: Gearset, pid: Option<eclipselib::pid::PIDController>});
define_drivetrain!(MecomniDrive  { left: eclipselib::motor::MotorGroup, right: eclipselib::motor::MotorGroup, gear_ratio: f64, wheel_size: f64, gear_set: Gearset, pid: Option<eclipselib::pid::PIDController>});

// ── impl: all configs
impl<I, O, B> TankDrive<I, O, B> {
    pub fn opc_drive(controller_state: ControllerState) {
        // Arcade Drive (Axis 3 and 1)
    }

    // Stop
    // Set PID
    // Clear PID
    // Set PID Target
}

// ── impl: WithInertial
impl<O, B> TankDrive<WithInertial, O, B> {
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithAnalogOdometry
impl<I, B> TankDrive<I, WithAnalogOdometry, B> {}
// Get Spline
// Get Heading
// Drive
// Turn

// ── impl: WithBluebox
impl<I, O> TankDrive<I, O, WithBluebox> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: all configs
impl<I, O, B> XDrive<I, O, B> {
    pub fn opc_drive(controller_state: ControllerState) {
        // Feild oriented control (axis 3 and 4) with Axis 1 for tranlation
    }
    // Stop
    // Set PID
    // Clear PID
    // Set PID Target
}

// ── impl: WithInertial
impl<O, B> XDrive<WithInertial, O, B> {
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithAnalogOdometry
impl<I, B> XDrive<I, WithAnalogOdometry, B> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithBluebox
impl<I, O> XDrive<I, O, WithBluebox> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: all configs
impl<I, O, B> MecanumDrive<I, O, B> {
    pub fn opc_drive(controller_state: ControllerState) {
        // Feild oriented control (axis 3 and 4) with Axis 1 for tranlation
    }
    // Stop
    // Set PID
    // Clear PID
    // Set PID Target
}

// ── impl: WithInertial
impl<O, B> MecanumDrive<WithInertial, O, B> {
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithAnalogOdometry
impl<I, B> MecanumDrive<I, WithAnalogOdometry, B> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithBluebox
impl<I, O> MecanumDrive<I, O, WithBluebox> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: all configs
impl<I, O, B> MecomniDrive<I, O, B> {
    pub fn opc_drive(controller_state: ControllerState) {
        // Feild oriented control (axis 3 and 4) with Axis 1 for tranlation
    }
    // Stop
    // Set PID
    // Clear PID
    // Set PID Target
}

// ── impl: WithInertial
impl<O, B> MecomniDrive<WithInertial, O, B> {
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithAnalogOdometry
impl<I, B> MecomniDrive<I, WithAnalogOdometry, B> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}

// ── impl: WithBluebox
impl<I, O> MecomniDrive<I, O, WithBluebox> {
    // Get Spline
    // Get Heading
    // Drive
    // Turn
}
