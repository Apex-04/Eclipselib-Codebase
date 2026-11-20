/* ------------------------------------------------ */
/*                                                  */
/*    Project: Eclipselib Template                  */
/*    File: robot.rs                                */
/*    Author: AUTHOR NAME                           */
/*    Date Created: Nov 15th 2026 14:00             */
/*    Date Modified: Nov 15th 2026 20:45            */
/*    Description: Main file for blue robot         */
/*                                                  */
/* ------------------------------------------------ */

use vexide::{prelude::*, smart::rotation::RotationSensor};
use packages::eclipse::hardware::{
    drivetrain::{Drivetrain, TankKinematics},  motor_group::MotorGroup
};


pub struct Robot {
    pub drivetrain: Drivetrain<TankKinematics>,
    pub controller: Controller,
}

impl Robot {
    pub async fn new(peripherals: Peripherals) -> (Self, Display) {
        let display = peripherals.display;
        let controller = peripherals.primary_controller;

        // --- Drivetrain (6 Motors total: 3 Left, 3 Right, Blue Cartridge) ---
        let left_motors = MotorGroup::new(
            vec![
                Motor::new(peripherals.port_1, Gearset::Blue, Direction::Forward),
                Motor::new(peripherals.port_2, Gearset::Blue, Direction::Forward),
                Motor::new(peripherals.port_3, Gearset::Blue, Direction::Forward),
            ],
            None,
            12.0,
        );

        let right_motors = MotorGroup::new(
            vec![
                Motor::new(peripherals.port_4, Gearset::Blue, Direction::Reverse),
                Motor::new(peripherals.port_5, Gearset::Blue, Direction::Reverse),
                Motor::new(peripherals.port_6, Gearset::Blue, Direction::Reverse),
            ],
            None,
            12.0,
        );

        let kinematics = TankKinematics::new(left_motors, right_motors);
        let drivetrain = Drivetrain::new(kinematics, 42.0 / 60.0, 3.25, Gearset::Blue);


        let robot = Self {
            drivetrain,
            inertial,
            intake,
            lift,
            controller,
        };

        (robot, display)
    }
}
