// You will need to change "project_template to whatever your project name is"
use project_template::packages::eclipse::hardware::{
    drivetrain::{Drivetrain, TankKinematics},
    motor::SmartMotor,
    motor_group::MotorGroup,
};
use vexide::prelude::*;

pub struct Robot {
    pub drivetrain: Drivetrain<TankKinematics>,
    pub lift: SmartMotor,
    pub claw: SmartMotor,
    pub controller: Controller,
}

impl Robot {
    pub async fn new(peripherals: Peripherals) -> (Self, Display) {
        let display = peripherals.display;
        let controller = peripherals.primary_controller;

        // --- Drivetrain (2 Left, 2 Right, Blue Cartridge) ---
        let left_motors = MotorGroup::new(
            vec![
                Motor::new(peripherals.port_18, Gearset::Blue, Direction::Reverse),
                Motor::new(peripherals.port_17, Gearset::Blue, Direction::Reverse),
            ],
            None,
            12.0,
        );

        let right_motors = MotorGroup::new(
            vec![
                Motor::new(peripherals.port_19, Gearset::Blue, Direction::Forward),
                Motor::new(peripherals.port_6, Gearset::Blue, Direction::Forward),
            ],
            None,
            12.0,
        );

        let kinematics = TankKinematics::new(left_motors, right_motors, None);
        let drivetrain = Drivetrain::new(kinematics, 42.0 / 60.0, 3.25, Gearset::Blue);

        let lift = SmartMotor::new(peripherals.port_15, Gearset::Red, false, 12.0);
        let claw = SmartMotor::new(peripherals.port_2, Gearset::Green, false, 12.0);

        let robot = Self {
            drivetrain,
            lift,
            claw,
            controller,
        };

        (robot, display)
    }
}
