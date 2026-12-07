use project_template::packages::eclipse::hardware::{
    drivetrain::{Drivetrain, TankKinematics},
    motor_group::MotorGroup,
};
use vexide::prelude::*;

pub struct LiftSubsystem {
    pub lift_motor: MotorGroup,
    pub claw_motor: MotorGroup,
}

pub struct Robot {
    pub drivetrain: Drivetrain<TankKinematics>,
    pub lift: LiftSubsystem,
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

        let kinematics = TankKinematics::new(left_motors, right_motors);
        let drivetrain = Drivetrain::new(kinematics, 42.0 / 60.0, 3.25, Gearset::Blue);

        // --- Lift Subsystem ---
        // Lift is 1 V5 motor with a Blue cartridge
        let lift_motor = MotorGroup::new(
            vec![Motor::new(
                peripherals.port_15,
                Gearset::Blue,
                Direction::Reverse,
            )],
            None,
            12.0,
        );
        // Claw is 1 V5 motor with a Green cartridge
        let claw_motor = MotorGroup::new(
            vec![Motor::new(
                peripherals.port_2,
                Gearset::Green,
                Direction::Forward,
            )],
            None,
            12.0,
        );

        let lift = LiftSubsystem {
            lift_motor,
            claw_motor,
        };

        let robot = Self {
            drivetrain,
            lift,
            controller,
        };

        (robot, display)
    }
}
