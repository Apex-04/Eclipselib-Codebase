use autons::{
    prelude::*,
    simple::{SimpleSelect, route},
};

use vexide::{prelude::*, smart::motor::BrakeMode::{self, Brake}};
use project_template::packages::eclipse::software::opcontrol;

mod robot;
use robot::Robot;

impl Robot {
    async fn test_auto(&mut self) {}
}

impl SelectCompete for Robot {
    async fn connected(&mut self) {
        println!("Pre-Initiated");
    }
    async fn disconnected(&mut self) {
        println!("Controller Disconnected")
    }
    async fn disabled(&mut self) {
        println!("Awaiting Competition")
    }
    async fn driver(&mut self) {
        println!("Driver!");

        let mut lift_moving = false;
        let mut claw_moving = false;

        loop {
            let state = self.controller.state().unwrap_or_default();

            // Tank drive with arcade control
            // Left stick Y drives, right stick X turns
            self.drivetrain.opc_drive(&state);

            // Lift on the left shoulder buttons: L1 up, L2 down
            opcontrol::mtr_controller(
                &mut self.lift.lift_motor,
                state.button_l1.is_pressed(),
                state.button_l2.is_pressed(),
                &mut lift_moving,
                BrakeMode::Hold
            );

            // Claw on the right shoulder buttons: R1 open, R2 close
            opcontrol::mtr_controller(
                &mut self.lift.claw_motor,
                state.button_r1.is_pressed(),
                state.button_r2.is_pressed(),
                &mut claw_moving,
                BrakeMode::Hold,
            );

            vexide::time::sleep(core::time::Duration::from_millis(10)).await;        }
    }
}

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let (robot, display) = Robot::new(peripherals).await;

    robot
        .compete(SimpleSelect::new(
            display,
            [route!("Test Auto", Robot::test_auto)],
        ))
        .await;
}
