use autons::{
    prelude::*,
    simple::{SimpleSelect, route},
};
use vexide::{
    prelude::*,
    smart::motor::BrakeMode::{self},
};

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

        let mut claw_was_pressed = false;
        let mut claw_moving = false;
        let mut lift_moving = false;

        loop {
            let state = self.controller.state().unwrap_or_default();

            // Tank drive with arcade control
            // Left stick Y drives, right stick X turns
            self.drivetrain.opc_drive(&state);
            // Lift on the left shoulder buttons: L1 up, L2 down
            self.lift.mtr_controller(
                state.button_l1.is_pressed(),
                state.button_l2.is_pressed(),
                &mut lift_moving,
                BrakeMode::Hold,
            );

            // Claw toggle on R1
            self.claw.mtr_toggle(
                state.button_r1.is_pressed(),
                &mut claw_was_pressed,
                &mut claw_moving,
                BrakeMode::Hold,
            );

            vexide::time::sleep(core::time::Duration::from_millis(10)).await;
        }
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
