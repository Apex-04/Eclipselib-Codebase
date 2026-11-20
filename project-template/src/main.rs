/* ------------------------------------------------ */
/*                                                  */
/*    Project: EclipseLib Template                  */
/*    File: main.rs                                 */
/*    Author: AUTHOR NAME                           */
/*    Date Created: Nov 15th 2026 14:00             */
/*    Date Modified: Nov 15th 2026 20:45            */
/*    Description: Robot definition for blue robot  */
/*                                                  */
/* ------------------------------------------------ */
mod robot;

use autons::{
    prelude::*,
    simple::{route, SimpleSelect},
};
use robot::Robot;
use vexide::prelude::*;

impl Robot {
    async fn auto_one(&mut self) {
        println!("Running an auto");
    }
}

impl SelectCompete for Robot {
    async fn connected(&mut self) {
        println!("Pre-Initiated");
    }

    async fn disconnected(&mut self) {
        println!("Controller Disconnected");
    }

    async fn disabled(&mut self) {
        println!("Awaiting Competition");
    }

    async fn driver(&mut self) {
        println!("Driver Control Active!");

        loop {
            if let Ok(controller_state) = self.controller.state() {
                self.drivetrain.opc_drive(&controller_state);
            }

            // Yield briefly to prevent busy-looping
            vexide::time::sleep(core::time::Duration::from_millis(10)).await;
        }
    }
}

#[vexide::main]
async fn main(peripherals: Peripherals) {
    println!("Initializing Robot Main Program...");

    let (mut robot, display) = Robot::new(peripherals).await;

    // Calibrate inertial sensor on startup
    robot.inertial.calibrate().await;
    println!("Robot Calibrated and Ready for Selection!");

    // Launch competition control with SimpleSelect containing Skills, Quals, and Elims
    robot
        .compete(SimpleSelect::new(
            display,
            [
                route!("Auto 1", Robot::auto_one),
            ],
        ))
        .await;
}
