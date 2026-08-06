/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: main.rs                                 */
/*    Author: Andrew Bobay                          */
/*    Date Created: Sep 23rd 2025 12:00PM           */
/*    Date Modified: Aug 1st 2026 14:00             */
/*    Description: Example Main file                */
/*                                                  */
/* ------------------------------------------------ */

// To build the file run command
// cargo v5 build
// to upload the file run the command
// cargo v5 upload --slot # --release

use autons::{
    prelude::*,
    simple::{SimpleSelect, route},
};
use vexide::prelude::*;
pub mod packages;

struct Robot {}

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

        loop {}
    }
}

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let robot = Robot {};

    robot
        .compete(SimpleSelect::new(
            peripherals.display,
            [route!("Test Auto", Robot::test_auto)],
        ))
        .await;
}
