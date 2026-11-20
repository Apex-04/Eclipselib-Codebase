/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: inertial.rs                             */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Sep 8th 2026 15:00             */
/*    Description: reading the VEX Inertial Sesnor  */
/*                                                  */
/* ------------------------------------------------ */
// src/packages/eclipse/hardware/inertial.rs

use vexide::{prelude::*, math::Angle, smart::SmartPort};

pub struct InertialWrapper {
    pub inertial: InertialSensor,
    pub curr_heading: Angle,
    pub last_heading: Angle,
}

impl InertialWrapper {
    pub async fn new(port: SmartPort) -> Self {
        let inertial = InertialSensor::new(port);
        Self {
            inertial,
            curr_heading: Angle::ZERO,
            last_heading: Angle::ZERO,
        }
    }

    pub async fn calibrate(&mut self) {
        self.last_heading = self.curr_heading;
        if let Ok(heading) = self.inertial.heading() {
            self.curr_heading = heading;
        }

        if self.inertial.calibrate().await.is_err() {
            println!("Calibration fail!");
        } else if let Ok(status) = self.inertial.physical_orientation() {
            println!("Sensor was calibrated while facing: {:?}", status);
        }
    }

    pub fn update(&mut self) {
        self.last_heading = self.curr_heading;
        if let Ok(heading) = self.inertial.heading() {
            self.curr_heading = heading;
        }
    }
}
