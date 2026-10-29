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

/* Example Implementation
 *
 *
 *
 *
 *
 *
 */

use vexide::smart::{SmartPort, imu::InertialSensor};
use std::time::Instant;

struct VexInertial{
    last_heading: f64,
    curr_heading: f64,
    inertial: InertialSensor

}
impl VexInertial{
    pub fn new(port: SmartPort) -> Self{
        Self {
        inertial: InertialSensor::new(SmartPort),
        last_heading: 0.0,
        curr_heading: 0.0
    }}

    pub fn angle(&mut self)->f64{
        last_heading = curr_heading;
        curr_heading = self.inertial.heading();
        curr_heading
    }
    pub async fn calibrate(&mut self){
        println!("Calibrating IMU");
        _ = controller.try_set_text("Calibrating...", 1, 1);
        let imu_calibration_start = Instant::now();

        if imu.calibrate().await.is_err() {
            eprintln!("Calibration fail!");
            _ = controller.try_set_text("Calibration fail!    ", 1, 1);
            return;
        }
        self.curr_heading = 0.0;
        self.last_heading = 0.0;
        println!("Sensor was calibrated while facing: {:?}", status.physical_orientation());
    }

    pub fn reset(&mut self){
        self.inertial.reset_rotation();

    }
    pub fn rotation(&mut self){
        self.inertial.rotation();
    }
}
