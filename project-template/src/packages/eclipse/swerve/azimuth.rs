/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: aximuth.rs                              */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 10th 2026 1:55              */
/*    Date Modified: Aug 10th 2026 1:55             */
/*    Description: Azimuth Rotation Sensor          */
/*                                                  */
/* ------------------------------------------------ */

use vexide::smart::rotation::RotationSensor;

use crate::packages::eclipse::software::heading::Heading;

pub struct Azimuth{
    rotation: RotationSensor,
    cur_heading: Heading,
    prv_heading: Heading
}
