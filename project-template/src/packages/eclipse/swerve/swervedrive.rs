/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: swervedrive.rs                          */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 1st 2026 14:00             */
/*    Description: Swervedrive                      */
/*                                                  */
/* ------------------------------------------------ */

use crate::packages::eclipse::{software::spline::Spline, swerve::module::SwerveModule};

pub struct QuadSwerveDrive{
    front_left: SwerveModule,
    front_right: SwerveModule,
    back_left: SwerveModule,
    back_right: SwerveModule,
    spline: Spline
}
