/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: heading.rs                              */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 1st 2026 14:00             */
/*    Description: Heading Format that can be read  */
/*                 by the rest of eclipselib        */
/*                                                  */
/* ------------------------------------------------ */

pub struct Heading{
    angle: f64
}

impl Heading{
    pub fn new(&mut self, angle: f64)->Self{
        Self{angle}
    }
}
