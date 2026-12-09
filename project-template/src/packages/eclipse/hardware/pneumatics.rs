/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: solonoid.rs                             */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Sep 13th 2026 02:00            */
/*    Description: extending functionality of       */
/*                 VEX and SMC Solonoids            */
/*                                                  */
/* ------------------------------------------------ */
use vexide::{adi::AdiPort, prelude::*};

pub struct Solonoid {
    solonoid: AdiDigitalOut,
    is_high: bool,
}

impl Solonoid {
    pub fn new(port: AdiPort) -> Self {
        Self {
            solonoid: AdiDigitalOut::new(port),
            is_high: false,
        }
    }

    pub fn open(&mut self) {
        let _ = self.solonoid.set_high();
        self.is_high = true;
    }

    pub fn close(&mut self) {
        let _ = self.solonoid.set_low();
        self.is_high = false;
    }

    /// Flips the solenoid. Returns true if it is now open.
    pub fn toggle(&mut self) -> bool {
        if self.is_high {
            self.close();
        } else {
            self.open();
        }
        self.is_high
    }

    /* ----------------- Op Control ----------------- */

    /// One button opens, the other closes.
    pub fn pneu_controller(&mut self, btn_open: bool, btn_close: bool) {
        if btn_open {
            self.open();
        } else if btn_close {
            self.close();
        }
    }

    /// Flips the solenoid once per button press.
    pub fn pneu_toggle(&mut self, btn: bool, was_pressed: &mut bool) {
        if btn && !*was_pressed {
            self.toggle();
        }
        *was_pressed = btn;
    }
}

pub struct SolonoidGroup {
    solonoids: Vec<Solonoid>,
    is_high: bool,
}

impl SolonoidGroup {
    pub fn new(solonoids: Vec<Solonoid>) -> Self {
        Self {
            solonoids,
            is_high: false,
        }
    }

    pub fn open(&mut self) {
        for s in self.solonoids.iter_mut() {
            s.open();
        }
        self.is_high = true;
    }

    pub fn close(&mut self) {
        for s in self.solonoids.iter_mut() {
            s.close();
        }
        self.is_high = false;
    }

    /// Flips the whole group. Returns true if it is now open.
    /// Uses the group state, so every solenoid ends up the same.
    pub fn toggle(&mut self) -> bool {
        if self.is_high {
            self.close();
        } else {
            self.open();
        }
        self.is_high
    }

    /* ----------------- Op Control ----------------- */

    /// One button opens, the other closes.
    pub fn pneu_controller(&mut self, btn_open: bool, btn_close: bool) {
        if btn_open {
            self.open();
        } else if btn_close {
            self.close();
        }
    }

    /// Flips the group once per button press.
    pub fn pneu_toggle(&mut self, btn: bool, was_pressed: &mut bool) {
        if btn && !*was_pressed {
            self.toggle();
        }
        *was_pressed = btn;
    }
}
