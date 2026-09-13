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

pub struct Solonoid{
    solonoid: AdiDigitalOut,
    is_high: bool
}
impl Solonoid{
    pub fn new(&mut self, port: AdiPort) -> Self{
        Self{
            solonoid: AdiDigitalOut::new(port),
            is_high: false
        }
    }
    pub fn open(&mut self){
        let _ = self.solonoid.set_high();
        self.is_high = true
    }
    pub fn close(&mut self){
        let _ = self.solonoid.set_low();
        self.is_high = false
    }
    //returns `true` if toggle is set to `high`
    pub fn toggle(&mut self) -> bool{
        if self.is_high{
            self.close()
        } else {
            self.open();
        }
        self.is_high
    }
}


pub struct SolonoidGroup{
    solonoids: Vec<Solonoid>,
    is_high: bool
}
impl SolonoidGroup{
    pub fn new(&mut self, solonoids: Vec<Solonoid>) -> Self{
        Self { solonoids, is_high: false }
    }
    pub fn open(&mut self){
        for s in self.solonoids.iter_mut(){
            s.open()
        }
    }
    pub fn close(&mut self){
        for s in self.solonoids.iter_mut(){
            s.close()
        }

    }
    pub fn toggle(&mut self) -> bool{
        for s in self.solonoids.iter_mut(){
            let _ = s.toggle();
        }
        self.is_high = !self.is_high;
        self.is_high
    }
}
