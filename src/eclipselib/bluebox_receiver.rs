// Intentially Dead code as it is unimplemented

/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: bluebox_receiver.rs                     */
/*    Author: Andrew Bobay                          */
/*    Date Created: Apr 2nd 2026 10:20              */
/*    Date Modified: Jul 30th 2026 18:50            */
/*    Description: Interfacing with the             */
/*                 Blue Box System                  */
/*                                                  */
/* ------------------------------------------------ */

// Serial Packet Reference
/*
 * Current Position
 * X Coordinate
 * Y Cooridate
 * Yaw (Unimplemented Right Now, use External IMU)
 *
 * Last Position (Used to calculate Delta's)
 * X Coordinate
 * Y Coordinate
 * Yaw (Unimplemented Right Now, use External IMU)
 *
 */
#![allow(dead_code)]
use std::time::Instant;

use vexide::{prelude::*, smart::serial::SerialPort};

const PKT_START: u8 = 0xAA;
const PKT_END: u8 = 0xFF;
const PKT_SIZE: usize = 8;

#[derive(Debug, Clone, Copy, Default)]
pub struct BBpos {
    pub x_mm: f32,
    pub y_mm: f32,
    pub heading_deg: f32,
    pub dt_us: u32,
}

pub struct Bluebox {
    uart: SerialPort,
    last: Instant,
    pos: BBpos,
}

impl Bluebox {
    pub fn new(port: SerialPort) -> Self {
        Self {
            uart: port,
            last: Instant::now(),
            pos: BBpos::default(),
        }
    }

    /// Call once per PID cycle (non-blocking)
    pub fn update(&mut self) {
        if self.uart.unread_bytes().unwrap_or(0) < PKT_SIZE {
            return;
        }
        // sync on 0xAA
        loop {
            if self.uart.read_byte() == Some(PKT_START) {
                break;
            }
            if self.uart.unread_bytes().unwrap_or(0) < PKT_SIZE - 1 {
                return;
            }
        }
        let mut b = [0u8; 7];
        for i in 0..7 {
            b[i] = self.uart.read_byte().unwrap_or(0);
        }
        if b[6] != PKT_END {
            return;
        }
        let chk = b[0..5].iter().fold(0u8, |acc, &v| acc ^ v);
        if chk != b[5] {
            return;
        }
        let dx = b[0] as i8;
        let dy = b[1] as i8;
        let dt = self.last.elapsed().as_micros() as u32;
        self.last = Instant::now();
        const SCALE: f32 = 2.5; // mm per count at ~80 mm height
        self.pos.x_mm += dx as f32 * SCALE;
        self.pos.y_mm += dy as f32 * SCALE;
        self.pos.dt_us = dt;
    }

    /// Latest fused position
    pub fn get(&self) -> BBpos {
        self.pos
    }
}
