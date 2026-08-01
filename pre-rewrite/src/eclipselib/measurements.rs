/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: measurements.rs                         */
/*    Author: Andrew Bobay                          */
/*    Date Created: Feb 16th 2026 5:30PM            */
/*    Date Modified: Feb 16th 2026 5:30PM           */
/*    Description: Eclipselib measurement           */
/*                 conversions                      */
/*                                                  */
/* ------------------------------------------------ */
use core::f64::consts::PI;

/// Converts inches to degrees
pub fn inches_to_degrees(inches: f64, wheel_rad: Option<f64>, external_gear_ratio: f64) -> f64 {
    let wheel_rad = wheel_rad.unwrap_or(3.25); // Defaults to 3.25 in wheels
    let wheel_circumference = 2.0 * PI * wheel_rad;
    let revolutions = (inches / wheel_circumference) * external_gear_ratio;
    revolutions * 360.0
}

/// Converts degrees to inches
pub fn degrees_to_inches(degrees: f64, wheel_rad: Option<f64>, external_gear_ratio: f64) -> f64 {
    let revolutions = degrees / 360.0;
    let wheel_rad = wheel_rad.unwrap_or(3.25); // Defaults to 3.25 in wheels
    let wheel_circumference = 2.0 * PI * wheel_rad;
    (revolutions / external_gear_ratio) * wheel_circumference
}

/// Converts centimeters to degrees
pub fn cm_to_degrees(cm: f64, wheel_rad: Option<f64>, external_gear_ratio: f64) -> f64 {
    let wheel_rad = wheel_rad.unwrap_or(8.255); // Defaults to 8.255 cm wheels
    let wheel_circumference = 2.0 * PI * wheel_rad;
    let revolutions = (cm / wheel_circumference) * external_gear_ratio;
    revolutions * 360.0
}

/// Converts degrees to centimeters
pub fn degrees_to_cm(degrees: f64, wheel_rad: Option<f64>, external_gear_ratio: f64) -> f64 {
    let revolutions = degrees / 360.0;
    let wheel_rad = wheel_rad.unwrap_or(8.255); // Defaults to 8.255 cm wheels
    let wheel_circumference = 2.0 * PI * wheel_rad;
    (revolutions / external_gear_ratio) * wheel_circumference
}

/// Normalize an angle to the range [-π, π]
pub fn normalize_angle(angle: f64) -> f64 {
    ((angle + PI) % (2.0 * PI)) - PI
}
