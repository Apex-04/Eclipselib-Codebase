/* ------------------------------------------------ */
/*                                                  */
/*    Project: eclipselib                           */
/*    File: spline.rs                               */
/*    Author: Andrew Bobay                          */
/*    Date Created: Aug 1st 2026 14:00              */
/*    Date Modified: Aug 6th 2026 4:30 //shut       */
/*    Description: Coordiante System to be read     */
/*                 by the rest of Eclipselib        */
/*                                                  */
/* ------------------------------------------------ */

/* Modules and Sub Modules
 * Spline: The Data used for Robot Navigation
 * Point: a singlular point with no Delta
 */

#[derive(Clone, Copy, Debug, Default)]
// Coordinate are based on Red alliance, Right corner
pub struct Point {
    pub north: f64, // Torwards Blue Alliance Station
    pub west: f64,  // Towards Head Referee Station
    pub up: f64,    // Vertical position (Unused in Vex Override and RECF Pinnacle)
}

impl Point {
    /// Creates a new point, A point should never be initialized on it's own instead best practice is to use `spline`s for coordinate behavior
    pub fn new(north: f64, west: f64, up: f64) -> Self {
        Self { north, west, up }
    }

    /// returns the distance between the `current` `point` and some `other` `point`
    pub fn distance_to(&self, other: &Point) -> f64 {
        (self.north - other.north).hypot(self.west - other.west)
    }

    /// returns the angle from the `current` `point` and the some `other` `point`
    pub fn angle_to(&self, other: &Point) -> f64 {
        (other.north - self.north).atan2(other.west - self.west)
    }
}

pub struct Spline {
    current: Point,
    previous: Point, // Previous position for velocity/derivative calculation
}

impl Spline {
    pub fn new(north: f64, west: f64, up: f64) -> Self {
        let p = Point::new(north, west, up);
        Self {
            current: p,
            previous: p,
        }
    }

    /// updates values within the Spline, returns the delta as a tuple
    pub fn update(&mut self, north: f64, west: f64, up: f64) -> (f64, f64, f64) {
        let new = Point::new(north, west, up);
        self.previous = self.current;
        let delta = (
            new.north - self.current.north,
            new.west - self.current.west,
            new.up - self.current.up,
        );
        self.current = new;
        delta
    }

    /// returns `current` position as a tuple
    pub fn position(&self) -> (f64, f64, f64) {
        (self.current.north, self.current.west, self.current.up)
    }

    /// returns `previous` position as a tuple
    pub fn previous_position(&self) -> (f64, f64, f64) {
        (self.previous.north, self.previous.west, self.previous.up)
    }

    /// returns the distance between the `current` `spline` and some `other` `spline`
    pub fn distance_to(&self, other: &Spline) -> f64 {
        self.current.distance_to(&other.current)
    }
    /// returns the angle from the `current` `spline` and the some `other` `spline`
    pub fn angle_to(&self, other: &Spline) -> f64 {
        self.current.angle_to(&other.current)
    }
}
