//! A barometer that is made up, for flights that were recorded without one.

use nalgebra::Vector3;

use crate::{Random, recording::Moment};

/// How a barometer errs.
///
/// The navigator knows of most of this, but not of all: the speed adds something else along each axis, the air is warmer than it believes, and the propellers make errors that last for a second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Barometer {
    /// Readings per second.
    pub rate: f64,
    /// Standard deviation of the new error of each reading, in m. Two chips of an ordinary flight controller (MS5611, 88 readings per second) had 0.23 and 0.29 m on the table.
    pub scatter: f64,
    /// The same for errors that last for about a second, as the flow around the propellers makes them, in m.
    pub flutter: f64,
    /// How fast the offset wanders, in m/√s. The chip on the table was off by 0.4 m after 100 s, so 0.04.
    pub drift: f64,
    /// How much of the pressure of the oncoming air gets into the case, as a part of 1: the standard deviation along each axis. 0.1 makes 0.6 m at 10 m/s, and 2.4 m at 20 m/s.
    pub leak: f64,
    /// How much warmer or colder than a standard day it is, in K (standard deviation).
    pub warmer: f64,
}

impl Barometer {
    /// One in the case of a drone, without much care. PX4 advises to change the case if the height is off by more than 2 m at full speed.
    pub const USUAL: Self = Self {
        rate: 50.0,
        scatter: 0.25,
        flutter: 0.25,
        drift: 0.05,
        leak: 0.1,
        warmer: 12.0,
    };

    /// Switches it on.
    #[must_use]
    pub fn start(self, random: &mut Random) -> Pressing {
        // The first two are the weather in Pa and the warmth.
        let day = random.vector();
        Pressing {
            kind: self,
            ground: 101_325.0 + 800.0 * day.x,
            warmth: self.warmer * day.y,
            leaks: random.vector() * self.leak,
            offset: 0.0,
            flutter: 0.0,
        }
    }
}

/// A barometer that is switched on.
#[derive(Clone, Copy, Debug)]
pub struct Pressing {
    kind: Barometer,
    /// The pressure at the height of the sea, in Pa.
    ground: f64,
    /// In K.
    warmth: f64,
    leaks: Vector3<f64>,
    /// Both in m.
    offset: f64,
    flutter: f64,
}

/// kg/m³.
const DENSITY: f64 = 1.2;

impl Pressing {
    /// The next reading in Pa, for where it really is. If there is wind, give it the velocity through the air.
    pub fn read(&mut self, truth: &Moment, height: f64, random: &mut Random) -> f64 {
        let kind = &self.kind;
        let fresh = random.vector();
        self.offset += kind.drift * kind.rate.recip().sqrt() * fresh.x;
        let kept = (-1.0 / kind.rate).exp();
        self.flutter = self.flutter * kept + kind.flutter * (1.0 - kept * kept).sqrt() * fresh.y;
        let off = self.offset + self.flutter + kind.scatter * fresh.z;
        // The air gets colder by 6.5 K for each km. This is that law for a day with another warmth.
        let sea = 288.15 + self.warmth;
        let still = self.ground * (1.0 - 0.0065 * (height + off) / sea).powf(5.255_88);
        let through = truth.orientation.inverse().act(&truth.velocity);
        let rushing = through.component_mul(&through) * (0.5 * DENSITY);
        still + rushing.dot(&self.leaks)
    }
}

#[cfg(test)]
mod tests {
    use trimline::{
        Rotation,
        navigation::{Geodetic, pressure_height},
    };

    use super::*;

    #[test]
    fn a_perfect_one_tells_the_height() {
        let kind = Barometer {
            scatter: 0.0,
            flutter: 0.0,
            drift: 0.0,
            leak: 0.0,
            warmer: 0.0,
            ..Barometer::USUAL
        };
        let mut random = Random::new(1);
        let mut barometer = Pressing {
            ground: 101_325.0,
            ..kind.start(&mut random)
        };
        let place = Geodetic {
            latitude: 0.4,
            longitude: 1.0,
            height: 0.0,
        };
        let truth = Moment {
            position: place.to_ecef(),
            velocity: Vector3::zeros(),
            orientation: Rotation::identity(),
            rate: Vector3::zeros(),
        };
        for height in [-100.0, 0.0, 50.0, 1000.0, 3000.0] {
            let pascals = barometer.read(&truth, height, &mut random);
            assert!((pressure_height(pascals) - height).abs() < 0.05, "{height}");
        }
        // From the table of the standard atmosphere.
        assert!((barometer.read(&truth, 1000.0, &mut random) - 89_874.6).abs() < 2.0);
        assert!((pressure_height(89_874.6_f32) - 1000.0).abs() < 0.2);
    }

    #[test]
    fn it_errs_as_much_as_it_says() {
        let mut random = Random::new(2);
        let place = Geodetic {
            latitude: 0.4,
            longitude: 1.0,
            height: 100.0,
        };
        let mut truth = Moment {
            position: place.to_ecef(),
            velocity: Vector3::zeros(),
            orientation: Rotation::identity(),
            rate: Vector3::zeros(),
        };
        let (mut drift, mut rushing) = (0.0, 0.0);
        for _ in 0..400 {
            let mut one = Barometer::USUAL.start(&mut random);
            let mean = |one: &mut Pressing, truth: &Moment, random: &mut Random| {
                let sum: f64 = (0..100)
                    .map(|_| pressure_height(one.read(truth, 100.0, random)))
                    .sum();
                sum / 100.0
            };
            truth.velocity = Vector3::zeros();
            let before = mean(&mut one, &truth, &mut random);
            truth.velocity = Vector3::new(20.0, 0.0, 0.0);
            rushing += (mean(&mut one, &truth, &mut random) - before).powi(2) / 400.0;
            truth.velocity = Vector3::zeros();
            for _ in 0..5000 {
                one.read(&truth, 100.0, &mut random);
            }
            drift += (mean(&mut one, &truth, &mut random) - before).powi(2) / 400.0;
        }
        // After 104 s, 0.5 m by drift and 0.2 m by flutter. At 20 m/s, 240 Pa and a tenth of that is 2 m.
        assert!((0.45..0.65).contains(&f64::sqrt(drift)), "{drift}");
        assert!((1.8..2.4).contains(&f64::sqrt(rushing)), "{rushing}");
    }
}
