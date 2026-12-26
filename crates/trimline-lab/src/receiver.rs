//! A satellite receiver that is made up, for flights that were recorded without one.

use nalgebra::Vector3;
use trimline::navigation::{Fix, Geodetic};

use crate::{Random, recording::Moment};

/// How a receiver errs. Its position has two kinds of errors: one that is new for each fix, and one that changes slowly, because it comes from the air and from the orbits of the satellites.
///
/// The slow one is what makes real receivers hard: during a short flight, it is almost a constant offset, and no filter can find it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Receiver {
    /// Fixes per second.
    pub rate: f64,
    /// How late a fix comes, in s.
    pub late: f64,
    /// Standard deviation of the new error of each fix, on each horizontal axis and in height, in m.
    pub scatter: [f64; 2],
    /// The same for the slow one.
    pub wander: [f64; 2],
    /// After how many seconds the slow error has changed by about two thirds.
    pub memory: f64,
    /// Standard deviation of the velocity, in m/s: on each horizontal axis and in height.
    pub speed: [f64; 2],
}

impl Receiver {
    /// A cheap one without corrections. Half of its positions are within 1.6 m, and 95 % within 3.3 m.
    pub const CHEAP: Self = Self {
        rate: 5.0,
        late: 0.12,
        scatter: [0.4, 0.8],
        wander: [1.3, 2.4],
        memory: 100.0,
        speed: [0.1, 0.2],
    };

    /// One with corrections from a station nearby (RTK). It is so good that what is left are the errors of the motion sensor and of the filter.
    pub const PRECISE: Self = Self {
        rate: 5.0,
        late: 0.12,
        scatter: [0.012, 0.024],
        wander: [0.01, 0.02],
        memory: 100.0,
        speed: [0.03, 0.06],
    };

    /// What the receiver claims about itself, for a filter that takes every fix for a new measurement. The sums of both kinds of errors.
    fn claims(&self) -> [[f64; 2]; 2] {
        let both = |i: usize| self.scatter[i].hypot(self.wander[i]);
        [[both(0), both(1)], self.speed]
    }

    /// Switches it on.
    #[must_use]
    pub fn start(self, random: &mut Random) -> Running {
        let [across, upwards] = self.wander;
        let slow = random
            .vector()
            .component_mul(&Vector3::new(across, across, upwards));
        Running { kind: self, slow }
    }
}

/// A receiver that is switched on.
#[derive(Clone, Copy, Debug)]
pub struct Running {
    kind: Receiver,
    slow: Vector3<f64>,
}

impl Running {
    /// The next fix, for where it really is.
    pub fn fix(&mut self, truth: &Moment, random: &mut Random) -> Fix<f32> {
        let kind = &self.kind;
        let axes = |[across, upwards]: [f64; 2]| Vector3::new(across, across, upwards);
        // It keeps its size while it changes (a Gauss-Markov process).
        let kept = (-1.0 / (kind.rate * kind.memory)).exp();
        let new = random.vector().component_mul(&axes(kind.wander));
        self.slow = self.slow * kept + new * (1.0 - kept * kept).sqrt();
        let level = Geodetic::from_ecef(&truth.position).level::<f64>();
        let off = self.slow + random.vector().component_mul(&axes(kind.scatter));
        let faster = random.vector().component_mul(&axes(kind.speed));
        let [position, speed] = kind.claims();
        let single = |v: Vector3<f64>| v.map(|x| x as f32);
        Fix {
            position: truth.position + level.act(&off),
            velocity: single(truth.velocity + level.act(&faster)),
            position_sigma: single(axes(position)),
            velocity_sigma: single(axes(speed)),
        }
    }
}

#[cfg(test)]
mod tests {
    use trimline::Rotation;

    use super::*;
    use crate::score::{Sample, Score};

    #[test]
    fn it_errs_as_it_says() {
        let place = Geodetic {
            latitude: 0.4,
            longitude: 1.0,
            height: 10.0,
        };
        let truth = Moment {
            position: place.to_ecef(),
            velocity: Vector3::new(1.0, 2.0, 3.0),
            orientation: Rotation::identity(),
            rate: Vector3::zeros(),
        };
        let level = place.level::<f64>().inverse();
        let mut random = Random::new(3);
        let mut samples = vec![];
        let (mut changed, mut size) = (0.0, 0.0);
        for _ in 0..300 {
            let mut receiver = Receiver::CHEAP.start(&mut random);
            let first = receiver.slow;
            for _ in 0..500 {
                let fix = receiver.fix(&truth, &mut random);
                let velocity = fix.velocity.map(f64::from) - truth.velocity;
                samples.push(Sample {
                    position: level.act(&(fix.position - truth.position)),
                    velocity: level.act(&velocity),
                    turn: Vector3::zeros(),
                    claimed: None,
                });
            }
            // 500 fixes are 100 s.
            changed += first.dot(&receiver.slow);
            size += first.norm_squared();
        }
        let score = Score::of(&samples);
        // As documented.
        assert!(
            (score.cep - 1.6).abs() < 0.1 && (score.cep95 - 3.3).abs() < 0.2,
            "{score:?}"
        );
        assert!((score.velocity_rms - 0.06_f64.sqrt()).abs() < 0.01);
        // What is left of the slow error after its memory: 1/e.
        assert!((changed / size - 0.368).abs() < 0.12, "{}", changed / size);
    }
}
