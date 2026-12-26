//! Where to be at which time, with speed and acceleration.
//!
//! ```
//! use trimline::{nalgebra::Vector3, trajectory::{Limits, Line, Trajectory}};
//!
//! // A gripper moves by 0.4 m and rests before and after.
//! let limits = Limits { speed: 0.5_f32, acceleration: 2.0, jerk: 20.0 };
//! let (from, to) = (Vector3::new(0.1, 0.0, 0.2), Vector3::new(0.5, 0.0, 0.2));
//! let line = Line::new(from, to, &limits).ok_or("these numbers make no sense")?;
//!
//! // Halfway it is in the middle, and as fast as it may be.
//! let now = line.sample(line.duration() / 2.0).ok_or("not a time")?;
//! assert!((now.position[0] - 0.3).abs() < 1e-6 && (now.velocity[0] - 0.5).abs() < 1e-6);
//! # Ok::<(), &str>(())
//! ```
//!
//! Give the position to a controller as its target. Speed and acceleration tell what is needed to stay on it, so the controller only has to
//! correct the rest.
//!
//! The formulas work for any number of axes and any unit, such as for the joints of an arm in rad. The docs say m.

use nalgebra::{RealField, SVector};
use num_traits::float::FloatCore;
use skeg::real::{Real, all_finite, real};

/// What a body does at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Moment<T, const N: usize> {
    /// In m.
    pub position: SVector<T, N>,
    /// In m/s.
    pub velocity: SVector<T, N>,
    /// In m/s².
    pub acceleration: SVector<T, N>,
}

impl<T: Real, const N: usize> Moment<T, N> {
    /// It does not move.
    #[must_use]
    pub fn at_rest(position: SVector<T, N>) -> Self {
        Self {
            position,
            velocity: SVector::zeros(),
            acceleration: SVector::zeros(),
        }
    }

    fn is_finite(&self) -> bool {
        all_finite(&self.position) && all_finite(&self.velocity) && all_finite(&self.acceleration)
    }
}

/// Tells where to be at any time.
pub trait Trajectory<T, const N: usize> {
    /// How long it takes, in s.
    fn duration(&self) -> T;

    /// What to do `time` seconds after the start.
    ///
    /// Before the start, it is the start, and after the end, it is the end. So if it does not end at rest, something else has to take over
    /// in time.
    ///
    /// `None` if the time is NaN, or if there is nothing in it.
    fn sample(&self, time: T) -> Option<Moment<T, N>>;

    /// How fast the acceleration changes `time` seconds after the start, in m/s³. 0 before the start and after the end.
    ///
    /// Something that has to lean to speed up, such as a drone, needs it to know how fast to turn. `None` as for [`sample`](Self::sample).
    fn jerk(&self, time: T) -> Option<SVector<T, N>>;
}

/// `time` if it is between 0 and `duration`, or else the closest one that is. `None` for NaN.
fn within<T: Real>(time: T, duration: T) -> Option<T> {
    // The functions below would make a number of it.
    let is_time = !FloatCore::is_nan(time);
    is_time.then(|| RealField::max(RealField::min(time, duration), T::zero()))
}

/// How fast something may move along its way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Limits<T> {
    /// In m/s.
    pub speed: T,
    /// In m/s², for speeding up and for slowing down.
    pub acceleration: T,
    /// How fast the acceleration may change, in m/s³. A lower one shakes the machine less, and takes longer. With `infinity`, there is no
    /// limit, and the acceleration jumps.
    pub jerk: T,
}

/// The fastest way along a straight line within [`Limits`], from rest to rest.
///
/// It speeds up, keeps its speed if there is time for that, and slows down. The limits are for the movement along the line, not for each
/// axis. It always stops at the end. For a way that goes on, see [`Quintic`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[doc(alias = "trapezoidal")]
#[doc(alias = "s-curve")]
pub struct Line<T, const N: usize> {
    from: SVector<T, N>,
    to: SVector<T, N>,
    /// Of length 1, or 0 if it goes nowhere.
    direction: SVector<T, N>,
    /// The highest speed and acceleration that it gets to.
    speed: T,
    acceleration: T,
    /// How long the acceleration takes to get there.
    blend: T,
    /// How long the speed takes to get there.
    ramp: T,
    duration: T,
}

impl<T: Real, const N: usize> Line<T, N> {
    /// From one place to another.
    ///
    /// `None` if a place is not finite, if a limit is not above 0, or if the speed or the acceleration has no limit.
    #[must_use]
    pub fn new(from: SVector<T, N>, to: SVector<T, N>, limits: &Limits<T>) -> Option<Self> {
        let Limits {
            speed,
            acceleration,
            jerk,
        } = *limits;
        let is_limit = |x: T| x > T::zero() && FloatCore::is_finite(x);
        let is_valid = is_limit(speed) && is_limit(acceleration) && jerk > T::zero();
        let way = to - from;
        let distance = way.norm();
        if !is_valid || !FloatCore::is_finite(distance) {
            return None;
        }
        if distance <= T::zero() {
            let o = T::zero();
            return Some(Self {
                from,
                to,
                direction: SVector::zeros(),
                speed: o,
                acceleration: o,
                blend: o,
                ramp: o,
                duration: o,
            });
        }
        let two = real::<T>(2.0);
        // First as if there was enough room to get to full speed.
        let (mut blend, mut ramp) = if speed * jerk >= acceleration * acceleration {
            let blend = acceleration / jerk;
            (blend, blend + speed / acceleration)
        } else {
            let blend = (speed / jerk).sqrt();
            (blend, blend * two)
        };
        // Both ramps together are as long as one of them at full speed.
        let mut cruise = distance / speed - ramp;
        if cruise < T::zero() {
            cruise = T::zero();
            let full = acceleration / jerk;
            (blend, ramp) = if distance >= two * acceleration * full * full {
                let half = full / two;
                (full, half + (half * half + distance / acceleration).sqrt())
            } else {
                let blend = (distance / (two * jerk)).cbrt();
                (blend, blend * two)
            };
        }
        let speed = distance / (ramp + cruise);
        let line = Self {
            from,
            to,
            direction: way / distance,
            speed,
            acceleration: speed / (ramp - blend),
            blend,
            ramp,
            duration: ramp * two + cruise,
        };
        FloatCore::is_finite(line.duration).then_some(line)
    }

    /// Distance, speed and acceleration at a time in the first half.
    fn first_half(&self, time: T) -> (T, T, T) {
        let Self {
            speed,
            acceleration,
            blend,
            ramp,
            ..
        } = *self;
        let (two, six) = (real::<T>(2.0), real::<T>(6.0));
        if time < blend {
            let now = acceleration * time / blend;
            (now * time * time / six, now * time / two, now)
        } else if time < ramp - blend {
            let time = time - blend / two;
            let start = blend * blend / real(24.0);
            let distance = acceleration * (time * time / two + start);
            (distance, acceleration * time, acceleration)
        } else if time < ramp {
            // What is left until full speed.
            let left = ramp - time;
            let now = acceleration * left / blend;
            let distance = speed * (ramp / two - left) + now * left * left / six;
            (distance, speed - now * left / two, now)
        } else {
            (speed * (time - ramp / two), speed, T::zero())
        }
    }
}

impl<T: Real, const N: usize> Trajectory<T, N> for Line<T, N> {
    fn duration(&self) -> T {
        self.duration
    }

    fn sample(&self, time: T) -> Option<Moment<T, N>> {
        let time = within(time, self.duration)?;
        let left = self.duration - time;
        // The second half is the first one backwards. Counted from the end, so that it ends exactly there.
        let (position, speed, acceleration) = if time < left {
            let (distance, speed, acceleration) = self.first_half(time);
            (self.from + self.direction * distance, speed, acceleration)
        } else {
            let (distance, speed, acceleration) = self.first_half(left);
            (self.to - self.direction * distance, speed, -acceleration)
        };
        Some(Moment {
            position,
            velocity: self.direction * speed,
            acceleration: self.direction * acceleration,
        })
    }
    fn jerk(&self, time: T) -> Option<SVector<T, N>> {
        let time = within(time, self.duration)?;
        // It is the same forwards and backwards, because time and acceleration both change their sign.
        let time = FloatCore::min(time, self.duration - time);
        if self.blend <= T::zero() || time <= T::zero() {
            return Some(SVector::zeros());
        }
        let jerk = self.acceleration / self.blend;
        let now = if time < self.blend {
            jerk
        } else if time >= self.ramp - self.blend && time < self.ramp {
            -jerk
        } else {
            T::zero()
        };
        Some(self.direction * now)
    }
}

/// The smoothest simple way between two motions, in a given time.
///
/// Position, speed and acceleration fit at both ends, so nothing jumps if several follow each other. (It is a polynomial of degree 5 for
/// each axis. From rest to rest, no other way has less jerk, summed up as squares.)
///
/// It knows no limits. From rest to rest over a distance `d` in `t` seconds, the highest speed is `1.875 d / t`, and the highest
/// acceleration `5.774 d / t²`. Otherwise, sample it to find out, and take more time if it is too fast. With speed at the ends, it
/// can swing out far if there is too much time.
#[derive(Clone, Copy, Debug, PartialEq)]
#[doc(alias = "minimum-jerk")]
pub struct Quintic<T, const N: usize> {
    /// For time that goes from 0 to 1. The first one belongs to the power 0.
    coefficients: [SVector<T, N>; 6],
    duration: T,
}

impl<T: Real, const N: usize> Quintic<T, N> {
    /// From one motion to another, in `duration` seconds.
    ///
    /// `None` if a number is not finite, or if the duration is not above 0.
    #[must_use]
    pub fn new(from: &Moment<T, N>, to: &Moment<T, N>, duration: T) -> Option<Self> {
        if !(from.is_finite() && to.is_finite() && duration > T::zero()) {
            return None;
        }
        let half = real::<T>(0.5);
        let square = duration * duration;
        let (speed, bend) = (
            from.velocity * duration,
            from.acceleration * (square * half),
        );
        // What is missing at the end if it just went on like at the start.
        let position = to.position - from.position - speed - bend;
        let velocity = to.velocity * duration - speed - bend * real::<T>(2.0);
        let acceleration = (to.acceleration - from.acceleration) * (square * half);
        let mix = |a: f64, b: f64, c: f64| {
            position * real::<T>(a) + velocity * real::<T>(b) + acceleration * real::<T>(c)
        };
        let coefficients = [
            from.position,
            speed,
            bend,
            mix(10.0, -4.0, 1.0),
            mix(-15.0, 7.0, -2.0),
            mix(6.0, -3.0, 1.0),
        ];
        let is_valid = FloatCore::is_finite(duration) && coefficients.iter().all(all_finite);
        is_valid.then_some(Self {
            coefficients,
            duration,
        })
    }
}

impl<T: Real, const N: usize> Trajectory<T, N> for Quintic<T, N> {
    fn duration(&self) -> T {
        self.duration
    }

    fn sample(&self, time: T) -> Option<Moment<T, N>> {
        let part = within(time, self.duration)? / self.duration;
        let [a, b, c, d, e, f] = &self.coefficients;
        let k = |factor: f64| real::<T>(factor);
        let position = ((((f * part + e) * part + d) * part + c) * part + b) * part + a;
        let velocity =
            (((f * (k(5.0) * part) + e * k(4.0)) * part + d * k(3.0)) * part + c * k(2.0)) * part
                + b;
        let acceleration =
            ((f * (k(20.0) * part) + e * k(12.0)) * part + d * k(6.0)) * part + c * k(2.0);
        Some(Moment {
            position,
            velocity: velocity / self.duration,
            acceleration: acceleration / (self.duration * self.duration),
        })
    }
    fn jerk(&self, time: T) -> Option<SVector<T, N>> {
        let part = within(time, self.duration)? / self.duration;
        if part <= T::zero() || part >= T::one() {
            return Some(SVector::zeros());
        }
        let [_, _, _, d, e, f] = &self.coefficients;
        let k = |factor: f64| real::<T>(factor);
        let jerk = (f * (k(60.0) * part) + e * k(24.0)) * part + d * k(6.0);
        Some(jerk / (self.duration * self.duration * self.duration))
    }
}

/// Up to `K` trajectories, one after the other.
///
/// It does not check that each one starts where the last one ends. Something that has to follow it gets a jolt if not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Chain<S, const K: usize> {
    parts: [Option<S>; K],
}

impl<S, const K: usize> Chain<S, K> {
    /// Nothing yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            parts: [const { None }; K],
        }
    }

    /// Adds one at the end.
    ///
    /// # Errors
    ///
    /// If there are `K` already, it gives the new one back.
    pub fn push(&mut self, part: S) -> Result<(), S> {
        match self.parts.iter_mut().find(|place| place.is_none()) {
            Some(place) => {
                *place = Some(part);
                Ok(())
            }
            None => Err(part),
        }
    }
}

impl<S, const K: usize> Default for Chain<S, K> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Real, const N: usize, S: Trajectory<T, N>, const K: usize> Trajectory<T, N>
    for Chain<S, K>
{
    fn duration(&self) -> T {
        self.parts
            .iter()
            .flatten()
            .fold(T::zero(), |sum, part| sum + part.duration())
    }

    fn sample(&self, time: T) -> Option<Moment<T, N>> {
        let (mut left, mut last) = (time, None);
        for part in self.parts.iter().flatten() {
            let duration = part.duration();
            if left < duration {
                return part.sample(left);
            }
            left -= duration;
            last = Some((part, duration));
        }
        // NaN comes here too, and stays one.
        last.and_then(|(part, duration)| part.sample(left + duration))
    }

    fn jerk(&self, time: T) -> Option<SVector<T, N>> {
        let (mut left, mut last) = (time, None);
        for part in self.parts.iter().flatten() {
            let duration = part.duration();
            if left < duration {
                return part.jerk(left);
            }
            left -= duration;
            last = Some((part, duration));
        }
        last.and_then(|(part, duration)| part.jerk(left + duration))
    }
}
