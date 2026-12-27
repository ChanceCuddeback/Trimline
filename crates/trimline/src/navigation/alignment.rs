use nalgebra::{ComplexField, Matrix3, RealField, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    manifold::Manifold,
    real::{Real, all_finite, real},
};

use super::{
    Air, BarometerErrors, EARTH_RATE, Fix, Geodetic, Increment, Integrator, NavigationState, Noise,
    SensorErrors, Uncertainty, gravity, is_valid_fix, state::wide,
};
use crate::{Rotation, attitude::Attitude, imu::Imu, series::cross_matrix, time::micros};

/// What a [`Navigator`](super::Navigator) needs to begin: `Navigator::new(noise, aligned.state, &aligned.uncertainty)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aligned<T> {
    /// Where it is, how it moves and how it is turned at the last reading.
    pub state: NavigationState<T>,
    /// How sure that is.
    pub uncertainty: Uncertainty<T>,
}

/// What a compass says.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Compass<T> {
    /// The Earth's magnetic field, as the body sees it. The length does not matter.
    pub seen: Vector3<T>,
    /// The field along the axes of a map at this place: to the east, to the north and upwards. A model such as the World Magnetic Model has it. Its length does not matter either.
    pub field: Vector3<T>,
    /// How far the direction of `seen` usually is off, in rad. Iron and motors nearby easily make that 0.1.
    pub sigma: T,
}

impl<T: Real> Aligned<T> {
    /// For something that stands still at a known place: the tilt and the offset of the gyroscope from an [`AttitudeFilter`](crate::attitude::AttitudeFilter), and the heading from a
    /// compass.
    ///
    /// `position_sigma` is how far off the place usually is, in m. The rest of the uncertainty is that of [`Uncertainty::default`], for a sensor that nobody calibrated.
    ///
    /// `None` if the field of the compass points straight up or down, as at the magnetic poles, or if a number makes no sense.
    #[must_use]
    pub fn on_ground(
        place: &Geodetic,
        position_sigma: T,
        attitude: &Attitude<T>,
        compass: &Compass<T>,
    ) -> Option<Self> {
        let across = |v: &Vector3<T>| ComplexField::hypot(v.x, v.y);
        // The yaw of the filter counts from an unknown direction. So turn the map until both fields point the same way on it.
        let seen = attitude
            .orientation
            .act(&compass.seen)
            .try_normalize(T::zero())?;
        let field = compass.field.try_normalize(T::zero())?;
        let flat = real::<T>(0.05);
        if !(across(&seen) > flat && across(&field) > flat) {
            return None;
        }
        let turn = RealField::atan2(
            seen.x * field.y - seen.y * field.x,
            seen.x * field.x + seen.y * field.y,
        );
        let orientation = Rotation::exp(&(Vector3::z() * turn)) * attitude.orientation;
        // The flatter the field, the better. A tilt brings some of what points down into it.
        // The accelerometer's offset tilts it too, and the attitude filter cannot know that.
        let usual = Uncertainty::default();
        let by_offset = usual.accel_offset / real(crate::imu::GRAVITY);
        let tilt = ComplexField::hypot(attitude.tilt_sigma(), by_offset);
        let steep = field.z / across(&field);
        let by_compass = compass.sigma / across(&field);
        let heading = ComplexField::hypot(by_compass, tilt * steep);
        let bias = |i: usize| attitude.covariance[(i + 3, i + 3)];
        let gyro_offset = RealField::max(RealField::max(bias(0), bias(1)), bias(2));
        let state = NavigationState {
            position: place.to_ecef(),
            velocity: Vector3::zeros(),
            orientation: place.level() * orientation,
            sensor: SensorErrors {
                gyro_offset: attitude.bias,
                ..SensorErrors::none()
            },
            air: Air::still(),
            barometer: BarometerErrors::none(),
        };
        let is_valid = state.is_finite() && FloatCore::is_finite(heading);
        is_valid.then_some(Self {
            state,
            uncertainty: Uncertainty {
                position: position_sigma,
                velocity: real(0.05),
                tilt,
                heading,
                gyro_offset: ComplexField::sqrt(gyro_offset),
                ..usual
            },
        })
    }
}

/// What has been felt until some moment, along the axes that the body had at the beginning.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Felt<T> {
    /// In µs since the beginning.
    micros: u64,
    /// The sum of all pushes in m/s, and the swing of the antenna.
    push: Vector3<T>,
    /// The sum of all orientations, each times its seconds: how an offset of the accelerometer adds up.
    turned: Matrix3<T>,
    /// The same for an offset of the gyroscope.
    bent: Matrix3<T>,
}

/// Averages and products of what was felt and what the satellites saw. In `f64`, because gravity makes the sums a million times larger than what shows the heading.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Sums {
    /// The sum of all weights, in (m/s)⁻².
    weight: f64,
    felt: Vector3<f64>,
    seen: Vector3<f64>,
    turned: Matrix3<f64>,
    bent: Matrix3<f64>,
    /// Products of the differences to the averages: seen with felt, and felt with itself.
    both: Matrix3<f64>,
    alone: Matrix3<f64>,
    /// How both offsets turn the result.
    by_turned: Matrix3<f64>,
    by_bent: Matrix3<f64>,
}

impl Sums {
    fn new() -> Self {
        let (zero, none) = (Matrix3::zeros(), Vector3::zeros());
        Self {
            weight: 0.0,
            felt: none,
            seen: none,
            turned: zero,
            bent: zero,
            both: zero,
            alone: zero,
            by_turned: zero,
            by_bent: zero,
        }
    }

    fn add<T: Real>(&mut self, felt: &Felt<T>, seen: &Vector3<f64>, weight: f64) {
        let wider = |m: &Matrix3<T>| m.map(nalgebra::convert_unchecked::<T, f64>);
        let before = self.weight;
        self.weight += weight;
        let part = weight / self.weight;
        // From the averages before this one.
        let felt_off = wide(&felt.push) - self.felt;
        let seen_off = seen - self.seen;
        let turned_off = wider(&felt.turned) - self.turned;
        let bent_off = wider(&felt.bent) - self.bent;
        let scale = before * part;
        let across = felt_off.cross_matrix() * scale;
        self.both += seen_off * felt_off.transpose() * scale;
        self.alone += felt_off * felt_off.transpose() * scale;
        self.by_turned += across * turned_off;
        self.by_bent += across * bent_off;
        self.felt += felt_off * part;
        self.seen += seen_off * part;
        self.turned += turned_off * part;
        self.bent += bent_off * part;
    }

    /// The turn from the axes of the body at the beginning to those of the Earth that explains everything best, and how well each direction of it is known: the inverse of its
    /// covariance.
    fn solve(&self) -> Option<(Rotation<f64>, Matrix3<f64>)> {
        let known = Matrix3::identity() * self.alone.trace() - self.alone;
        // Most of what was felt is gravity, so it has the same direction in both. The largest column is close to that.
        let column = self.alone.diagonal().imax();
        let mut turned = Rotation::between(
            &self.alone.column(column).into_owned(),
            &self.both.column(column).into_owned(),
        )?;
        let axis = self.both.column(column).try_normalize(0.0)?;
        // The best turn about that axis has a formula.
        let products = self.both * turned.matrix().transpose();
        let across = products - products.transpose();
        let sine = axis.dot(&Vector3::new(
            across[(2, 1)],
            across[(0, 2)],
            across[(1, 0)],
        ));
        let cosine = products.trace() - axis.dot(&(products * axis));
        turned = Rotation::exp(&(axis * RealField::atan2(sine, cosine))) * turned;
        // And then the best of all turns (Gauss-Newton). It is close already.
        let inverse = known.try_inverse()?;
        for _ in 0..3 {
            let products = turned.matrix().transpose() * self.both;
            let across = products - products.transpose();
            let pull = Vector3::new(across[(2, 1)], across[(0, 2)], across[(1, 0)]);
            turned = turned.plus(&(inverse * pull));
        }
        let (w, v) = turned.quaternion();
        (FloatCore::is_finite(w) && all_finite(&v)).then_some((turned, known))
    }
}

/// Finds out how something is turned while it moves, from its motion sensor and a satellite receiver. It needs no guess and no compass.
///
/// The receiver says how the velocity changes, along the axes of the Earth. The motion sensor feels the same change together with gravity, along those of the body. Only one orientation makes both fit.
/// Gravity shows what is up, and every *change* of what else pushes shows the heading: speeding up and then braking, or a bend. **So it has to move.** As long as a drone hovers, flies straight on at the same speed, or even
/// speeds up steadily, it only feels one direction, and could be turned in any way around that.
///
/// ```
/// use trimline::imu::{GRAVITY, Imu};
/// use trimline::nalgebra::Vector3;
/// use trimline::navigation::{Aligner, Fix, Geodetic, Navigator, Noise, SensorErrors, Uncertainty};
///
/// let place = Geodetic { latitude: 0.58, longitude: -1.95, height: 340.0 };
/// // Known from a while of rest on the ground: the gyroscope's offset, and that it is right to 0.0005 rad/s.
/// let uncertainty = Uncertainty { gyro_offset: 0.000_5, ..Uncertainty::default() };
/// let mut aligner = Aligner::<f32>::new(Noise::default(), SensorErrors::none(), uncertainty);
///
/// // For 3 s, it speeds up with 2 m/s², and then it brakes: ahead for its own axes, and to the north for the satellites.
/// let (mut speed, mut aligned) = (0.0, None);
/// for i in 1..=1200 {
///     let push = if i <= 600 { 2.0 } else { -2.0 };
///     speed += push * 0.005;
///     aligner.add(&Imu { gyro: Vector3::zeros(), accel: Vector3::new(push, 0.0, GRAVITY as f32) }, 0.005);
///     if i % 40 == 0 {
///         // In a real program, this is what the receiver says.
///         let velocity = place.level().act(&Vector3::y()) * speed;
///         aligned = aligner.receive(&Fix::new(place.to_ecef(), velocity, 1.5, 3.0, 0.1), 0.0).or(aligned);
///     }
/// }
/// let aligned = aligned.ok_or("it has to move more")?;
/// let ahead = aligned.state.orientation.act(&Vector3::x());
/// assert!(ahead.dot(&place.level().act(&Vector3::y())) > 0.99);
/// let navigator = Navigator::<f32, 27>::new(Noise::default(), aligned.state, &aligned.uncertainty);
/// # Ok::<(), &str>(())
/// ```
///
/// # How to use it
///
/// 1. **Let it lie still for some seconds** if you can, with an [`AttitudeFilter`](crate::attitude::AttitudeFilter). That finds the offset of the gyroscope, which is what goes wrong first in here. Pass it on in
///    `sensor`, with its uncertainty.
/// 2. Give it every reading and every fix, while the drone flies on its attitude alone. Some seconds of flying back and forth are enough.
/// 3. As soon as it returns something, begin a [`Navigator`](super::Navigator) with that. It goes on to find the last degrees, and all else that is wrong with the sensor.
///
/// If it has found nothing after half a minute, begin anew with a new one: the longer it takes, the more the offset of the gyroscope has turned what it remembers.
///
/// # How it works
///
/// It adds up what the body felt along the axes that it had at the beginning. The velocities of the receiver, without what gravity did, are the same vectors along the axes of the Earth. The best turn between two sets
/// of vectors is a known problem (that of Wahba, from 1965). What the offsets of both sensors do to it is followed along, so that it knows how sure it is.
#[derive(Clone, Debug)]
#[doc(alias = "Wahba")]
#[doc(alias = "Kabsch")]
#[doc(alias = "transfer alignment")]
pub struct Aligner<T, const K: usize = 16> {
    noise: Noise<T>,
    sensor: SensorErrors<T>,
    uncertainty: Uncertainty<T>,
    antenna: Vector3<T>,
    limit: T,
    recent: Integrator<T>,
    rate: Vector3<T>,
    /// From the axes of the body at the last step to those at the beginning.
    turned: Rotation<T>,
    /// The sum of all turns along these axes, in rad, and the largest square of it so far: what a wrong scale of the gyroscope makes of it.
    swept: Vector3<T>,
    widest: T,
    /// Until the last step, without the swing of the antenna.
    felt: Felt<T>,
    past: heapless::Vec<Felt<T>, K>,
    /// The time and the velocity of the last fix, and what gravity has done until then, along the axes of the Earth at the beginning.
    last: Option<(u64, Vector3<f64>)>,
    fallen: Vector3<f64>,
    sums: Sums,
}

/// How often to take a step, in seconds.
const STEP: f64 = 0.02;

impl<T: Real, const K: usize> Aligner<T, K> {
    /// Begins to look. `sensor` is what is known about the motion sensor, and `uncertainty` how sure that is. Only the parts of that which are about the sensor count.
    #[must_use]
    pub fn new(noise: Noise<T>, sensor: SensorErrors<T>, uncertainty: Uncertainty<T>) -> Self {
        const { assert!(K >= 2, "it has to remember at least two steps") };
        Self {
            noise,
            sensor,
            uncertainty,
            antenna: Vector3::zeros(),
            limit: real(0.35),
            recent: Integrator::new(),
            rate: Vector3::zeros(),
            turned: Rotation::identity(),
            swept: Vector3::zeros(),
            widest: T::zero(),
            felt: Felt {
                micros: 0,
                push: Vector3::zeros(),
                turned: Matrix3::zeros(),
                bent: Matrix3::zeros(),
            },
            past: heapless::Vec::new(),
            last: None,
            fallen: Vector3::zeros(),
            sums: Sums::new(),
        }
    }

    /// Where the antenna of the receiver is, seen from the motion sensor, in m along the axes of the body. See [`Navigator::with_antenna`](super::Navigator::with_antenna).
    #[must_use]
    pub const fn with_antenna(mut self, antenna: Vector3<T>) -> Self {
        self.antenna = antenna;
        self
    }

    /// Says that it is done as soon as the heading is known to so many rad (one standard deviation). It is 0.35 unless you change it, which is 20° and good enough for a [`Navigator`](super::Navigator). A smaller one takes longer.
    #[must_use]
    pub const fn with_limit(mut self, heading: T) -> Self {
        self.limit = heading;
        self
    }

    /// Adds a reading of the motion sensor that is the average over the last `seconds`. `false` if a number makes no sense. Nothing changes then.
    pub fn add(&mut self, reading: &Imu<T>, seconds: T) -> bool {
        let is_valid = all_finite(&reading.gyro)
            && all_finite(&reading.accel)
            && seconds >= T::zero()
            && FloatCore::is_finite(seconds);
        if !is_valid {
            return false;
        }
        let corrected = self.sensor.correct(reading);
        self.rate = corrected.gyro;
        self.recent.add(&corrected, seconds);
        if self.recent.sum().seconds > real(STEP * 0.999) {
            let increment = self.recent.take();
            self.swept += self.turned.act(&increment.turned.log());
            self.widest = RealField::max(self.widest, self.swept.norm_squared());
            (self.felt, self.turned) = self.after(&increment);
            if self.past.is_full() {
                self.past.remove(0);
            }
            // There is room, because the oldest one is gone.
            let _ = self.past.push(self.swinging(self.felt, &self.turned));
        }
        true
    }

    /// What has been felt after one more step, and how it is turned then.
    fn after(&self, increment: &Increment<T>) -> (Felt<T>, Rotation<T>) {
        let Increment {
            turned,
            push,
            seconds,
        } = increment;
        let half = real::<T>(0.5);
        let felt = &self.felt;
        let push = self.turned.act(push);
        let middle = self.turned * Rotation::exp(&(turned.log() * half));
        let more = middle.matrix() * *seconds;
        let next = Felt {
            micros: felt.micros + micros(*seconds),
            push: felt.push + push,
            turned: felt.turned + more,
            bent: felt.bent + cross_matrix(&push) * (felt.turned + more * half),
        };
        (next, self.turned * *turned)
    }

    /// Adds how fast the antenna swings around the motion sensor.
    fn swinging(&self, felt: Felt<T>, turned: &Rotation<T>) -> Felt<T> {
        Felt {
            push: felt.push + turned.act(&self.rate.cross(&self.antenna)),
            ..felt
        }
    }

    /// What was felt until `when`, in µs since the beginning.
    fn at(&self, when: u64, now: &Felt<T>) -> Option<Felt<T>> {
        if when == now.micros {
            return Some(*now);
        }
        let after = self.past.iter().position(|past| past.micros > when);
        let (from, to) = if let Some(after) = after {
            (self.past[after.checked_sub(1)?], self.past[after])
        } else {
            (*self.past.last()?, *now)
        };
        if to.micros <= from.micros {
            return Some(from);
        }
        let part = real::<T>((when - from.micros) as f64 / (to.micros - from.micros) as f64);
        Some(Felt {
            micros: when,
            push: from.push + (to.push - from.push) * part,
            turned: from.turned + (to.turned - from.turned) * part,
            bent: from.bent + (to.bent - from.bent) * part,
        })
    }

    /// Uses a fix of the satellite receiver that was true `age` seconds before the last reading. Returns where to begin as soon as that is known well enough.
    ///
    /// Fixes have to come in the order of their times. It ignores one that is older than the last one, or than what it remembers, or that makes no sense.
    pub fn receive(&mut self, fix: &Fix<T>, age: T) -> Option<Aligned<T>> {
        let variance = wide(&fix.velocity_sigma).norm_squared() / 3.0;
        if !(is_valid_fix(fix, age) && FloatCore::is_finite(variance)) {
            return None;
        }
        let (now, turned) = self.after(self.recent.sum());
        let when = now.micros.checked_sub(micros(age))?;
        let then = self.at(when, &self.swinging(now, &turned))?;
        if self.last.is_some_and(|(last, _)| last >= when) {
            return None;
        }
        // From the axes of the Earth to those that it had at the beginning.
        let earth = |micros: u64| {
            let seconds = micros as f64 * 1e-6;
            Rotation::exp(&(Vector3::z() * (EARTH_RATE * seconds)))
        };
        let velocity = wide(&fix.velocity);
        let turning = Vector3::z() * EARTH_RATE;
        let fall = earth(when).act(&(gravity(&fix.position) - turning.cross(&velocity)));
        if let Some((last, before)) = self.last {
            self.fallen += (fall + before) * (0.5e-6 * (when - last) as f64);
        }
        self.last = Some((when, fall));
        let seen = earth(when).act(&velocity) - self.fallen;
        self.sums.add(&then, &seen, 1.0 / variance);

        let (start, known) = self.sums.solve()?;
        let start = earth(now.micros).inverse() * start;
        let start = Rotation::exp(&start.log().map(real::<T>));
        let aligned = self.begin(
            &start,
            &known.try_inverse()?,
            (&then, &now, turned),
            fix,
            age,
        );
        let Uncertainty { tilt, heading, .. } = aligned.uncertainty;
        let is_known = heading < self.limit && tilt < RealField::min(self.limit, real(0.1));
        (is_known && aligned.state.is_finite()).then_some(aligned)
    }

    /// Puts it all together: how the body was turned at the beginning, seen from the axes that the Earth has now, and the covariance of that because of the noise of the fixes.
    fn begin(
        &self,
        start: &Rotation<T>,
        scatter: &Matrix3<f64>,
        (then, now, turned): (&Felt<T>, &Felt<T>, Rotation<T>),
        fix: &Fix<T>,
        age: T,
    ) -> Aligned<T> {
        let single = |m: Matrix3<f64>| m.map(real::<T>);
        let square = |x: T| x * x;
        let known = &self.uncertainty;
        let strength = square(real::<T>(crate::imu::GRAVITY));
        // A wrong scale or a skew pushes like an offset, because there is always gravity.
        let inexact = square(known.scale) + square(known.skew);
        let accel = square(known.accel_offset) + inexact * strength;
        let gyro = square(known.gyro_offset);
        let by_accel = single(scatter * self.sums.by_turned);
        let by_gyro = single(scatter * self.sums.by_bent) + now.turned;
        let scattered = square(self.noise.gyro) * real::<T>(now.micros as f64 * 1e-6);
        let covariance = single(*scatter)
            + by_accel * by_accel.transpose() * accel
            + by_gyro * by_gyro.transpose() * gyro
            + Matrix3::identity() * (scattered + inexact * self.widest);

        let orientation = *start * turned;
        let fall = gravity(&fix.position.map(real::<T>)) * age;
        let push = start.act(&(now.push - then.push));
        let velocity = fix.velocity + push + fall;
        let up = fix.position.normalize().map(real::<T>);
        let below = start.inverse().act(&up);
        let vertical = below.dot(&(covariance * below));
        let level = (covariance.trace() - vertical) * real::<T>(0.5);
        let across = push - up * push.dot(&up);
        // What was felt since the fix is along the wrong axes if the orientation is wrong.
        let speed = square(fix.velocity_sigma.max())
            + level * push.norm_squared()
            + vertical * across.norm_squared();
        // The antenna was somewhere else at that time, and swung.
        let before = orientation * Rotation::exp(&(self.rate * -age));
        let swing = before.act(&self.rate.cross(&self.antenna));
        let moved = (fix.velocity - swing + velocity) * (age * real::<T>(0.5));
        let position = moved - before.act(&self.antenna);
        Aligned {
            state: NavigationState {
                position: fix.position + wide(&position),
                velocity,
                orientation,
                sensor: self.sensor,
                air: Air::still(),
                barometer: BarometerErrors::none(),
            },
            uncertainty: Uncertainty {
                position: fix.position_sigma.max(),
                velocity: ComplexField::sqrt(speed),
                tilt: ComplexField::sqrt(level),
                heading: ComplexField::sqrt(vertical),
                ..*known
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;

    use super::*;

    /// Something between -1 and 1 that looks random.
    fn any(i: u32) -> f64 {
        let x = (f64::from(i) * 12.9898).sin() * 43_758.545_3;
        2.0 * (x - x.floor()) - 1.0
    }

    #[test]
    fn it_finds_the_best_of_all_turns() {
        for case in 0..100_u32 {
            let vector = |i: u32| Vector3::new(any(i), any(i + 1), any(i + 2));
            let truth = Rotation::exp(&(vector(case * 1000 + 7) * 2.0));
            let mut sums = Sums::new();
            let mut all = [(Vector3::zeros(), Vector3::zeros(), 0.0); 12];
            for (i, one) in (0..).zip(&mut all) {
                let k = case * 1000 + 10 * i + 11;
                // Mostly gravity, for longer and longer, and scattered by a lot.
                let felt = Vector3::z() * (f64::from(i) * 2.0) + vector(k) * 3.0;
                let felt = Rotation::exp(&(vector(case + 3) * 3.0)).act(&felt);
                let seen = truth.act(&felt) + vector(k + 3) * 0.7;
                *one = (felt, seen, 1.0 + 0.5 * any(k + 6));
                let felt = Felt {
                    micros: 0,
                    push: felt,
                    turned: Matrix3::zeros(),
                    bent: Matrix3::zeros(),
                };
                sums.add(&felt, &seen, one.2);
            }
            // The known solution, by way of singular values (Kabsch).
            let weight: f64 = all.iter().map(|one| one.2).sum();
            let felt = all.iter().map(|one| one.0 * one.2).sum::<Vector3<f64>>() / weight;
            let seen = all.iter().map(|one| one.1 * one.2).sum::<Vector3<f64>>() / weight;
            let both = all
                .iter()
                .map(|one| (one.1 - seen) * (one.0 - felt).transpose() * one.2)
                .sum::<Matrix3<f64>>();
            let parts = both.svd(true, true);
            let (u, v) = (parts.u.unwrap(), parts.v_t.unwrap());
            let mirror = Vector3::new(1.0, 1.0, (u * v).determinant());
            let best = u * Matrix3::from_diagonal(&mirror) * v;
            let best = Rotation::from(UnitQuaternion::from_matrix(&best));
            let (found, _) = sums.solve().unwrap();
            let off: Vector3<f64> = found.minus(&best);
            assert!(off.norm() < 1e-4, "{case}: {off}");
        }
    }

    #[test]
    fn offsets_turn_the_result_as_it_thinks() {
        let place = Geodetic {
            latitude: 0.6,
            longitude: 0.0,
            height: 0.0,
        };
        // A body that turns and is pushed, and perfect fixes. Only what it is told about its sensor is wrong.
        let fly = |gyro_offset: Vector3<f64>, accel_offset: Vector3<f64>| {
            let sensor = SensorErrors {
                accel_offset,
                gyro_offset,
                ..SensorErrors::none()
            };
            let mut aligner = Aligner::<f64>::new(Noise::default(), sensor, Uncertainty::default());
            let mut now = NavigationState {
                position: place.to_ecef(),
                velocity: Vector3::zeros(),
                orientation: place.level(),
                sensor: SensorErrors::none(),
                air: Air::still(),
                barometer: BarometerErrors::none(),
            };
            let mut sum = Integrator::new();
            for i in 1..=2000_u32 {
                let t = f64::from(i) * 0.005;
                let reading = Imu {
                    gyro: Vector3::new(0.4 * t.cos(), 0.3 * (1.3 * t).sin(), 0.5),
                    accel: Vector3::new(3.0 * (0.9 * t).sin(), 2.0 * (1.7 * t).cos(), 9.5),
                };
                aligner.add(&reading, 0.005);
                sum.add(&reading, 0.005);
                now = now.moved(&sum.take());
                if i % 40 == 0 {
                    aligner.receive(&Fix::new(now.position, now.velocity, 1.0, 1.0, 0.1), 0.0);
                }
            }
            let (start, known) = aligner.sums.solve().unwrap();
            let end = start * aligner.turned;
            (end, aligner, known.try_inverse().unwrap())
        };
        let zero = Vector3::zeros();
        let (right, aligner, scatter) = fly(zero, zero);
        for axis in 0..3 {
            let small = Vector3::ith(axis, 1e-4);
            // About the axes at the beginning, as inside. The truth is 0, so what it is told is wrong by minus that.
            let seen = |found: Rotation<f64>| aligner.turned.act(&right.minus(&found)) / 1e-4;
            let by_gyro = scatter * aligner.sums.by_bent + aligner.felt.turned;
            let off = seen(fly(small, zero).0) - by_gyro.column(axis);
            assert!(
                off.norm() < 0.03 * by_gyro.column(axis).norm(),
                "{axis}: {off} {by_gyro}"
            );
            let by_accel = scatter * aligner.sums.by_turned;
            let off = seen(fly(zero, small).0) + by_accel.column(axis);
            assert!(
                off.norm() < 0.03 * by_accel.norm(),
                "{axis}: {off} {by_accel}"
            );
        }
    }
}
