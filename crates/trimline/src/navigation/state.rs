use nalgebra::{Matrix3, SMatrix, SVector, Vector2, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    kalman::Step,
    manifold::Manifold,
    real::{Real, all_finite, real},
};

use super::{
    EARTH_RATE, Increment, Noise,
    earth::{gravity, gravity_slope},
};
use crate::{Rotation, imu::Imu, series::cross_matrix};

/// Where each kind of error begins in a step of a [`NavigationState`]. The first five are in the order of Groves.
pub(super) const TURN: usize = 0;
pub(super) const VELOCITY: usize = 3;
pub(super) const POSITION: usize = 6;
pub(super) const ACCEL_OFFSET: usize = 9;
pub(super) const GYRO_OFFSET: usize = 12;
pub(super) const ACCEL_SCALE: usize = 15;
pub(super) const GYRO_SCALE: usize = 18;
pub(super) const ACCEL_SKEW: usize = 21;
pub(super) const GYRO_SKEW: usize = 24;

/// How many of `n` errors belong to the body and its motion sensor. After them come three for the air and one for the barometer, if there are any.
pub(super) const fn of_motion(n: usize) -> usize {
    let mut rest = n;
    if has_air(n) {
        rest -= 3;
    }
    if has_barometer(n) {
        rest -= 1;
    }
    rest
}

/// Whether there are errors for the air. Those of the motion are 15, 21 or 27, so what is left after dividing by 6 tells the others.
pub(super) const fn has_air(n: usize) -> bool {
    matches!(n % 6, 0 | 1)
}

/// Whether there is an error for a barometer: always the last one.
pub(super) const fn has_barometer(n: usize) -> bool {
    matches!(n % 6, 4 | 1)
}

/// Which row and column of a matrix the three skews are.
const SKEWS: [(usize, usize); 3] = [(0, 1), (0, 2), (1, 2)];

/// The part of a filter's numbers in `T` that a position in `f64` needs.
pub(super) fn wide<T: Real>(v: &Vector3<T>) -> Vector3<f64> {
    v.map(nalgebra::convert_unchecked::<T, f64>)
}

/// The errors of a motion sensor, and how to undo them: `matrix * (reading - offset)`.
///
/// The matrices have the scales on the diagonal, and above it how far the axes are from right angles, in rad. What is below the diagonal is 0: that would only
/// say how the sensor is turned in its case, and nothing can tell that from how the whole device is turned.
///
/// (Groves describes the same errors from the other side: `reading = offset + (1 + M) * truth`. So `matrix` is the inverse of his `1 + M`.)
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct SensorErrors<T> {
    /// What the accelerometer reads if nothing pushes, in m/s².
    pub accel_offset: Vector3<T>,
    /// What the gyroscope reads if nothing turns, in rad/s.
    pub gyro_offset: Vector3<T>,
    /// Corrects the scales and the angles between the axes of the accelerometer.
    pub accel_matrix: Matrix3<T>,
    /// The same for the gyroscope.
    pub gyro_matrix: Matrix3<T>,
}

impl<T: Real> SensorErrors<T> {
    /// A perfect sensor.
    #[must_use]
    pub fn none() -> Self {
        Self {
            accel_offset: Vector3::zeros(),
            gyro_offset: Vector3::zeros(),
            accel_matrix: Matrix3::identity(),
            gyro_matrix: Matrix3::identity(),
        }
    }

    /// What a perfect sensor would have read.
    #[must_use]
    pub fn correct(&self, reading: &Imu<T>) -> Imu<T> {
        Imu {
            gyro: self.gyro_matrix * (reading.gyro - self.gyro_offset),
            accel: self.accel_matrix * (reading.accel - self.accel_offset),
        }
    }
}

/// What the air does to something with rotors, for a [`Navigator`](super::Navigator) that [feels it](super::Navigator::feel_air).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Air<T> {
    /// How strongly the air holds it back along x and y of the body: the acceleration for each m/s through the air, in 1/s. That is [`Drag::across`](crate::rotors::Drag::across) divided by the
    /// mass.
    pub drag: T,
    /// How fast the air moves to the east and to the north, in m/s. (Wind reports say where it comes **from**.)
    pub wind: Vector2<T>,
}

impl<T: Real> Air<T> {
    /// No wind, and a resistance of 0.35 per second, as usual for small drones. A racing drone had 0.30 to 0.45 in most of 36 flights.
    #[must_use]
    pub fn still() -> Self {
        Self {
            drag: real(0.35),
            wind: Vector2::zeros(),
        }
    }
}

/// What is wrong with the height that a barometer tells, for a [`Navigator`](super::Navigator) that [uses one](super::Navigator::feel_pressure).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct BarometerErrors<T> {
    /// How much too high it is, in m. That is mostly the weather, which makes up to some hundred meters.
    pub offset: T,
}

impl<T: Real> BarometerErrors<T> {
    /// A perfect one, on a day with standard weather.
    #[must_use]
    pub fn none() -> Self {
        Self { offset: T::zero() }
    }
}

/// How a corrected value changes with the offset, the scales and the skews that correct it. `raw` is the reading without the offset.
pub(super) fn sensitivity<T: Real>(matrix: &Matrix3<T>, raw: &Vector3<T>) -> [Matrix3<T>; 3] {
    let mut skews = Matrix3::zeros();
    for (i, (row, column)) in SKEWS.into_iter().enumerate() {
        skews[(row, i)] = raw[column];
    }
    [-matrix, Matrix3::from_diagonal(raw), skews]
}

/// Where a body is on the Earth, how it moves and is turned there, and what is wrong with its motion sensor.
///
/// All directions are along the axes of the Earth (ECEF), see [`Geodetic`](super::Geodetic).
///
/// # Steps
///
/// A step has 15, 21 or 27 numbers, in this order. After them come three for the air, one for a barometer, or both. The first five kinds are those of Groves:
///
/// | Numbers | What | Unit |
/// |---|---|---|
/// | 0 to 2 | a turn about the axes of the **body** | rad |
/// | 3 to 5 | velocity | m/s |
/// | 6 to 8 | position | m |
/// | 9 to 11 | offsets of the accelerometer | m/s² |
/// | 12 to 14 | offsets of the gyroscope | rad/s |
/// | 15 to 17 | scales of the accelerometer | 1 |
/// | 18 to 20 | scales of the gyroscope | 1 |
/// | 21 to 23 | skews of the accelerometer: x with y, x with z, y with z | rad |
/// | 24 to 26 | skews of the gyroscope | rad |
/// | then 3 for 18, 24, 30, and for 19, 25, 31 | wind to the east and to the north, and the resistance of the air | m/s and 1/s |
/// | the last one of 16, 22, 28, and of 19, 25, 31 | offset of the barometer | m |
///
/// Position and velocity move on their own, and not along the arc of a [`Pose`](crate::Pose), so that a satellite receiver does not teach a wrong heading.
/// [`Pose`](crate::Pose#in-a-filter) tells more.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct NavigationState<T> {
    /// In m from the center of the Earth. Always in `f64`, because an `f32` only has steps of half a meter there.
    pub position: Vector3<f64>,
    /// Over the ground, in m/s.
    pub velocity: Vector3<T>,
    /// Turns directions as the body sees them into those of the Earth.
    pub orientation: Rotation<T>,
    /// What corrects the motion sensor.
    pub sensor: SensorErrors<T>,
    /// What the air does. It only matters to a [`Navigator`](super::Navigator) that has errors for it.
    pub air: Air<T>,
    /// What corrects the barometer. The same holds for that.
    pub barometer: BarometerErrors<T>,
}

impl<T: Real, const N: usize> Manifold<T, N> for NavigationState<T> {
    fn plus(&self, step: &SVector<T, N>) -> Self {
        let part = |i: usize| step.fixed_rows::<3>(i).into_owned();
        let many = of_motion(N);
        let mut air = self.air;
        if has_air(N) {
            let change = part(many);
            air.wind += change.xy();
            air.drag += change.z;
        }
        let mut barometer = self.barometer;
        if has_barometer(N) {
            barometer.offset += step[N - 1];
        }
        let mut sensor = self.sensor;
        sensor.accel_offset += part(ACCEL_OFFSET);
        sensor.gyro_offset += part(GYRO_OFFSET);
        for (matrix, scale, skew) in [
            (&mut sensor.accel_matrix, ACCEL_SCALE, ACCEL_SKEW),
            (&mut sensor.gyro_matrix, GYRO_SCALE, GYRO_SKEW),
        ] {
            for (i, place) in SKEWS.into_iter().enumerate() {
                if scale + i < many {
                    matrix[(i, i)] += step[scale + i];
                }
                if skew + i < many {
                    matrix[place] += step[skew + i];
                }
            }
        }
        Self {
            position: self.position + wide(&part(POSITION)),
            velocity: self.velocity + part(VELOCITY),
            orientation: self.orientation * Rotation::exp(&part(TURN)),
            sensor,
            air,
            barometer,
        }
    }

    fn minus(&self, from: &Self) -> SVector<T, N> {
        let mut step = SVector::<T, N>::zeros();
        let many = of_motion(N);
        if has_air(N) {
            let wind = self.air.wind - from.air.wind;
            step.fixed_rows_mut::<2>(many).copy_from(&wind);
            step[many + 2] = self.air.drag - from.air.drag;
        }
        if has_barometer(N) {
            step[N - 1] = self.barometer.offset - from.barometer.offset;
        }
        let mut put = |i: usize, value: Vector3<T>| {
            if i + 3 <= many {
                step.fixed_rows_mut::<3>(i).copy_from(&value);
            }
        };
        let (new, old) = (&self.sensor, &from.sensor);
        put(TURN, (from.orientation.inverse() * self.orientation).log());
        put(VELOCITY, self.velocity - from.velocity);
        put(POSITION, (self.position - from.position).map(real::<T>));
        put(ACCEL_OFFSET, new.accel_offset - old.accel_offset);
        put(GYRO_OFFSET, new.gyro_offset - old.gyro_offset);
        for (change, scale, skew) in [
            (new.accel_matrix - old.accel_matrix, ACCEL_SCALE, ACCEL_SKEW),
            (new.gyro_matrix - old.gyro_matrix, GYRO_SCALE, GYRO_SKEW),
        ] {
            put(scale, change.diagonal());
            put(skew, Vector3::from(SKEWS.map(|place| change[place])));
        }
        step
    }

    fn transport(&self, step: &SVector<T, N>) -> SMatrix<T, N, N> {
        let turn = Rotation::exp(&-step.fixed_rows::<3>(TURN).into_owned());
        let mut all = SMatrix::<T, N, N>::identity();
        all.fixed_view_mut::<3, 3>(TURN, TURN)
            .copy_from(&turn.matrix());
        all
    }
}

impl<T: Real> NavigationState<T> {
    pub(super) fn is_finite(&self) -> bool {
        let Self {
            position,
            velocity,
            orientation,
            sensor,
            air,
            barometer,
        } = self;
        let (w, v) = orientation.quaternion();
        all_finite(position)
            && all_finite(velocity)
            && FloatCore::is_finite(w)
            && all_finite(&v)
            && all_finite(&sensor.accel_offset)
            && all_finite(&sensor.gyro_offset)
            && all_finite(&sensor.accel_matrix)
            && all_finite(&sensor.gyro_matrix)
            && all_finite(&air.wind)
            && FloatCore::is_finite(air.drag)
            && FloatCore::is_finite(barometer.offset)
    }

    /// Where it is after a short time in which a perfect sensor felt this.
    ///
    /// These are the equations of Groves for the axes of the Earth: they turn along with it, so what stands still seems to turn the other way, and what moves is
    /// pushed aside (Coriolis). It takes gravity and that push from the start of the step, and the average of the velocities before and after for the position. Use
    /// steps of 0.05 s or less.
    #[must_use]
    pub fn moved(&self, increment: &Increment<T>) -> Self {
        let Increment {
            turned,
            push,
            seconds,
        } = increment;
        let half = real::<T>(0.5);
        let earth = Vector3::z() * (real::<T>(-EARTH_RATE) * *seconds);
        let middle = Rotation::exp(&(earth * half)) * self.orientation;
        let fall = gravity(&self.position.map(real::<T>)) * *seconds;
        let aside = earth.cross(&self.velocity) * real::<T>(2.0);
        let velocity = self.velocity + middle.act(push) + fall + aside;
        Self {
            position: self.position + wide(&((self.velocity + velocity) * (half * *seconds))),
            velocity,
            orientation: Rotation::exp(&earth) * self.orientation * *turned,
            sensor: self.sensor,
            air: self.air,
            barometer: self.barometer,
        }
    }

    /// How the state and its errors change in a step. `raw` is the sum of the readings, each times its seconds, without any correction.
    ///
    /// The errors are followed to second order in the length of the step, so it does not matter much how long that is.
    pub(super) fn step<const N: usize>(
        &self,
        increment: &Increment<T>,
        raw: &Imu<T>,
        noise: &Noise<T>,
    ) -> Step<T, N, Self> {
        let Increment {
            turned,
            push,
            seconds: dt,
        } = *increment;
        let turn = turned.log();
        let (half, third) = (real::<T>(0.5), real::<T>(1.0 / 3.0));
        let one = Matrix3::<T>::identity();
        let start = self.orientation.matrix();
        let middle = start * Rotation::exp(&(turn * half)).matrix();
        // How a turn of the start changes the push along the axes of the Earth.
        let lever = start * cross_matrix(&push);

        let mut transition = SMatrix::<T, N, N>::identity();
        let mut put = |row: usize, column: usize, block: Matrix3<T>| {
            if column + 3 <= of_motion(N) {
                transition
                    .fixed_view_mut::<3, 3>(row, column)
                    .copy_from(&block);
            }
        };
        put(TURN, TURN, turned.inverse().matrix());
        put(VELOCITY, TURN, -lever);
        let coriolis = cross_matrix(&(Vector3::z() * (real::<T>(-2.0 * EARTH_RATE) * dt)));
        put(VELOCITY, VELOCITY, one + coriolis);
        let slope = gravity_slope(&self.position.map(real::<T>)) * dt;
        put(VELOCITY, POSITION, slope);
        put(POSITION, TURN, lever * (-half * dt));
        put(POSITION, VELOCITY, one * dt);
        put(POSITION, POSITION, one + slope * (half * dt));

        let sensor = &self.sensor;
        let accel = sensitivity(
            &sensor.accel_matrix,
            &(raw.accel - sensor.accel_offset * dt),
        );
        let columns = [ACCEL_OFFSET, ACCEL_SCALE, ACCEL_SKEW];
        for (i, (by, column)) in accel.into_iter().zip(columns).enumerate() {
            // An offset pushes all the time, and the others come as sums already.
            let by = middle * by * if i == 0 { dt } else { T::one() };
            put(VELOCITY, column, by);
            put(POSITION, column, by * (half * dt));
        }
        let back = Rotation::exp(&(turn * -half)).matrix();
        let gyro = sensitivity(&sensor.gyro_matrix, &(raw.gyro - sensor.gyro_offset * dt));
        let columns = [GYRO_OFFSET, GYRO_SCALE, GYRO_SKEW];
        for (i, (by, column)) in gyro.into_iter().zip(columns).enumerate() {
            let by = by * if i == 0 { dt } else { T::one() };
            put(TURN, column, back * by);
            // The turn grows evenly, so on average, it is half of that while it is pushed.
            put(VELOCITY, column, lever * by * -half);
            put(POSITION, column, lever * by * (-half * half * dt));
        }

        let mut spread = SMatrix::<T, N, N>::zeros();
        let square = |x: T| x * x;
        let (angles, speeds) = (square(noise.gyro) * dt, square(noise.accel) * dt);
        // What happened between two readings that are far apart is a guess.
        let missed = increment.seconds - real(GAP);
        let (more_turn, more_push) = if missed > T::zero() {
            (missed * missed * real(JERKED), missed * real(PUSHED))
        } else {
            (T::zero(), T::zero())
        };
        for i in 0..3 {
            spread[(TURN + i, TURN + i)] = angles + square(more_turn);
            let speeds = speeds + square(more_push);
            spread[(VELOCITY + i, VELOCITY + i)] = speeds;
            spread[(VELOCITY + i, POSITION + i)] = speeds * half * dt;
            spread[(POSITION + i, VELOCITY + i)] = speeds * half * dt;
            spread[(POSITION + i, POSITION + i)] = speeds * third * dt * dt;
            spread[(ACCEL_OFFSET + i, ACCEL_OFFSET + i)] = square(noise.accel_drift) * dt;
            spread[(GYRO_OFFSET + i, GYRO_OFFSET + i)] = square(noise.gyro_drift) * dt;
        }
        if has_air(N) {
            for i in 0..2 {
                let wind = of_motion(N) + i;
                spread[(wind, wind)] = square(noise.wind) * dt;
            }
        }
        if has_barometer(N) {
            spread[(N - 1, N - 1)] = square(noise.pressure_drift) * dt;
        }
        Step {
            state: self.moved(increment),
            transition,
            noise: spread,
        }
    }
}

/// The directions to the east and to the north, along the axes of the Earth. On a ball, which is off by up to 0.2°. That does not matter for wind.
fn map<T: Real>(position: &Vector3<f64>) -> [Vector3<T>; 2] {
    let up = position.normalize();
    // At a pole, every direction is as good as any other.
    let east = Vector3::z()
        .cross(&up)
        .try_normalize(1e-9)
        .unwrap_or_else(Vector3::x);
    [east.map(real::<T>), up.cross(&east).map(real::<T>)]
}

impl<T: Real> NavigationState<T> {
    /// How fast it moves through the air, along the axes of the body.
    pub(super) fn through_air(&self) -> Vector3<T> {
        let [east, north] = map(&self.position);
        let wind = east * self.air.wind.x + north * self.air.wind.y;
        self.orientation.inverse().act(&(self.velocity - wind))
    }

    /// How the height that a barometer tells changes with the errors of the state.
    pub(super) fn pressure_slope<const N: usize>(&self) -> SMatrix<T, 1, N> {
        let mut slope = SMatrix::<T, 1, N>::zeros();
        let up = self.position.normalize().map(real::<T>);
        slope
            .fixed_view_mut::<1, 3>(0, POSITION)
            .copy_from(&up.transpose());
        if has_barometer(N) {
            slope[(0, N - 1)] = T::one();
        }
        slope
    }

    /// How what the accelerometer feels along x and y differs from what the resistance of the air should be, if errors of the state change: predicted minus corrected. `raw` is an average reading.
    pub(super) fn air_slope<const N: usize>(&self, raw: &Vector3<T>) -> SMatrix<T, 2, N> {
        let mut slope = SMatrix::<T, 2, N>::zeros();
        let mut put = |column: usize, block: &Matrix3<T>| {
            if column + 3 <= of_motion(N) {
                slope
                    .fixed_view_mut::<2, 3>(0, column)
                    .copy_from(&block.fixed_view::<2, 3>(0, 0));
            }
        };
        let (drag, through) = (self.air.drag, self.through_air());
        let back = self.orientation.inverse().matrix();
        put(TURN, &(cross_matrix(&through) * -drag));
        put(VELOCITY, &(back * -drag));
        let sensor = &self.sensor;
        let by = sensitivity(&sensor.accel_matrix, &(raw - sensor.accel_offset));
        for (by, column) in by.iter().zip([ACCEL_OFFSET, ACCEL_SCALE, ACCEL_SKEW]) {
            put(column, &-by);
        }
        if has_air(N) {
            let [east, north] = map(&self.position);
            let last = of_motion(N);
            for (i, direction) in [east, north].iter().enumerate() {
                let blown = back * direction * drag;
                slope.set_column(last + i, &blown.xy());
            }
            slope.set_column(last + 2, &-through.xy());
        }
        slope
    }
}

/// From how many seconds between two readings on it is a guess what happened, how strongly the turning rate may have changed meanwhile, in rad/s², and how strongly
/// something may have pushed, in m/s².
const GAP: f64 = 0.1;
const JERKED: f64 = 5.0;
const PUSHED: f64 = 5.0;

#[cfg(test)]
mod tests {
    use nalgebra::{SMatrix, SVector, Vector2, Vector3};
    use skeg::manifold::Manifold;

    use super::{
        super::{Geodetic, Integrator},
        Air, BarometerErrors, Imu, NavigationState, Noise, POSITION, SensorErrors, TURN, VELOCITY,
    };
    use crate::Rotation;

    /// A drone that turns and is pushed a lot, with a sensor that is off in every way.
    fn start() -> NavigationState<f64> {
        let place = Geodetic {
            latitude: 0.6,
            longitude: -2.0,
            height: 500.0,
        };
        let step = SVector::<f64, 27>::from_fn(|i, _| match i {
            0..3 => 0.4 - 0.5 * i as f64,
            3..6 => 15.0 - 7.0 * (i - 3) as f64,
            6..9 => 0.0,
            9..15 => 0.03 * (i as f64 - 11.0),
            _ => 0.01 * (i as f64 - 20.0),
        });
        NavigationState {
            position: place.to_ecef(),
            velocity: Vector3::zeros(),
            orientation: place.level(),
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        }
        .plus(&step)
    }

    fn reading(t: f64) -> Imu<f64> {
        Imu {
            gyro: Vector3::new(1.5, -2.0, 1.0) + Vector3::new(3.0, 1.0, -2.0) * t,
            accel: Vector3::new(3.0, -4.0, 14.0) + Vector3::new(-20.0, 10.0, 5.0) * t,
        }
    }

    /// Goes through 20 ms, and returns the sum of the readings too.
    fn fly(from: &NavigationState<f64>) -> (Integrator<f64>, Imu<f64>) {
        let mut sum = Integrator::new();
        let mut raw = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::zeros(),
        };
        for i in 0..20 {
            let reading = reading(f64::from(i) * 0.001);
            sum.add(&from.sensor.correct(&reading), 0.001);
            raw.gyro += reading.gyro * 0.001;
            raw.accel += reading.accel * 0.001;
        }
        (sum, raw)
    }

    #[test]
    fn errors_grow_as_small_differences_do() {
        let start = start();
        let (sum, raw) = fly(&start);
        let step = start.step::<27>(sum.sum(), &raw, &Noise::default());
        for column in 0..27 {
            // A position in ECEF has steps of 1e-9 m, so not too small.
            let small = 3e-3;
            let end = |size: f64| {
                let mut change = SVector::<f64, 27>::zeros();
                change[column] = size;
                let from = start.plus(&change);
                from.moved(fly(&from).0.sum())
            };
            let seen: SVector<f64, 27> = end(small).minus(&end(-small)) / (2.0 * small);
            let claimed = step.transition.column(column).into_owned();
            let off = (seen - claimed).amax();
            assert!(
                off < 1.5e-4 * claimed.amax().max(1.0),
                "{column}: {off}\n{seen}{claimed}"
            );
            // What is small has to be right too, such as how fast a wrong turning rate leads to a wrong position.
            for part in [TURN, VELOCITY, POSITION] {
                let part = |all: &SVector<f64, 27>| all.fixed_rows::<3>(part).into_owned();
                let (seen, claimed) = (part(&seen), part(&claimed));
                let off = (seen - claimed).norm();
                assert!(
                    off < 0.03 * seen.norm() + 1e-6,
                    "{column}: {seen} {claimed}"
                );
            }
        }
    }

    #[test]
    fn what_the_air_does_changes_as_small_differences_do() {
        let mut start = start();
        start.air.wind = Vector2::new(3.0, -5.0);
        let raw = Vector3::new(-2.0, 1.5, 12.0);
        let predicted = |state: &NavigationState<f64>| {
            let reading = Imu {
                gyro: Vector3::zeros(),
                accel: raw,
            };
            let felt = state.sensor.correct(&reading).accel;
            -(state.through_air() * state.air.drag).xy() - felt.xy()
        };
        let claimed = start.air_slope::<30>(&raw);
        for column in 0..30 {
            let mut change = SVector::<f64, 30>::zeros();
            change[column] = 1e-3;
            let seen = (predicted(&start.plus(&change)) - predicted(&start.plus(&-change))) / 2e-3;
            let off = (seen - claimed.column(column)).norm();
            assert!(off < 1e-5, "{column}: {seen} {}", claimed.column(column));
        }
        // Wind to the east is what blows along x of a map.
        start.velocity = Vector3::zeros();
        start.air.wind = Vector2::new(3.0, 0.0);
        let level = Geodetic::from_ecef(&start.position).level::<f64>();
        start.orientation = level;
        assert!((start.through_air() + Vector3::x() * 3.0).norm() < 0.02);
    }

    #[test]
    fn the_barometer_is_always_the_last_one() {
        fn check<const N: usize>() {
            let x = start();
            let mut change = SVector::<f64, N>::zeros();
            change[N - 1] = 2.0;
            assert!((x.plus(&change).barometer.offset - x.barometer.offset - 2.0).abs() < 1e-12);
            assert_eq!(x.plus(&change).air, x.air);
            let all = SVector::<f64, N>::from_fn(|i, _| 1e-3 * (i as f64 + 1.0));
            assert!((SVector::<f64, N>::from(x.plus(&all).minus(&x)) - all).amax() < 1e-8);
            // One meter higher, or an offset of one more meter, looks the same.
            let slope = x.pressure_slope::<N>();
            let height = |x: &NavigationState<f64>| {
                Geodetic::from_ecef(&x.position).height + x.barometer.offset
            };
            for column in 0..N {
                let mut change = SVector::<f64, N>::zeros();
                change[column] = 0.1;
                let seen = (height(&x.plus(&change)) - height(&x.plus(&-change))) / 0.2;
                // Up is taken from a ball, and not from the ellipsoid.
                assert!((seen - slope[column]).abs() < 4e-3, "{N} {column}");
            }
        }
        check::<16>();
        check::<22>();
        check::<28>();
        check::<19>();
        check::<25>();
        check::<31>();
    }

    #[test]
    fn it_is_a_state_for_a_filter() {
        let x = start();
        let a = SVector::<f64, 27>::from_fn(|i, _| 0.02 * (i as f64 - 13.0));
        let y = x.plus(&a);
        let back: SVector<f64, 27> = y.minus(&x);
        assert!((back - a).amax() < 1e-8);
        // A small error, seen from both.
        let error = SVector::<f64, 27>::from_fn(|i, _| 1e-5 * (i as f64 - 10.0));
        let moved: SMatrix<f64, 27, 27> = x.transport(&a);
        let there: SVector<f64, 27> = x.plus(&error).plus(&a).minus(&y);
        assert!((there - moved * error).amax() < 1e-8);
        // The smaller ones are the beginning of the large one.
        let few: SVector<f64, 15> = y.minus(&x);
        assert_eq!(few, back.fixed_rows::<15>(0));
        assert_eq!(x.plus(&few).sensor.accel_matrix, x.sensor.accel_matrix);
        // With the air, only its three come after them.
        let more = SVector::<f64, 18>::from_fn(|i, _| 0.1 + 0.01 * i as f64);
        let y = x.plus(&more);
        assert_eq!(y.sensor.accel_matrix, x.sensor.accel_matrix);
        assert!((y.air.wind.x - 0.25).abs() < 1e-12 && (y.air.drag - 0.62).abs() < 1e-12);
        let back: SVector<f64, 18> = y.minus(&x);
        assert!((back - more).amax() < 1e-8);
        assert_eq!(x.plus(&a).air, x.air);
        assert_eq!(
            x.orientation.inverse() * x.orientation,
            Rotation::identity()
        );
    }
}
