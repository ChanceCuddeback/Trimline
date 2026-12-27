//! The navigator next to the filter of Groves, on his data.
//!
//! The drives, the sizes of all errors, and the equations of the filter that ours is compared with are from the software for his book, "Principles of GNSS, Inertial, and Multisensor
//! Integrated Navigation Systems", 2nd edition. See `groves/README.md` and `groves/LICENSE.txt`. His filter is written anew in here from those equations: loosely coupled, with 15
//! states, in `f64`. On the same readings, it says the same as his own program.

mod common;

use std::f64::consts::PI;

use common::Rng;
use skeg::{
    Controller, Elapsed,
    real::{Real, real},
};
use trimline::{
    Rotation,
    imu::Imu,
    nalgebra::{Matrix3, Matrix6, SMatrix, SVector, UnitQuaternion, Vector3, Vector6},
    navigation::{
        Air, BarometerErrors, EARTH_RATE, Fix, Geodetic, NavigationState, Navigator, Noise,
        SensorErrors, Uncertainty, gravity,
    },
};

const DEGREE: f64 = PI / 180.0;
/// A millionth of the pull of gravity, in m/s².
const MICRO_G: f64 = 9.806_65e-6;

/// Where a car really is.
#[derive(Clone, Copy)]
struct Truth {
    seconds: f64,
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    orientation: Matrix3<f64>,
}

/// From the axes north, east and down to those of the Earth.
fn north_east_down(place: &Geodetic) -> Matrix3<f64> {
    let swap = Matrix3::new(0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0);
    place.level::<f64>().matrix() * swap
}

fn euler(roll: f64, pitch: f64, yaw: f64) -> Matrix3<f64> {
    let about = |axis: Vector3<f64>, angle: f64| Rotation::exp(&(axis * angle));
    (about(Vector3::z(), yaw) * about(Vector3::y(), pitch) * about(Vector3::x(), roll)).matrix()
}

fn drive(text: &str) -> Vec<Truth> {
    let line = |line: &str| {
        let n: Vec<f64> = line.split(',').map(|n| n.trim().parse().unwrap()).collect();
        let place = Geodetic {
            latitude: n[1] * DEGREE,
            longitude: n[2] * DEGREE,
            height: n[3],
        };
        let map = north_east_down(&place);
        Truth {
            seconds: n[0],
            position: place.to_ecef(),
            velocity: map * Vector3::new(n[4], n[5], n[6]),
            orientation: map * euler(n[7] * DEGREE, n[8] * DEGREE, n[9] * DEGREE),
        }
    };
    text.lines()
        .filter(|l| !l.trim().is_empty())
        .map(line)
        .collect()
}

/// What is wrong with a sensor, in the way of Groves: `reading = offset + (1 + matrix) * truth`, and more for the gyroscope if it is pushed.
struct Errors {
    accel_offset: Vector3<f64>,
    gyro_offset: Vector3<f64>,
    accel_matrix: Matrix3<f64>,
    gyro_matrix: Matrix3<f64>,
    by_push: Matrix3<f64>,
    accel_noise: f64,
    gyro_noise: f64,
    accel_step: f64,
    gyro_step: f64,
}

/// The cheap sensor of his examples 7 and 8.
fn consumer() -> Errors {
    Errors {
        accel_offset: Vector3::new(9000.0, -13000.0, 8000.0) * MICRO_G,
        gyro_offset: Vector3::new(-180.0, 260.0, -160.0) * (DEGREE / 3600.0),
        accel_matrix: Matrix3::new(
            50000.0, -15000.0, 10000.0, -7500.0, -60000.0, 12500.0, -12500.0, 5000.0, 20000.0,
        ) * 1e-6,
        gyro_matrix: Matrix3::new(
            40000.0, -14000.0, 12500.0, 0.0, -30000.0, -7500.0, 0.0, 0.0, -17500.0,
        ) * 1e-6,
        by_push: Matrix3::new(
            90.0, -110.0, -60.0, -50.0, 190.0, -160.0, 30.0, 110.0, -130.0,
        ) * (DEGREE / (3600.0 * 9.80665)),
        accel_noise: 1000.0 * MICRO_G,
        gyro_noise: DEGREE / 60.0,
        accel_step: 0.1,
        gyro_step: 2e-3,
    }
}

/// The good one of his examples 3 and 4.
fn tactical() -> Errors {
    Errors {
        accel_offset: Vector3::new(900.0, -1300.0, 800.0) * MICRO_G,
        gyro_offset: Vector3::new(-9.0, 13.0, -8.0) * (DEGREE / 3600.0),
        accel_matrix: Matrix3::new(
            500.0, -300.0, 200.0, -150.0, -600.0, 250.0, -250.0, 100.0, 450.0,
        ) * 1e-6,
        gyro_matrix: Matrix3::new(400.0, -300.0, 250.0, 0.0, -300.0, -150.0, 0.0, 0.0, -350.0)
            * 1e-6,
        by_push: Matrix3::new(0.9, -1.1, -0.6, -0.5, 1.9, -1.6, 0.3, 1.1, -1.3)
            * (DEGREE / (3600.0 * 9.80665)),
        accel_noise: 100.0 * MICRO_G,
        gyro_noise: 0.01 * DEGREE / 60.0,
        accel_step: 1e-2,
        gyro_step: 2e-4,
    }
}

fn earth(seconds: f64) -> Matrix3<f64> {
    Rotation::exp(&(Vector3::z() * (-EARTH_RATE * seconds))).matrix()
}

/// How a turn by `angle` changes a push on average: the mean of all rotations on the way.
fn average(angle: &Vector3<f64>) -> Matrix3<f64> {
    Rotation::right_jacobian(&-angle)
}

/// What a perfect sensor reads between two moments (his `Kinematics_ECEF`).
fn felt(from: &Truth, to: &Truth) -> Imu<f64> {
    let dt = to.seconds - from.seconds;
    let turn = to.orientation.transpose() * earth(dt) * from.orientation;
    let axis = Vector3::new(
        turn[(1, 2)] - turn[(2, 1)],
        turn[(2, 0)] - turn[(0, 2)],
        turn[(0, 1)] - turn[(1, 0)],
    ) * 0.5;
    let sine = axis.norm();
    let angle = sine.atan2((turn.trace() - 1.0) * 0.5);
    let axis = if sine > 1e-9 {
        axis * (angle / sine)
    } else {
        axis
    };
    let aside = Vector3::z().cross(&from.velocity) * (2.0 * EARTH_RATE);
    let push = (to.velocity - from.velocity) / dt - gravity(&from.position) + aside;
    let half = Vector3::z().cross_matrix() * (0.5 * EARTH_RATE * dt);
    let middle = from.orientation * average(&axis) - half * from.orientation;
    Imu {
        gyro: axis / dt,
        accel: middle.try_inverse().unwrap() * push,
    }
}

/// A sensor with all of its errors (his `IMU_model`).
struct Sensor {
    errors: Errors,
    /// What rounding to whole steps has left over.
    rest: Imu<f64>,
}

impl Sensor {
    fn new(errors: Errors) -> Self {
        let zero = Vector3::zeros();
        Self {
            errors,
            rest: Imu {
                gyro: zero,
                accel: zero,
            },
        }
    }

    fn reads(&mut self, truth: &Imu<f64>, dt: f64, rng: &mut Rng) -> Imu<f64> {
        let e = &self.errors;
        let one = Matrix3::identity();
        let mut noise = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size / dt.sqrt());
        let accel = e.accel_offset
            + (one + e.accel_matrix) * truth.accel
            + noise(e.accel_noise)
            + self.rest.accel;
        let gyro = e.gyro_offset
            + (one + e.gyro_matrix) * truth.gyro
            + e.by_push * truth.accel
            + noise(e.gyro_noise)
            + self.rest.gyro;
        let read = Imu {
            accel: (accel / e.accel_step).map(f64::round) * e.accel_step,
            gyro: (gyro / e.gyro_step).map(f64::round) * e.gyro_step,
        };
        self.rest = Imu {
            accel: accel - read.accel,
            gyro: gyro - read.gyro,
        };
        read
    }
}

/// How his filter is set up.
#[derive(Clone, Copy)]
struct Setup {
    turn: f64,
    accel_offset: f64,
    gyro_offset: f64,
    gyro: f64,
    accel: f64,
    accel_drift: f64,
    gyro_drift: f64,
}

const POSITION_SIGMA: f64 = 2.5;
const SPEED_SIGMA: f64 = 0.1;

const CONSUMER: Setup = Setup {
    turn: 2.0 * DEGREE,
    accel_offset: 10_000.0 * MICRO_G,
    gyro_offset: 200.0 * DEGREE / 3600.0,
    gyro: 0.01,
    accel: 0.2,
    accel_drift: 3.162e-3,
    gyro_drift: 6.325e-6,
};

const TACTICAL: Setup = Setup {
    turn: DEGREE,
    accel_offset: 1000.0 * MICRO_G,
    gyro_offset: 10.0 * DEGREE / 3600.0,
    gyro: 0.02 * DEGREE / 60.0,
    accel: 200.0 * MICRO_G,
    accel_drift: 3.162e-4,
    gyro_drift: 1.414e-6,
};

/// The filter of Groves with 15 states (his `Nav_equations_ECEF` and `LC_KF_Epoch`).
struct Groves {
    setup: Setup,
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    orientation: Matrix3<f64>,
    offsets: Vector6<f64>,
    covariance: SMatrix<f64, 15, 15>,
    accel: Vector3<f64>,
}

impl Groves {
    fn new(setup: Setup, start: &Truth) -> Self {
        let sigma = [setup.turn, 0.1, 10.0, setup.accel_offset, setup.gyro_offset];
        Self {
            setup,
            position: start.position,
            velocity: start.velocity,
            orientation: start.orientation,
            offsets: Vector6::zeros(),
            covariance: SMatrix::from_diagonal(&SVector::<f64, 15>::from_fn(|i, _| {
                sigma[i / 3] * sigma[i / 3]
            })),
            accel: Vector3::zeros(),
        }
    }

    fn step(&mut self, reading: &Imu<f64>, dt: f64) {
        let accel = reading.accel - self.offsets.fixed_rows::<3>(0);
        let angle = (reading.gyro - self.offsets.fixed_rows::<3>(3)) * dt;
        let half = Vector3::z().cross_matrix() * (0.5 * EARTH_RATE * dt);
        let middle = self.orientation * average(&angle) - half * self.orientation;
        let aside = Vector3::z().cross(&self.velocity) * (2.0 * EARTH_RATE);
        let velocity = self.velocity + (middle * accel + gravity(&self.position) - aside) * dt;
        self.position += (velocity + self.velocity) * (0.5 * dt);
        self.velocity = velocity;
        self.orientation = earth(dt) * self.orientation * Rotation::exp(&angle).matrix();
        self.accel = accel;
    }

    fn receive(&mut self, position: &Vector3<f64>, velocity: &Vector3<f64>, dt: f64) {
        let one = Matrix3::<f64>::identity();
        let turn = Vector3::z().cross_matrix() * EARTH_RATE;
        let mut phi = SMatrix::<f64, 15, 15>::identity();
        let mut put = |r: usize, c: usize, m: Matrix3<f64>| {
            phi.fixed_view_mut::<3, 3>(r, c).copy_from(&m);
        };
        put(0, 0, one - turn * dt);
        put(0, 12, self.orientation * dt);
        put(3, 0, (self.orientation * self.accel).cross_matrix() * -dt);
        put(3, 3, one - turn * (2.0 * dt));
        let up = self.position.normalize();
        let radius = 6_365_000.0;
        put(
            3,
            6,
            gravity(&self.position) * up.transpose() * (-2.0 * dt / radius),
        );
        put(3, 9, self.orientation * dt);
        put(6, 3, one * dt);
        let s = self.setup;
        let density = [s.gyro, s.accel, 0.0, s.accel_drift, s.gyro_drift];
        let noise = SMatrix::from_diagonal(&SVector::<f64, 15>::from_fn(|i, _| {
            density[i / 3] * density[i / 3] * dt
        }));
        let p = phi * (self.covariance + noise * 0.5) * phi.transpose() + noise * 0.5;

        let mut h = SMatrix::<f64, 6, 15>::zeros();
        h.fixed_view_mut::<3, 3>(0, 6).copy_from(&-one);
        h.fixed_view_mut::<3, 3>(3, 3).copy_from(&-one);
        let r = Matrix6::from_diagonal(&Vector6::from_fn(|i, _| {
            if i < 3 {
                POSITION_SIGMA.powi(2)
            } else {
                SPEED_SIGMA.powi(2)
            }
        }));
        let gain = p * h.transpose() * (h * p * h.transpose() + r).try_inverse().unwrap();
        let mut z = Vector6::zeros();
        z.fixed_rows_mut::<3>(0)
            .copy_from(&(position - self.position));
        z.fixed_rows_mut::<3>(3)
            .copy_from(&(velocity - self.velocity));
        let x = gain * z;
        self.covariance = (SMatrix::identity() - gain * h) * p;
        let part = |i: usize| x.fixed_rows::<3>(i).into_owned();
        self.orientation = (one - part(0).cross_matrix()) * self.orientation;
        self.velocity -= part(3);
        self.position -= part(6);
        self.offsets += x.fixed_rows::<6>(9);
    }
}

/// Typical errors in the second half: of the position in m, the velocity in m/s, the tilt and the heading in degrees.
#[derive(Clone, Copy, Debug, Default)]
struct Score {
    position: f64,
    velocity: f64,
    tilt: f64,
    heading: f64,
}

/// Squares of errors, and how many.
#[derive(Default)]
struct Sums(Score, u32);

impl Sums {
    fn add(
        &mut self,
        truth: &Truth,
        position: &Vector3<f64>,
        velocity: &Vector3<f64>,
        orientation: &Matrix3<f64>,
    ) {
        let up = truth.position.normalize();
        // About the axes of the Earth. Small enough to be a vector.
        let off = orientation * truth.orientation.transpose();
        let off = Vector3::new(
            off[(2, 1)] - off[(1, 2)],
            off[(0, 2)] - off[(2, 0)],
            off[(1, 0)] - off[(0, 1)],
        ) / (2.0 * DEGREE);
        let heading = off.dot(&up);
        self.0.position += (position - truth.position).norm_squared();
        self.0.velocity += (velocity - truth.velocity).norm_squared();
        self.0.tilt += (off - up * heading).norm_squared();
        self.0.heading += heading * heading;
        self.1 += 1;
    }

    fn typical(&self) -> Score {
        let root = |x: f64| (x / f64::from(self.1)).sqrt();
        let Score {
            position,
            velocity,
            tilt,
            heading,
        } = self.0;
        Score {
            position: root(position),
            velocity: root(velocity),
            tilt: root(tilt),
            heading: root(heading),
        }
    }
}

fn wide<T: Real>(v: &Vector3<T>) -> Vector3<f64> {
    v.map(|x| x.to_subset().unwrap_or(f64::NAN))
}

/// Both get the same readings, the same fixes and the same wrong start. Returns his score and ours, over several repetitions.
fn compare<T: Real, const N: usize>(
    drive: &[Truth],
    errors: fn() -> Errors,
    setup: Setup,
    noise: Noise<f64>,
    (scale, skew): (f64, f64),
) -> (Score, Score) {
    let (mut his, mut ours) = (Sums::default(), Sums::default());
    for seed in 1..=5 {
        let mut rng = Rng(seed * 7919);
        let mut sensor = Sensor::new(errors());
        let mut any = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size);
        let start = Truth {
            position: drive[0].position + any(POSITION_SIGMA),
            velocity: drive[0].velocity + any(SPEED_SIGMA),
            orientation: Rotation::exp(&any(setup.turn)).matrix() * drive[0].orientation,
            ..drive[0]
        };
        let mut groves = Groves::new(setup, &start);
        let single = |x: f64| real::<T>(x);
        let turn = UnitQuaternion::from_matrix(&start.orientation);
        let turn = Rotation::exp(&turn.scaled_axis().map(single));
        let mut navigator = Navigator::<T, N>::new(
            Noise {
                gyro: single(noise.gyro),
                accel: single(noise.accel),
                gyro_drift: single(noise.gyro_drift),
                accel_drift: single(noise.accel_drift),
                wind: real(0.3),
                pressure: real(0.3),
                pressure_drift: real(0.1),
            },
            NavigationState {
                position: start.position,
                velocity: start.velocity.map(single),
                orientation: turn,
                sensor: SensorErrors::none(),
                air: Air::still(),
                barometer: BarometerErrors::none(),
            },
            &Uncertainty {
                position: single(10.0),
                velocity: single(0.1),
                tilt: single(setup.turn),
                heading: single(setup.turn),
                accel_offset: single(setup.accel_offset),
                gyro_offset: single(setup.gyro_offset),
                scale: single(scale),
                skew: single(skew),
                wind: real(4.0),
                drag: real(0.1),
                pressure_offset: real(300.0),
            },
        );
        let half = drive.last().unwrap().seconds / 2.0;
        let mut last = drive[0].seconds;
        for pair in drive.windows(2) {
            let (before, now) = (&pair[0], &pair[1]);
            let dt = now.seconds - before.seconds;
            let reading = sensor.reads(&felt(before, now), dt, &mut rng);
            groves.step(&reading, dt);
            let reading = Imu {
                gyro: reading.gyro.map(single),
                accel: reading.accel.map(single),
            };
            navigator
                .step(&reading, Elapsed::seconds(single(dt)))
                .unwrap();
            if now.seconds - last >= 0.5 - 1e-6 {
                let mut any = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size);
                let position = now.position + any(POSITION_SIGMA);
                let velocity = now.velocity + any(SPEED_SIGMA);
                groves.receive(&position, &velocity, now.seconds - last);
                let fix = Fix::new(
                    position,
                    velocity.map(single),
                    single(POSITION_SIGMA),
                    single(POSITION_SIGMA),
                    single(SPEED_SIGMA),
                );
                assert!(navigator.receive(&fix, T::zero()).unwrap().accepted);
                last = now.seconds;
            }
            if now.seconds > half {
                his.add(now, &groves.position, &groves.velocity, &groves.orientation);
                let ours_now = navigator.now();
                let turned = UnitQuaternion::from(ours_now.orientation);
                let turned = turned
                    .to_rotation_matrix()
                    .matrix()
                    .map(|x| x.to_subset().unwrap_or(f64::NAN));
                ours.add(now, &ours_now.position, &wide(&ours_now.velocity), &turned);
            }
        }
    }
    (his.typical(), ours.typical())
}

const FIRST: &str = include_str!("groves/Profile_1.csv");
const SECOND: &str = include_str!("groves/Profile_2.csv");

/// Figures of our filter that mean the same as those of his.
const fn same(setup: Setup) -> Noise<f64> {
    Noise {
        gyro: setup.gyro,
        accel: setup.accel,
        gyro_drift: setup.gyro_drift,
        accel_drift: setup.accel_drift,
        wind: 0.3,
        pressure: 0.3,
        pressure_drift: 0.1,
    }
}

/// What is left for the cheap sensor if the filter knows of scales and skews: its scatter, the steps in which it counts, and what it does if it is pushed.
const KNOWN_SCALES: Noise<f64> = Noise {
    gyro: 0.001,
    accel: 0.03,
    ..same(CONSUMER)
};
const SCALE_AND_SKEW: (f64, f64) = (0.05, 0.01);

#[test]
fn his_filter_in_here_says_what_his_own_program_says() {
    let numbers = |text: &str| -> Vec<Vec<f64>> {
        let line = |line: &str| line.split(',').map(|n| n.parse().unwrap()).collect();
        text.lines().map(line).collect()
    };
    let vector = |line: &[f64], i: usize| Vector3::from_column_slice(&line[i..i + 3]);
    let results = numbers(include_str!("groves/Results_1.csv"));
    let (first, mut results) = (&results[0], results[1..].iter());
    let start = Truth {
        seconds: first[0],
        position: vector(first, 7),
        velocity: vector(first, 10),
        orientation: Matrix3::from_column_slice(&first[13..22]),
    };
    let mut groves = Groves::new(CONSUMER, &start);
    let (mut now, mut last, mut next) = (start.seconds, start.seconds, results.next());
    for line in numbers(include_str!("groves/Readings_1.csv")) {
        let reading = Imu {
            accel: vector(&line, 1),
            gyro: vector(&line, 4),
        };
        groves.step(&reading, line[0] - now);
        now = line[0];
        let Some(his) = next.filter(|his| (his[0] - now).abs() < 1e-6) else {
            continue;
        };
        groves.receive(&vector(his, 1), &vector(his, 4), now - last);
        (last, next) = (now, results.next());
        let orientation = Matrix3::from_column_slice(&his[13..22]);
        assert!((groves.position - vector(his, 7)).norm() < 1e-4);
        assert!((groves.velocity - vector(his, 10)).norm() < 1e-5);
        assert!((groves.orientation - orientation).norm() < 1e-6);
    }
    assert!(next.is_none() && now > 59.9);
}

#[test]
fn with_the_same_states_it_is_as_good_as_his() {
    for text in [FIRST, SECOND] {
        let drive = drive(text);
        for (errors, setup) in [(tactical as fn() -> Errors, TACTICAL), (consumer, CONSUMER)] {
            let (his, ours) = compare::<f64, 15>(&drive, errors, setup, same(setup), (0.0, 0.0));
            println!("{his:.3?}\n{ours:.3?}");
            for (his, ours) in [
                (his.position, ours.position),
                (his.velocity, ours.velocity),
                (his.tilt, ours.tilt),
                (his.heading, ours.heading),
            ] {
                assert!((0.75..1.1).contains(&(ours / his)), "{his} {ours}");
            }
        }
    }
}

#[test]
fn more_states_make_up_for_a_cheap_sensor() {
    for text in [FIRST, SECOND] {
        let drive = drive(text);
        let (his, ours) =
            compare::<f32, 27>(&drive, consumer, CONSUMER, KNOWN_SCALES, SCALE_AND_SKEW);
        println!("{his:.3?}\n{ours:.3?}");
        assert!(ours.velocity < 0.7 * his.velocity);
        assert!(ours.position < his.position);
        // The axes of his accelerometer are turned by up to 0.7° against those of his gyroscope. Nothing shows that, so it stays in the tilt.
        assert!(ours.tilt < 0.8);
        assert!(ours.heading < his.heading);
    }
}
