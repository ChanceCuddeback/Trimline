//! Navigation on the Earth: against known values, motions with a formula, and drones whose errors are known.

mod common;

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use common::Rng;
use skeg::{
    Controller, Elapsed,
    real::{Real, real},
};
use trimline::{
    Manifold, Rotation,
    attitude::{self, AttitudeFilter},
    imu::Imu,
    nalgebra::{Matrix3, SMatrix, SVector, UnitQuaternion, Vector3},
    navigation::{
        Air, Aligned, Aligner, BarometerErrors, Compass, EARTH_RATE, Fix, Geodetic, Integrator,
        LearningNavigator, NavigationState, Navigator, Noise, SensorErrors, Site, Uncertainty,
        Whereabouts, gravity, pressure_height, source,
    },
};

/// Somewhere in Arizona.
const PLACE: Geodetic = Geodetic {
    latitude: 0.58,
    longitude: -1.95,
    height: 340.0,
};

fn wide<T: Real>(v: &Vector3<T>) -> Vector3<f64> {
    v.map(|x| x.to_subset().unwrap_or(f64::NAN))
}

#[test]
fn places_are_where_maps_have_them() {
    let at = |latitude, longitude, height| {
        Geodetic {
            latitude,
            longitude,
            height,
        }
        .to_ecef()
    };
    // The half axes of WGS 84.
    assert!((at(0.0, 0.0, 0.0) - Vector3::x() * 6_378_137.0).norm() < 1e-8);
    assert!((at(0.0, FRAC_PI_2, 100.0) - Vector3::y() * 6_378_237.0).norm() < 1e-8);
    assert!((at(-FRAC_PI_2, 0.3, 0.0) + Vector3::z() * 6_356_752.314_245).norm() < 1e-6);
    // Each place lies on the ellipsoid if its height is 0, and straight above that otherwise.
    let mut rng = Rng(3);
    for _ in 0..1000 {
        let (latitude, longitude) = (PI * (rng.uniform() - 0.5), TAU * (rng.uniform() - 0.5));
        let ground = at(latitude, longitude, 0.0);
        let across = ground.xy().norm() / 6_378_137.0;
        let along = ground.z / 6_356_752.314_245;
        assert!((across * across + along * along - 1.0).abs() < 1e-12);
        let height = 1e6 * rng.uniform() - 1e4;
        let there = at(latitude, longitude, height);
        let place = Geodetic::from_ecef(&there);
        let up = place.level::<f64>().act(&Vector3::z());
        assert!((there - ground - up * height).norm() < 1e-6);
        assert!((place.height - height).abs() < 1e-6);
        assert!((place.to_ecef() - there).norm() < 1e-6);
        // North is where the latitude grows, and east where the longitude does.
        let north = at(latitude + 1e-6, longitude, height) - there;
        let east = at(latitude, longitude + 1e-6, height) - there;
        assert!(north.angle(&place.level::<f64>().act(&Vector3::y())) < 1e-6);
        assert!(east.angle(&place.level::<f64>().act(&Vector3::x())) < 1e-6);
    }
    // The poles have no longitude, but they have a height.
    let pole = Geodetic::from_ecef(&Vector3::new(0.0, 0.0, 6_356_762.314_245));
    assert!((pole.height - 10.0).abs() < 1e-6 && (pole.latitude - FRAC_PI_2).abs() < 1e-9);
}

#[test]
fn gravity_is_that_of_the_tables() {
    // Normal gravity of WGS 84, by the formula of Somigliana.
    for degrees in [-90_i32, -60, -45, 0, 10, 30, 45, 70, 90] {
        let latitude = f64::from(degrees).to_radians();
        let sine = latitude.sin().powi(2);
        let known = 9.780_325_335_9 * (1.0 + 0.001_931_852_652_41 * sine)
            / (1.0 - 0.006_694_379_990_14 * sine).sqrt();
        let place = Geodetic {
            latitude,
            longitude: 1.0,
            height: 0.0,
        };
        let pull = gravity(&place.to_ecef());
        // Only the largest part of the bulge is in there.
        assert!((pull.norm() - known).abs() < 1.5e-4, "{degrees}: {pull}");
        let up = place.level::<f64>().act(&Vector3::z());
        assert!((-pull).angle(&up) < 1e-5);
        let single = gravity(&place.to_ecef().map(|x| x as f32));
        assert!((wide(&single) - pull).norm() < 1e-5);
    }
    // 0.3086 mGal per m.
    let high = Geodetic {
        height: 1340.0,
        ..PLACE
    };
    let less = gravity(&PLACE.to_ecef()).norm() - gravity(&high.to_ecef()).norm();
    assert!((less - 3.086e-3).abs() < 1e-5, "{less}");
}

/// Averages over each reading, as a chip gives them, of a turn and a push that are known at any time.
fn averages(
    seconds: f64,
    count: u32,
    turned: impl Fn(f64) -> Rotation<f64>,
    push: impl Fn(f64) -> Vector3<f64>,
) -> Vec<Imu<f64>> {
    let dt = seconds / f64::from(count);
    let fine = 40;
    let small = dt / f64::from(fine);
    let average = |i| {
        let mut sum = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::zeros(),
        };
        for k in 0..fine {
            let t = f64::from(i) * dt + (f64::from(k) + 0.5) * small;
            let (before, after) = (turned(t - small / 2.0), turned(t + small / 2.0));
            sum.gyro += (before.inverse() * after).log() / dt;
            sum.accel += turned(t).inverse().act(&push(t)) / f64::from(fine);
        }
        sum
    };
    (0..count).map(average).collect()
}

/// The true turn over that time, and the true change of the velocity along the axes at the start.
fn add_up(readings: &[Imu<f64>], seconds: f64) -> (Integrator<f64>, Vector3<f64>, Vector3<f64>) {
    let dt = seconds / readings.len() as f64;
    let mut all = Integrator::new();
    let (mut turn, mut push) = (Vector3::zeros(), Vector3::zeros());
    for reading in readings {
        all.add(reading, dt);
        turn += reading.gyro * dt;
        push += reading.accel * dt;
    }
    (all, turn, push)
}

#[test]
fn a_wobble_turns_what_a_plain_sum_does_not_see() {
    // Coning: the axis of a turn by 2° goes around 40 times per second. The gyroscope reads 1000 times per second.
    let (size, speed) = (2_f64.to_radians(), TAU * 40.0);
    let turned = |t: f64| {
        let axis = Vector3::new((speed * t).cos(), (speed * t).sin(), 0.0);
        Rotation::exp(&(axis * size))
    };
    // After whole rounds, it is back where it was. But it takes a steady rate about z for that.
    let rate = speed * (1.0 - size.cos());
    let (mut best, mut plain) = (Rotation::identity(), Rotation::identity());
    // A part is one round.
    let steps = 160_u32;
    let readings = averages(4.0, 4000, turned, |_| Vector3::zeros());
    for part in readings.chunks(4000 / steps as usize) {
        let (sum, turn, _) = add_up(part, 4.0 / f64::from(steps));
        best = best * sum.sum().turned;
        plain = plain * Rotation::exp(&turn);
    }
    let end = turned(0.0).inverse() * turned(4.0);
    let off = |found: Rotation<f64>| -> f64 { found.minus(&end).norm() / 4.0 };
    // 9 degrees per minute, and almost nothing with the correction.
    assert!(
        (off(plain) / rate - 1.0).abs() < 0.05,
        "{} {rate}",
        off(plain)
    );
    assert!(off(best) < 0.002 * rate, "{} of {rate}", off(best));
}

#[test]
fn rocking_with_a_push_in_the_same_rhythm_speeds_it_up() {
    // Sculling: it rocks by 1° about x, and its axis y is pushed with 20 m/s² in the same rhythm.
    let (size, speed, strength) = (1_f64.to_radians(), TAU * 40.0, 20.0);
    let turned = |t: f64| Rotation::exp(&(Vector3::x() * (size * (speed * t).sin())));
    let push = |t: f64| turned(t).act(&(Vector3::y() * (strength * (speed * t).sin())));
    let readings = averages(4.0, 4000, turned, push);
    let (mut best, mut plain, mut now) = (Vector3::zeros(), Vector3::zeros(), Rotation::identity());
    for part in readings.chunks(20) {
        let (sum, turn, push) = add_up(part, 0.02);
        // What only knows the sums takes the turn in the middle.
        plain += (now * Rotation::exp(&(turn * 0.5))).act(&push);
        best += now.act(&sum.sum().push);
        now = now * sum.sum().turned;
    }
    // The average of `strength sin * sin(size sin)` is known.
    let known = strength * size * 0.5 * 4.0;
    assert!((best.z / known - 1.0).abs() < 0.002, "{} {known}", best.z);
    assert!((plain.z - known).abs() > 0.5 * known, "{} {known}", plain.z);
}

#[test]
fn a_steady_turn_and_push_add_up_exactly() {
    let reading = Imu {
        gyro: Vector3::new(3.0, -2.0, 5.0),
        accel: Vector3::new(1.0, 4.0, 9.0),
    };
    let (sum, ..) = add_up(&[reading; 100], 0.1);
    let sum = sum.sum();
    assert!((sum.turned.log() - reading.gyro * 0.1).norm() < 1e-12);
    // The same as a sum over very many pushes.
    let push = (0..10_000).map(|i| {
        let t = (f64::from(i) + 0.5) * 1e-5;
        Rotation::exp(&(reading.gyro * t)).act(&reading.accel) * 1e-5
    });
    // It takes the turn within a reading to second order.
    assert!((sum.push - push.sum::<Vector3<f64>>()).norm() < 1e-5);
}

#[test]
fn what_stands_still_stays_there_and_what_moves_goes_around() {
    // A perfect sensor on a table feels that the Earth turns.
    let level = PLACE.level::<f64>();
    let position = PLACE.to_ecef();
    let still = Imu {
        gyro: level.inverse().act(&(Vector3::z() * EARTH_RATE)),
        accel: level.inverse().act(&-gravity(&position)),
    };
    let start = NavigationState {
        position,
        velocity: Vector3::zeros(),
        orientation: level,
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut now = start;
    for _ in 0..50 * 600 {
        let (sum, ..) = add_up(&[still; 2], 0.02);
        now = now.moved(sum.sum());
    }
    let off: SVector<f64, 27> = now.minus(&start);
    assert!(
        off.fixed_rows::<3>(6).norm() < 1e-4 && off.fixed_rows::<3>(0).norm() < 1e-9,
        "{off}"
    );

    // Without any push, it falls freely: in the axes of the stars, that is an ellipse around the Earth. Energy and momentum stay.
    let stars =
        |now: &NavigationState<f64>| now.velocity + Vector3::z().cross(&now.position) * EARTH_RATE;
    let conserved = |now: &NavigationState<f64>| {
        let v = stars(now);
        // The bulge of the Earth adds a bit to the attraction.
        let r = now.position.norm();
        let sine = now.position.z / r;
        let bulge = 0.5 * 1.082_627e-3 * (6_378_137.0 / r).powi(2) * (3.0 * sine * sine - 1.0);
        let energy = v.norm_squared() / 2.0 - 3.986_004_418e14 / r * (1.0 - bulge);
        (energy, now.position.cross(&v).z)
    };
    let mut now = NavigationState {
        velocity: level.act(&Vector3::new(3000.0, 7000.0, 1000.0)),
        ..start
    };
    let before = conserved(&now);
    let nothing = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::zeros(),
    };
    for _ in 0..50 * 300 {
        now = now.moved(add_up(&[nothing], 0.02).0.sum());
    }
    // At this speed, gravity changes within a step.
    let after = conserved(&now);
    assert!(
        (after.0 / before.0 - 1.0).abs() < 1e-5,
        "{before:?} {after:?}"
    );
    assert!(
        (after.1 / before.1 - 1.0).abs() < 1e-5,
        "{before:?} {after:?}"
    );
}

/// A drone of which everything is known: where it is and how it is turned at any time, by formulas.
struct Drone {
    level: Rotation<f64>,
    origin: Vector3<f64>,
    /// Size in m, speed in rad/s and start in rad of its movement, for three waves on each axis.
    waves: [[(f64, f64, f64); 3]; 3],
    /// The same for its heading, in rad.
    heading: [(f64, f64, f64); 2],
    /// How much it rocks, in rad and rad/s.
    rocks: (f64, f64),
}

struct Moment {
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    orientation: Rotation<f64>,
    /// What an accelerometer feels, along the axes of the Earth.
    felt: Vector3<f64>,
}

impl Drone {
    /// Flies around, up to some 10 m/s fast.
    fn lively(rng: &mut Rng) -> Self {
        let mut wave = |size: f64, slowest: f64| {
            let speed = slowest * (1.0 + 2.0 * rng.uniform());
            (size * (0.5 + rng.uniform()), speed, TAU * rng.uniform())
        };
        Self {
            level: PLACE.level(),
            origin: PLACE.to_ecef(),
            waves: [8.0, 8.0, 2.0]
                .map(|size| [wave(size, 0.3), wave(size, 0.3), wave(size / 4.0, 0.9)]),
            heading: [wave(1.5, 0.1), wave(0.7, 0.4)],
            rocks: (0.0, 0.0),
        }
    }

    /// Stays where it is.
    fn hovering(rng: &mut Rng) -> Self {
        let still = Self::lively(rng);
        Self {
            waves: still
                .waves
                .map(|axis| axis.map(|(size, speed, start)| (size * 0.003, speed, start))),
            heading: [(0.0, 1.0, 0.0); 2],
            ..still
        }
    }

    fn at(&self, t: f64) -> Moment {
        let sum = |waves: &[(f64, f64, f64)], order: i32| -> f64 {
            let shift = f64::from(order) * FRAC_PI_2;
            let wave = |(size, speed, start): &(f64, f64, f64)| {
                size * speed.powi(order) * (speed * t + start + shift).sin()
            };
            waves.iter().map(wave).sum()
        };
        let axes = |order| {
            self.level
                .act(&Vector3::from_fn(|i, _| sum(&self.waves[i], order)))
        };
        let position = self.origin + axes(0);
        let velocity = axes(1);
        let felt =
            axes(2) + Vector3::z().cross(&velocity) * (2.0 * EARTH_RATE) - gravity(&position);
        // The propellers push along the axis of the drone.
        let push = self.level.inverse().act(&felt);
        let yaw = sum(&self.heading, 0);
        let ahead = Vector3::new(yaw.cos(), yaw.sin(), 0.0);
        let z = push.normalize();
        let y = z.cross(&ahead).normalize();
        let axes = Matrix3::from_columns(&[y.cross(&z), y, z]);
        let turned = UnitQuaternion::from_matrix(&axes);
        let (size, speed) = self.rocks;
        let rocking = Vector3::new((speed * t).sin(), (speed * t).cos(), 0.0) * size;
        Moment {
            position,
            velocity,
            orientation: self.level * Rotation::from(turned) * Rotation::exp(&rocking),
            felt,
        }
    }

    /// What a perfect sensor reads on average between two times.
    fn felt(&self, from: f64, to: f64) -> Imu<f64> {
        let parts = 4;
        let dt = (to - from) / f64::from(parts);
        let mut sum = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::zeros(),
        };
        let mut before = self.at(from).orientation;
        for i in 0..parts {
            let t = from + f64::from(i) * dt;
            let (middle, after) = (self.at(t + dt / 2.0), self.at(t + dt).orientation);
            let earth = Rotation::exp(&(Vector3::z() * (EARTH_RATE * dt)));
            sum.gyro += (before.inverse() * earth * after).log() / (dt * f64::from(parts));
            sum.accel += middle.orientation.inverse().act(&middle.felt) / f64::from(parts);
            before = after;
        }
        sum
    }
}

/// A flight with a cheap sensor and a receiver.
#[derive(Clone, Copy)]
struct Flight {
    seconds: f64,
    /// Readings per second.
    rate: u32,
    noise: Noise<f64>,
    uncertainty: Uncertainty<f64>,
    antenna: Vector3<f64>,
    /// How late a fix comes, and what the filter is told, in seconds.
    late: (f64, f64),
    /// From when to when there are no satellites.
    outage: (f64, f64),
}

const USUAL: Flight = Flight {
    seconds: 90.0,
    rate: 200,
    noise: Noise {
        gyro: 0.000_5,
        accel: 0.01,
        gyro_drift: 0.000_02,
        accel_drift: 0.001,
        wind: 0.3,
        pressure: 0.3,
        pressure_drift: 0.1,
    },
    uncertainty: Uncertainty {
        position: 5.0,
        velocity: 0.5,
        tilt: 0.035,
        heading: 0.175,
        accel_offset: 0.2,
        gyro_offset: 0.01,
        scale: 0.01,
        skew: 0.01,
        wind: 4.0,
        drag: 0.1,
        pressure_offset: 300.0,
    },
    antenna: Vector3::new(0.05, -0.1, 0.12),
    late: (0.0, 0.0),
    outage: (1e9, 1e9),
};

/// Position and speed of a fix, in m to each side, in m upwards and in m/s.
const FIX: [f64; 3] = [1.5, 3.0, 0.15];

/// How little the sensors in here scatter. The default is for real ones, which scatter more.
fn quiet<T: Real>() -> Noise<T> {
    let noise = USUAL.noise;
    Noise {
        gyro: number(noise.gyro),
        accel: number(noise.accel),
        gyro_drift: number(noise.gyro_drift),
        accel_drift: number(noise.accel_drift),
        wind: number(noise.wind),
        pressure: number(noise.pressure),
        pressure_drift: number(noise.pressure_drift),
    }
}

fn number<T: Real>(x: f64) -> T {
    real(x)
}

/// Flies, and tells after each fix how far off the filter is: the time, the filter, and the step from what it says to the truth.
fn fly<T: Real, const N: usize>(
    flight: &Flight,
    drone: &Drone,
    rng: &mut Rng,
    mut tell: impl FnMut(f64, &Navigator<T, N>, &SVector<f64, N>),
) {
    let vector = |v: Vector3<f64>| v.map(number::<T>);
    let Flight {
        noise, uncertainty, ..
    } = flight;
    let start = drone.at(0.0);
    // The truth is off from the start as far as the filter believes.
    let sigma = [
        0.0,
        uncertainty.velocity,
        uncertainty.position,
        uncertainty.accel_offset,
        uncertainty.gyro_offset,
        uncertainty.scale,
        uncertainty.scale,
        uncertainty.skew,
        uncertainty.skew,
    ];
    let mut wrong = SVector::<f64, N>::from_fn(|i, _| rng.normal() * sigma[i / 3]);
    let up = start.orientation.inverse().act(&start.position.normalize());
    let tilt = Vector3::from_fn(|_, _| rng.normal() * uncertainty.tilt);
    let turn = tilt - up * tilt.dot(&up) + up * (rng.normal() * uncertainty.heading);
    wrong.fixed_rows_mut::<3>(0).copy_from(&turn);
    let mut truth = NavigationState {
        position: start.position,
        velocity: start.velocity,
        orientation: start.orientation,
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let guess: NavigationState<f64> = truth.plus(&-wrong);
    truth.sensor = SensorErrors::none();
    // What is wrong with the sensor. The filter starts without knowing it.
    let mut sensor_step = wrong;
    sensor_step.fixed_rows_mut::<9>(0).fill(0.0);
    truth = truth.plus(&sensor_step);

    let mut filter = Navigator::<T, N>::new(
        Noise {
            gyro: number(noise.gyro),
            accel: number(noise.accel),
            gyro_drift: number(noise.gyro_drift),
            accel_drift: number(noise.accel_drift),
            wind: number(noise.wind),
            pressure: number(noise.pressure),
            pressure_drift: number(noise.pressure_drift),
        },
        NavigationState {
            position: guess.position,
            velocity: vector(guess.velocity),
            orientation: Rotation::exp(&vector(guess.orientation.log())),
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        },
        &Uncertainty {
            position: number(uncertainty.position),
            velocity: number(uncertainty.velocity),
            tilt: number(uncertainty.tilt),
            heading: number(uncertainty.heading),
            accel_offset: number(uncertainty.accel_offset),
            gyro_offset: number(uncertainty.gyro_offset),
            scale: number(uncertainty.scale),
            skew: number(uncertainty.skew),
            wind: number(4.0),
            drag: number(0.1),
            pressure_offset: number(300.0),
        },
    )
    .with_antenna(vector(flight.antenna));

    let dt = 1.0 / f64::from(flight.rate);
    let invert = |m: &Matrix3<f64>| m.try_inverse().unwrap();
    for i in 1..=(flight.seconds * f64::from(flight.rate)) as u32 {
        let now = f64::from(i) * dt;
        let felt = drone.felt(now - dt, now);
        let mut any = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size);
        let sensor = &mut truth.sensor;
        sensor.gyro_offset += any(noise.gyro_drift * dt.sqrt());
        sensor.accel_offset += any(noise.accel_drift * dt.sqrt());
        let gyro = invert(&sensor.gyro_matrix) * (felt.gyro + any(noise.gyro / dt.sqrt()))
            + sensor.gyro_offset;
        let accel = invert(&sensor.accel_matrix) * (felt.accel + any(noise.accel / dt.sqrt()))
            + sensor.accel_offset;
        let reading = Imu {
            gyro: vector(gyro),
            accel: vector(accel),
        };
        filter.step(&reading, Elapsed::seconds(number(dt))).unwrap();
        // Five fixes per second.
        if i % (flight.rate / 5) != 0 || now < flight.late.0 + 0.1 {
            continue;
        }
        if !(flight.outage.0..flight.outage.1).contains(&now) {
            let then = now - flight.late.0;
            let seen = drone.at(then);
            let rate = drone.felt(then - 0.001, then + 0.001).gyro;
            let [across, upwards, speed] = FIX;
            let off = Vector3::new(
                across * rng.normal(),
                across * rng.normal(),
                upwards * rng.normal(),
            );
            let position =
                seen.position + seen.orientation.act(&flight.antenna) + drone.level.act(&off);
            let velocity = seen.velocity
                + seen.orientation.act(&rate.cross(&flight.antenna))
                + Vector3::from_fn(|_, _| speed * rng.normal());
            let fix = Fix::new(
                position,
                vector(velocity),
                number(across),
                number(upwards),
                number(speed),
            );
            assert!(
                filter
                    .receive(&fix, number(flight.late.1))
                    .unwrap()
                    .accepted
            );
        }
        let there = drone.at(now);
        (truth.position, truth.velocity, truth.orientation) =
            (there.position, there.velocity, there.orientation);
        let mean = &filter.estimate().mean;
        let sensor = &mean.sensor;
        let matrix = |m: &Matrix3<T>| m.map(|x| x.to_subset().unwrap());
        let known = NavigationState {
            position: mean.position,
            velocity: wide(&mean.velocity),
            orientation: Rotation::exp(&wide(&mean.orientation.log())),
            sensor: SensorErrors {
                accel_offset: wide(&sensor.accel_offset),
                gyro_offset: wide(&sensor.gyro_offset),
                accel_matrix: matrix(&sensor.accel_matrix),
                gyro_matrix: matrix(&sensor.gyro_matrix),
            },
            air: Air::still(),
            barometer: BarometerErrors::none(),
        };
        tell(now, &filter, &truth.minus(&known));
    }
}

/// The covariance in `f64`.
fn claimed<T: Real, const N: usize>(filter: &Navigator<T, N>) -> SMatrix<f64, N, N> {
    filter.estimate().covariance.map(|x| x.to_subset().unwrap())
}

/// Squares of errors compared to what is claimed, over several flights. 1 is honest. For each kind of error, and for all together. And how large they are.
struct Score {
    ratios: Vec<f64>,
    all: f64,
    typical: Vec<f64>,
}

fn score<T: Real, const N: usize>(
    flight: &Flight,
    flights: u64,
    drone: fn(&mut Rng) -> Drone,
    after: f64,
) -> Score {
    let mut result = Score {
        ratios: vec![0.0; N / 3],
        all: 0.0,
        typical: vec![0.0; N / 3],
    };
    let mut count = 0.0;
    for seed in 1..=flights {
        let mut rng = Rng(seed * 7919);
        let drone = drone(&mut rng);
        fly::<T, N>(flight, &drone, &mut rng, |now, filter, off| {
            if now < after {
                return;
            }
            count += 1.0;
            let covariance = claimed(filter);
            result.all += covariance.cholesky().unwrap().solve(off).dot(off) / N as f64;
            for i in 0..N / 3 {
                let block = covariance.fixed_view::<3, 3>(3 * i, 3 * i).into_owned();
                let off = off.fixed_rows::<3>(3 * i).into_owned();
                result.ratios[i] += block.try_inverse().unwrap().tr_mul(&off).dot(&off) / 3.0;
                result.typical[i] += off.norm_squared();
            }
        });
    }
    result.all /= count;
    result.ratios.iter_mut().for_each(|x| *x /= count);
    result
        .typical
        .iter_mut()
        .for_each(|x| *x = (*x / count).sqrt());
    result
}

#[test]
fn it_is_as_exact_as_it_claims() {
    let score = score::<f64, 27>(&USUAL, 20, Drone::lively, 30.0);
    println!("{:?} {:?} {}", score.ratios, score.typical, score.all);
    assert!((0.85..1.15).contains(&score.all), "{}", score.all);
    assert!(score.ratios.iter().all(|ratio| (0.6..1.5).contains(ratio)));
    // As documented: tilt and heading, velocity, position.
    assert!(
        score.typical[0].to_degrees() < 0.4 && score.typical[1] < 0.1 && score.typical[2] < 0.5
    );
}

#[test]
fn a_smaller_one_is_honest_if_there_is_less_to_know() {
    let flight = Flight {
        uncertainty: Uncertainty {
            scale: 0.0,
            skew: 0.0,
            ..USUAL.uncertainty
        },
        ..USUAL
    };
    let small = score::<f64, 15>(&flight, 10, Drone::lively, 30.0);
    assert!((0.8..1.2).contains(&small.all), "{}", small.all);
    let flight = Flight {
        uncertainty: Uncertainty {
            skew: 0.0,
            ..USUAL.uncertainty
        },
        ..USUAL
    };
    let middle = score::<f64, 21>(&flight, 10, Drone::lively, 30.0);
    assert!((0.8..1.2).contains(&middle.all), "{}", middle.all);
}

#[test]
fn single_precision_is_enough() {
    let flight = Flight {
        seconds: 600.0,
        ..USUAL
    };
    let run = |single: bool| {
        let mut rng = Rng(4242);
        let drone = Drone::lively(&mut rng);
        let mut all = vec![];
        if single {
            fly::<f32, 27>(&flight, &drone, &mut rng, |_, _, off| all.push(*off));
        } else {
            fly::<f64, 27>(&flight, &drone, &mut rng, |_, _, off| all.push(*off));
        }
        all
    };
    let (double, single) = (run(false), run(true));
    // 10 minutes. The difference is far below the errors themselves: 0.01°, 5 mm/s, 2 cm.
    for (a, b) in double.iter().zip(&single) {
        let off = a - b;
        let part = |i: usize| off.fixed_rows::<3>(i).norm();
        assert!(part(0) < 2e-4 && part(3) < 5e-3 && part(6) < 0.02, "{off}");
    }
}

#[test]
fn a_late_fix_is_as_good_as_one_in_time() {
    let typical = |late| score::<f64, 27>(&Flight { late, ..USUAL }, 6, Drone::lively, 30.0);
    let (never, known, ignored) = (
        typical((0.0, 0.0)),
        typical((0.193, 0.193)),
        typical((0.193, 0.0)),
    );
    println!(
        "{:?} {:?} {:?}",
        never.typical, known.typical, ignored.typical
    );
    assert!(
        known.typical[2] < 1.1 * never.typical[2] && (0.8..1.2).contains(&known.all),
        "{}",
        known.all
    );
    assert!(known.typical[1] < 1.3 * never.typical[1]);
    // If nobody says that it is late, position and velocity are wrong, and it does not know.
    assert!(
        ignored.typical[2] > 2.0 * known.typical[2] && ignored.all > 3.0,
        "{}",
        ignored.all
    );
}

#[test]
fn without_satellites_it_goes_on_for_a_while() {
    let flight = Flight {
        outage: (60.0, 80.0),
        ..USUAL
    };
    let (mut before, mut during, mut after, mut ratio, mut count) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for seed in 1..=20 {
        let mut rng = Rng(seed * 104_729);
        let drone = Drone::lively(&mut rng);
        fly::<f64, 27>(&flight, &drone, &mut rng, |now, filter, off| {
            let position = off.fixed_rows::<3>(6).into_owned();
            let square = position.norm_squared() / 20.0;
            if (now - 59.8).abs() < 0.01 {
                before += square;
            } else if (now - 79.8).abs() < 0.01 {
                during += square;
                let block = claimed(filter).fixed_view::<3, 3>(6, 6).into_owned();
                ratio += block
                    .try_inverse()
                    .unwrap()
                    .tr_mul(&position)
                    .dot(&position)
                    / 3.0;
                count += 1.0;
            } else if (now - 85.0).abs() < 0.01 {
                after += square;
            }
        });
    }
    let (before, during, after) = (before.sqrt(), during.sqrt(), after.sqrt());
    println!("{before} {during} {after} {}", ratio / count);
    // 20 s without any help. A sensor that nobody calibrated would be off by 40 m from its offset of 0.2 m/s² alone.
    assert!(during > 2.0 * before && during < 12.0, "{during}");
    assert!((0.4..1.8).contains(&(ratio / count)), "{}", ratio / count);
    assert!(after < 2.0 * before, "{after}");
}

#[test]
fn a_drone_that_hovers_does_not_learn_its_heading() {
    let heading = |drone: fn(&mut Rng) -> Drone| {
        let mut rng = Rng(99);
        let drone = drone(&mut rng);
        let mut sigma = 0.0;
        fly::<f64, 27>(&USUAL, &drone, &mut rng, |_, filter, _| {
            let up = filter
                .estimate()
                .mean
                .orientation
                .inverse()
                .act(&PLACE.to_ecef().normalize());
            let turn = claimed(filter).fixed_view::<3, 3>(0, 0).into_owned();
            sigma = up.dot(&(turn * up)).sqrt().to_degrees();
        });
        sigma
    };
    let (still, moving) = (heading(Drone::hovering), heading(Drone::lively));
    // It began with 10°.
    assert!(still > 8.0 && moving < 1.0, "{still} {moving}");
}

/// A filter that stands on the ground and knows roughly where.
fn standing<const N: usize>(heading: f64) -> (Navigator<f64, N>, Imu<f64>) {
    let level = PLACE.level::<f64>();
    let start = NavigationState {
        position: PLACE.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: level * Rotation::exp(&(Vector3::z() * heading)),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let reading = Imu {
        gyro: level.inverse().act(&(Vector3::z() * EARTH_RATE)),
        accel: level.inverse().act(&-gravity(&PLACE.to_ecef())),
    };
    (
        Navigator::new(quiet(), start, &Uncertainty::default()),
        reading,
    )
}

#[test]
fn a_compass_shows_the_heading() {
    let (mut filter, reading) = standing::<15>(0.15);
    // The field in Arizona points north and down. The compass is along the axes of the map.
    let field = Vector3::new(0.08, 0.5, -0.86).normalize();
    let known = PLACE.level::<f64>().act(&field);
    for i in 0..4000 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 20 == 0 {
            assert!(filter.see(&field, &known, 0.02).accepted);
        }
    }
    let off: Vector3<f64> = (PLACE.level::<f64>().inverse() * filter.now().orientation).log();
    // A direction says nothing about a turn around itself. The rest is right, and so the heading is right as far as it knows what is up.
    let around = field * off.dot(&field);
    assert!(
        (off - around).norm() < 0.002 && around.norm() < 0.04,
        "{off}"
    );
    assert!(off.z.abs() < 0.03, "{off}");
}

#[test]
fn what_makes_no_sense_changes_nothing() {
    let (mut filter, reading) = standing::<21>(0.0);
    for _ in 0..203 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
    }
    let before = filter.state();
    let nan = Vector3::new(0.0, f64::NAN, 0.0);
    assert_eq!(
        filter.step(
            &Imu {
                gyro: nan,
                ..reading
            },
            Elapsed::seconds(0.005)
        ),
        None
    );
    assert_eq!(
        filter.step(
            &Imu {
                accel: nan,
                ..reading
            },
            Elapsed::seconds(0.005)
        ),
        None
    );
    assert_eq!(filter.step(&reading, Elapsed::seconds(-1.0)), None);
    let good = Fix::new(PLACE.to_ecef(), Vector3::zeros(), 1.0, 2.0, 0.1);
    for (fix, age) in [
        (
            Fix {
                position: nan,
                ..good
            },
            0.0,
        ),
        (
            Fix {
                velocity: nan,
                ..good
            },
            0.0,
        ),
        (
            Fix {
                position_sigma: Vector3::zeros(),
                ..good
            },
            0.0,
        ),
        (
            Fix {
                velocity_sigma: nan,
                ..good
            },
            0.0,
        ),
        (good, -0.1),
        (good, f64::NAN),
        // It remembers 16 steps of 0.02 s.
        (good, 0.5),
    ] {
        assert_eq!(filter.receive(&fix, age), None);
    }
    assert_eq!(filter.state(), before);
    // One that is far off, if there is a limit.
    let far = Fix {
        position: good.position + Vector3::x() * 500.0,
        ..good
    };
    let mut careful = filter.clone().with_gate(5.0);
    assert!(!careful.receive(&far, 0.1).unwrap().accepted);
    assert_eq!(careful.state(), before);
    assert!(filter.receive(&good, 0.29).unwrap().accepted);
}

#[test]
fn it_goes_on_from_a_saved_state() {
    let (mut filter, reading) = standing::<27>(0.1);
    let fix = Fix::new(PLACE.to_ecef(), Vector3::zeros(), 1.0, 2.0, 0.1);
    for _ in 0..207 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
    }
    let (mut other, _) = standing::<27>(0.0);
    other.restore(filter.state());
    for _ in 0..100 {
        assert_eq!(filter.receive(&fix, 0.1), other.receive(&fix, 0.1));
        let time = Elapsed::seconds(0.005);
        assert_eq!(filter.step(&reading, time), other.step(&reading, time));
    }
}

#[test]
fn it_does_not_matter_how_the_readings_are_split() {
    // Vibration of a drone: it rocks by 0.5° and 60 times per second. 1000 readings per second go in, and the filter does its large steps 100 or 50 times per second.
    let mut rng = Rng(31);
    let drone = Drone {
        rocks: (0.5_f64.to_radians(), TAU * 60.0),
        ..Drone::lively(&mut rng)
    };
    let start = drone.at(0.0);
    let run = |interval: f64| {
        let start = NavigationState {
            position: start.position,
            velocity: start.velocity,
            orientation: start.orientation,
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        };
        let mut filter = Navigator::<f64, 15>::new(quiet(), start, &Uncertainty::default())
            .with_interval(interval);
        let mut last = None;
        for i in 0..20_000 {
            let now = f64::from(i) * 0.001;
            last = filter.step(&drone.felt(now, now + 0.001), Elapsed::seconds(0.001));
        }
        last.unwrap()
    };
    let end = drone.at(20.0);
    for interval in [0.01, 0.02] {
        let now = run(interval);
        let turn: Vector3<f64> = (end.orientation.inverse() * now.orientation).log();
        let (position, velocity) = (
            (now.position - end.position).norm(),
            (now.velocity - end.velocity).norm(),
        );
        // A plain sum would have turned by 0.5 (0.5°)² 377 rad/s = 0.8° per second.
        assert!(turn.norm().to_degrees() < 0.02, "{turn}");
        assert!(position < 0.05 && velocity < 0.01, "{position} {velocity}");
    }
}

#[test]
fn an_antenna_that_is_far_away_swings_along() {
    // 2 m away, so that a wrong heading of 10° puts it 35 cm off.
    let flight = Flight {
        antenna: Vector3::new(1.5, -1.0, 0.8),
        ..USUAL
    };
    let score = score::<f64, 27>(&flight, 6, Drone::lively, 5.0);
    assert!((0.8..1.2).contains(&score.all), "{}", score.all);
    // An antenna that swings shows how the body turns, so a rover that turns on the spot learns its heading from it. It has to turn back and
    // forth: during a steady turn, a wrong heading looks like an offset of the accelerometer.
    let turning = |t: f64| Rotation::exp(&(Vector3::z() * (2.0 * (0.7 * t).sin())));
    let rate = |t: f64| 1.4 * (0.7 * t).cos();
    let level = PLACE.level::<f64>();
    let (still, _) = standing::<15>(0.15);
    let antenna = Vector3::x() * 2.0;
    let mut filter = still.with_antenna(antenna);
    for i in 1..=8000_u32 {
        let now = f64::from(i) * 0.005;
        let turned = level * turning(now - 0.0025);
        let reading = Imu {
            gyro: Vector3::z() * rate(now - 0.0025)
                + turned.inverse().act(&(Vector3::z() * EARTH_RATE)),
            accel: turned.inverse().act(&-gravity(&PLACE.to_ecef())),
        };
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 40 == 0 {
            let turned = level * turning(now);
            let position = PLACE.to_ecef() + turned.act(&antenna);
            let velocity = turned.act(&(Vector3::y() * (2.0 * rate(now))));
            filter.receive(&Fix::new(position, velocity, 0.5, 0.5, 0.05), 0.0);
        }
    }
    let truth = level * turning(40.0);
    let off: Vector3<f64> = (truth.inverse() * filter.now().orientation).log();
    assert!(off.norm() < 0.01, "{off}");
}

#[test]
fn what_it_remembers_gets_corrected_too() {
    // Two late fixes at the same time say the same. The second one is no surprise any more.
    let (mut filter, reading) = standing::<15>(0.0);
    for _ in 0..200 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
    }
    let position = PLACE.to_ecef() + Vector3::new(8.0, -6.0, 5.0);
    let velocity = Vector3::new(0.8, 0.5, -0.6);
    let fix = Fix::new(position, velocity, 0.1, 0.1, 0.01);
    let first = filter.receive(&fix, 0.2).unwrap();
    let second = filter.receive(&fix, 0.2).unwrap();
    assert!(
        first.surprise > 5.0 && second.surprise < 0.01 * first.surprise,
        "{first:?} {second:?}"
    );
    // It goes on moving since then.
    let now = filter.now();
    let expected = position + velocity * 0.2;
    assert!(
        (now.position - expected).norm() < 0.02,
        "{}",
        now.position - expected
    );
}

#[test]
fn a_receiver_is_worse_upwards() {
    let (mut filter, reading) = standing::<15>(0.0);
    for _ in 0..200 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
    }
    filter.receive(
        &Fix::new(PLACE.to_ecef(), Vector3::zeros(), 0.1, 50.0, 0.1),
        0.0,
    );
    let spread = claimed(&filter).fixed_view::<3, 3>(6, 6).into_owned();
    let level = PLACE.level::<f64>().matrix();
    let sigma = (level.transpose() * spread * level)
        .diagonal()
        .map(f64::sqrt);
    // It began with 5 m on each axis.
    assert!(sigma.x < 0.11 && sigma.y < 0.11 && sigma.z > 4.0, "{sigma}");
}

#[test]
fn what_happens_between_readings_is_a_guess() {
    // Somebody turned it by 0.3 rad and pushed it by 1 m/s while no reading came for half a second.
    let (mut filter, reading) = standing::<15>(0.0);
    let block =
        |filter: &Navigator<f64, 15>, i: usize| claimed(filter).fixed_view::<3, 3>(i, i).trace();
    for _ in 0..200 {
        filter.step(&reading, Elapsed::seconds(0.005)).unwrap();
    }
    let before = (block(&filter, 0), block(&filter, 3));
    filter.step(&reading, Elapsed::seconds(0.5)).unwrap();
    let more = (block(&filter, 0) - before.0, block(&filter, 3) - before.1);
    assert!(more.0.sqrt() > 0.3 && more.1.sqrt() > 1.0, "{more:?}");
}

#[test]
fn it_finds_its_heading_even_from_a_bad_guess() {
    let uncertainty = Uncertainty {
        heading: 0.7,
        ..USUAL.uncertainty
    };
    let flight = Flight {
        uncertainty,
        ..USUAL
    };
    let score = score::<f64, 27>(&flight, 10, Drone::lively, 30.0);
    assert!((0.8..1.2).contains(&score.all), "{}", score.all);
    assert!(score.typical[0].to_degrees() < 0.5);
}

/// A cheap sensor with errors of the usual size. How well the offset of the gyroscope is known is up to the test.
struct Chip {
    errors: SensorErrors<f64>,
    known: Uncertainty<f32>,
}

impl Chip {
    fn new(rng: &mut Rng, gyro_offset: f64) -> Self {
        let usual = USUAL.uncertainty;
        let sigma = [
            usual.accel_offset,
            gyro_offset,
            usual.scale,
            usual.scale,
            usual.skew,
            usual.skew,
        ];
        let wrong = SVector::<f64, 27>::from_fn(|i, _| {
            if i < 9 {
                0.0
            } else {
                rng.normal() * sigma[i / 3 - 3]
            }
        });
        let perfect = NavigationState {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            orientation: Rotation::identity(),
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        };
        Self {
            errors: perfect.plus(&wrong).sensor,
            known: Uncertainty {
                gyro_offset: gyro_offset as f32,
                ..Uncertainty::default()
            },
        }
    }

    fn reads(&self, felt: &Imu<f64>, dt: f64, rng: &mut Rng) -> Imu<f32> {
        let mut any = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size / dt.sqrt());
        let gyro = felt.gyro + any(USUAL.noise.gyro);
        let accel = felt.accel + any(USUAL.noise.accel);
        let e = &self.errors;
        Imu {
            gyro: (e.gyro_matrix.try_inverse().unwrap() * gyro + e.gyro_offset).map(|x| x as f32),
            accel: (e.accel_matrix.try_inverse().unwrap() * accel + e.accel_offset)
                .map(|x| x as f32),
        }
    }
}

/// What a receiver says about a moment.
fn receive(drone: &Drone, then: f64, antenna: &Vector3<f64>, rng: &mut Rng) -> Fix<f32> {
    let [across, upwards, speed] = FIX;
    let seen = drone.at(then);
    let rate = drone.felt(then - 0.001, then + 0.001).gyro;
    let off = Vector3::new(
        across * rng.normal(),
        across * rng.normal(),
        upwards * rng.normal(),
    );
    let velocity = seen.velocity
        + seen.orientation.act(&rate.cross(antenna))
        + Vector3::from_fn(|_, _| speed * rng.normal());
    let position = seen.position + seen.orientation.act(antenna) + drone.level.act(&off);
    Fix::new(
        position,
        velocity.map(|x| x as f32),
        across as f32,
        upwards as f32,
        speed as f32,
    )
}

/// The turn from what is claimed to the truth about the axes of the body: the part about the vertical, and the rest.
fn wrong_turn(found: &NavigationState<f32>, truth: &Moment) -> (f64, f64) {
    let found = Rotation::exp(&wide(&found.orientation.log()));
    let off: Vector3<f64> = (found.inverse() * truth.orientation).log();
    let up = truth.orientation.inverse().act(&truth.position.normalize());
    let heading = off.dot(&up);
    (heading, (off - up * heading).norm())
}

/// Finds the orientation in many flights: after how many seconds it is done on average, and the squares of the errors of the heading and the tilt compared to what is claimed.
/// The same for the velocity comes last. It does not stop before `after` seconds.
fn align(
    drone: fn(&mut Rng) -> Drone,
    gyro_offset: f64,
    late: f64,
    antenna: Vector3<f64>,
    limit: f32,
    after: f64,
) -> (f64, f64, f64, f64) {
    let flights = 60_u32;
    let (mut seconds, mut heading, mut tilt, mut speed) = (0.0, 0.0, 0.0, 0.0);
    for seed in 1..=flights {
        let mut rng = Rng(u64::from(seed) * 7919);
        let drone = drone(&mut rng);
        let chip = Chip::new(&mut rng, gyro_offset);
        let mut aligner = Aligner::<f32>::new(quiet(), SensorErrors::none(), chip.known)
            .with_antenna(antenna.map(|x| x as f32))
            .with_limit(limit);
        let found = (1..=8000_u32).find_map(|i| {
            let now = f64::from(i) * 0.005;
            assert!(aligner.add(
                &chip.reads(&drone.felt(now - 0.005, now), 0.005, &mut rng),
                0.005
            ));
            if i % 40 != 0 || now < late + 0.05 {
                return None;
            }
            let fix = receive(&drone, now - late, &antenna, &mut rng);
            let aligned = aligner.receive(&fix, late as f32)?;
            (now > after).then_some((now, aligned))
        });
        let (now, aligned) = found.unwrap_or_else(|| panic!("flight {seed}"));
        let off = wrong_turn(&aligned.state, &drone.at(now));
        let faster = (wide(&aligned.state.velocity) - drone.at(now).velocity).norm();
        let claimed = aligned.uncertainty;
        assert!(claimed.heading < limit && claimed.tilt < 0.1);
        let part = |off: f64, sigma: f32| (off / f64::from(sigma)).powi(2) / f64::from(flights);
        seconds += now / f64::from(flights);
        heading += part(off.0, claimed.heading);
        tilt += part(off.1, claimed.tilt) / 2.0;
        speed += part(faster, claimed.velocity) / 3.0;
    }
    (seconds, heading, tilt, speed)
}

/// Flies in the same way, but 5 times more gently.
fn gentle(rng: &mut Rng) -> Drone {
    let lively = Drone::lively(rng);
    Drone {
        waves: lively
            .waves
            .map(|axis| axis.map(|(size, speed, start)| (size * 0.2, speed, start))),
        ..lively
    }
}

#[test]
fn it_finds_its_orientation_in_flight_without_any_guess() {
    let here = Vector3::zeros();
    let there = Vector3::new(0.5, -0.3, 0.4);
    for (name, drone, gyro_offset, late, antenna, limit, after, longest) in [
        (
            "lively",
            Drone::lively as fn(&mut Rng) -> Drone,
            0.000_5,
            0.0,
            here,
            0.35,
            0.0,
            2.0,
        ),
        (
            "late, antenna",
            Drone::lively,
            0.000_5,
            0.137,
            there,
            0.35,
            0.0,
            2.5,
        ),
        (
            "very late",
            Drone::lively,
            0.000_5,
            0.29,
            here,
            0.35,
            0.0,
            2.5,
        ),
        (
            "never rested",
            Drone::lively,
            0.01,
            0.0,
            here,
            0.35,
            0.0,
            2.0,
        ),
        (
            "a long time",
            Drone::lively,
            0.002,
            0.0,
            here,
            0.35,
            20.0,
            25.0,
        ),
        ("exact", Drone::lively, 0.000_5, 0.0, here, 0.1, 0.0, 10.0),
        ("gentle", gentle, 0.000_5, 0.0, here, 0.35, 0.0, 10.0),
    ] {
        let (seconds, heading, tilt, speed) =
            align(drone, gyro_offset, late, antenna, limit, after);
        println!("{name}: {seconds:.1} s, {heading:.2} {tilt:.2} {speed:.2}");
        assert!(seconds < longest, "{name}: {seconds}");
        // 1 is honest.
        // A wrong scale of the gyroscope adds up over the turns. What it claims then is the worst case.
        let least = if after > 0.0 { 0.15 } else { 0.5 };
        for ratio in [heading, tilt] {
            assert!((least..1.6).contains(&ratio), "{name}: {heading} {tilt}");
        }
        // The velocity since a late fix counts the tilt fully, which is a bit too careful.
        assert!((0.3..1.4).contains(&speed), "{name}: {speed}");
    }
}

#[test]
fn with_perfect_sensors_it_finds_exactly_the_right_orientation() {
    // In a fast plane, whose nose points anywhere. The fixes are late, and the antenna is far away.
    let antenna = Vector3::new(2.0, 1.0, -0.5);
    let perfect = Uncertainty {
        scale: 0.0,
        skew: 0.0,
        accel_offset: 0.0,
        gyro_offset: 0.0,
        ..Uncertainty::default()
    };
    for seed in 1..=50 {
        let mut rng = Rng(seed * 7919);
        let lively = Drone::lively(&mut rng);
        let mut drone = Drone {
            heading: lively
                .heading
                .map(|(size, speed, start)| (size * 3.0, speed, start)),
            ..lively
        };
        drone.waves[0][0] = (100_000.0, 0.005, 0.1);
        let mut aligner =
            Aligner::<f64>::new(quiet(), SensorErrors::none(), perfect).with_antenna(antenna);
        let mut found = None;
        for i in 1..=2000_u32 {
            let now = f64::from(i) * 0.005;
            aligner.add(&drone.felt(now - 0.005, now), 0.005);
            if i % 40 == 0 {
                let seen = drone.at(now - 0.1);
                let rate = drone.felt(now - 0.1005, now - 0.0995).gyro;
                let velocity = seen.velocity + seen.orientation.act(&rate.cross(&antenna));
                let position = seen.position + seen.orientation.act(&antenna);
                found = aligner.receive(&Fix::new(position, velocity, 0.1, 0.1, 0.1), 0.1);
            }
        }
        let (state, truth) = (found.unwrap().state, drone.at(10.0));
        let turn: Vector3<f64> = (state.orientation.inverse() * truth.orientation).log();
        assert!(turn.norm().to_degrees() < 0.1, "{seed}: {turn}");
        // A reading is an average, so it shows the rate from half a reading before. That is how much the swing of the antenna is off.
        let rate = |t: f64| drone.felt(t - 0.001, t + 0.001).gyro;
        let swing = (rate(9.9) - rate(9.895)).norm() * 0.5 * antenna.norm();
        let velocity = (state.velocity - truth.velocity).norm();
        let position = (state.position - truth.position).norm();
        assert!(velocity < 0.05 + 1.5 * swing, "{velocity} {swing}");
        assert!(position < 0.05 + 1.5 * swing, "{position} {swing}");
    }
}

#[test]
fn what_it_finds_is_a_good_start() {
    let (mut heading, mut honest, mut count) = (0.0, 0.0, 0.0);
    for seed in 1..=20 {
        let mut rng = Rng(seed * 15_485_863);
        let drone = Drone::lively(&mut rng);
        let chip = Chip::new(&mut rng, 0.000_5);
        let none = Vector3::zeros();
        let mut aligner = Aligner::<f32>::new(quiet(), SensorErrors::none(), chip.known);
        let mut navigator: Option<Navigator<f32, 27>> = None;
        for i in 1..=200 * 40_u32 {
            let now = f64::from(i) * 0.005;
            let reading = chip.reads(&drone.felt(now - 0.005, now), 0.005, &mut rng);
            let fix = (i % 40 == 0).then(|| receive(&drone, now, &none, &mut rng));
            if let Some(navigator) = &mut navigator {
                navigator.step(&reading, Elapsed::seconds(0.005)).unwrap();
                if let Some(fix) = fix {
                    assert!(navigator.receive(&fix, 0.0).unwrap().accepted);
                    if now > 30.0 {
                        let (off, _) = wrong_turn(&navigator.estimate().mean, &drone.at(now));
                        let mean = &navigator.estimate().mean;
                        let up = mean
                            .orientation
                            .inverse()
                            .act(&mean.position.normalize().map(|x| x as f32));
                        let turn = navigator
                            .estimate()
                            .covariance
                            .fixed_view::<3, 3>(0, 0)
                            .into_owned();
                        heading += off * off;
                        honest += off * off / f64::from(up.dot(&(turn * up)));
                        count += 1.0;
                    }
                }
            } else {
                assert!(aligner.add(&reading, 0.005));
                let aligned = fix.and_then(|fix| aligner.receive(&fix, 0.0));
                navigator =
                    aligned.map(|start| Navigator::new(quiet(), start.state, &start.uncertainty));
            }
        }
    }
    let (heading, honest) = (f64::sqrt(heading / count).to_degrees(), honest / count);
    println!("{heading}° {honest}");
    assert!(
        heading < 0.6 && (0.5..1.5).contains(&honest),
        "{heading} {honest}"
    );
}

#[test]
fn it_does_not_find_what_nothing_shows() {
    // Hovering, and speeding up steadily.
    let steady = |_: &mut Rng| {
        // A quarter of a very slow wave is almost the same push all the time.
        let nothing = (0.0, 1.0, 0.0);
        Drone {
            level: PLACE.level(),
            origin: PLACE.to_ecef(),
            waves: [
                [(20_000.0, 0.01, FRAC_PI_2), nothing, nothing],
                [nothing; 3],
                [nothing; 3],
            ],
            heading: [nothing; 2],
            rocks: (0.0, 0.0),
        }
    };
    for drone in [Drone::hovering as fn(&mut Rng) -> Drone, steady] {
        for seed in 1..=10 {
            let mut rng = Rng(seed * 7919);
            let drone = drone(&mut rng);
            let chip = Chip::new(&mut rng, 0.000_5);
            let mut aligner = Aligner::<f32>::new(quiet(), SensorErrors::none(), chip.known);
            for i in 1..=200 * 20_u32 {
                let now = f64::from(i) * 0.005;
                aligner.add(
                    &chip.reads(&drone.felt(now - 0.005, now), 0.005, &mut rng),
                    0.005,
                );
                if i % 40 == 0 {
                    let fix = receive(&drone, now, &Vector3::zeros(), &mut rng);
                    assert_eq!(aligner.receive(&fix, 0.0), None, "{seed} {now}");
                }
            }
        }
    }
}

#[test]
fn alignment_ignores_what_makes_no_sense() {
    let mut rng = Rng(7);
    let drone = Drone::lively(&mut rng);
    let chip = Chip::new(&mut rng, 0.000_5);
    let run = |disturb: bool, rng: &mut Rng| {
        let mut aligner = Aligner::<f32>::new(quiet(), SensorErrors::none(), chip.known);
        let nan = Vector3::new(0.0, f32::NAN, 0.0);
        (1..=2000_u32).find_map(|i| {
            let now = f64::from(i) * 0.005;
            let reading = chip.reads(&drone.felt(now - 0.005, now), 0.005, rng);
            aligner.add(&reading, 0.005);
            let fix = (i % 40 == 0).then(|| receive(&drone, now, &Vector3::zeros(), rng));
            if disturb {
                assert!(!aligner.add(
                    &Imu {
                        gyro: nan,
                        ..reading
                    },
                    0.005
                ));
                assert!(!aligner.add(&reading, f32::NAN));
                assert!(!aligner.add(&reading, -1.0));
            }
            let fix = fix?;
            if disturb {
                assert_eq!(
                    aligner.receive(
                        &Fix {
                            velocity: nan,
                            ..fix
                        },
                        0.0
                    ),
                    None
                );
                assert_eq!(
                    aligner.receive(
                        &Fix {
                            velocity_sigma: Vector3::repeat(f32::INFINITY),
                            ..fix
                        },
                        0.0
                    ),
                    None
                );
                assert_eq!(aligner.receive(&fix, 5.0), None);
                assert_eq!(aligner.receive(&fix, f32::NAN), None);
            }
            let found = aligner.receive(&fix, 0.0);
            if disturb {
                // The same time once more.
                assert_eq!(aligner.receive(&fix, 0.0), None);
            }
            found
        })
    };
    let clean = run(false, &mut Rng(8)).unwrap();
    assert_eq!(run(true, &mut Rng(8)), Some(clean));
}

#[test]
fn on_the_ground_a_compass_does() {
    // The field in Arizona, to the east, to the north and upwards, in µT.
    let field = Vector3::new(8.0, 23.0, -40.0);
    let level = PLACE.level::<f64>();
    // An ordinary compass, and one that is so good that only the tilt counts.
    for (sigma, most) in [(0.05, 10.0), (0.002, 3.0)] {
        let (mut heading, mut tilt, mut largest) = (0.0, 0.0, 0.0_f64);
        let runs = 60_u32;
        for seed in 1..=runs {
            let mut rng = Rng(u64::from(seed) * 7919);
            let chip = Chip::new(&mut rng, 0.02);
            // On a slope, looking anywhere.
            let turned = Rotation::exp(&(Vector3::z() * (TAU * rng.uniform())))
                * Rotation::exp(&Vector3::new(0.15 * rng.normal(), 0.15 * rng.normal(), 0.0));
            let orientation = level * turned;
            let truth = Moment {
                position: PLACE.to_ecef(),
                velocity: Vector3::zeros(),
                orientation,
                felt: Vector3::zeros(),
            };
            let felt = Imu {
                gyro: orientation.inverse().act(&(Vector3::z() * EARTH_RATE)),
                accel: orientation.inverse().act(&-gravity(&truth.position)),
            };
            let mut filter = AttitudeFilter::<f32>::new(attitude::Noise::default());
            let mut attitude = None;
            for _ in 0..200 * 10 {
                attitude =
                    filter.step(&chip.reads(&felt, 0.005, &mut rng), Elapsed::seconds(0.005));
            }
            let seen = turned.inverse().act(&field.normalize())
                + Vector3::from_fn(|_, _| rng.normal() * sigma);
            let compass = Compass {
                seen: (seen * 48.0).map(|x| x as f32),
                field: field.map(|x| x as f32),
                sigma: sigma as f32,
            };
            let aligned = Aligned::on_ground(&PLACE, 3.0, &attitude.unwrap(), &compass).unwrap();
            let off = wrong_turn(&aligned.state, &truth);
            let claimed = aligned.uncertainty;
            heading += (off.0 / f64::from(claimed.heading)).powi(2) / f64::from(runs);
            tilt += (off.1 / f64::from(claimed.tilt)).powi(2) / f64::from(2 * runs);
            largest = largest.max(f64::from(claimed.heading).to_degrees());
            let bias = wide(&aligned.state.sensor.gyro_offset) - chip.errors.gyro_offset;
            assert!(
                bias.amax() < 5.0 * f64::from(claimed.gyro_offset),
                "{bias} {}",
                claimed.gyro_offset
            );
            // Nothing to go by at the magnetic poles, or without numbers.
            for (seen, field) in [
                (compass.seen, Vector3::z()),
                (Vector3::zeros(), compass.field),
                (Vector3::repeat(f32::NAN), compass.field),
            ] {
                let compass = Compass {
                    seen,
                    field,
                    ..compass
                };
                assert_eq!(
                    Aligned::on_ground(&PLACE, 3.0, &attitude.unwrap(), &compass),
                    None
                );
            }
        }
        println!("{heading} {tilt} {largest}°");
        assert!(
            (0.5..1.6).contains(&heading) && (0.4..1.6).contains(&tilt),
            "{heading} {tilt}"
        );
        assert!(largest < most);
    }
}

/// A drone with a cheap sensor and a receiver, whose navigator has to find out the noise. `seconds` later, it tells what it knows, and what is true.
fn learn<const N: usize>(
    seed: u64,
    seconds: u32,
    start: impl Fn(LearningNavigator<f32, N>) -> LearningNavigator<f32, N>,
    claims: f32,
) -> (LearningNavigator<f32, N>, Moment) {
    let mut rng = Rng(seed * 32_452_843);
    let drone = Drone::lively(&mut rng);
    let chip = Chip::new(&mut rng, 0.01);
    let truth = drone.at(0.0);
    let turn = Rotation::exp(&(Vector3::from_fn(|_, _| rng.normal()) * 0.03));
    let begin = NavigationState {
        position: truth.position,
        velocity: truth.velocity.map(|x| x as f32),
        orientation: Rotation::exp(&(truth.orientation * turn).log().map(|x| x as f32)),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = start(LearningNavigator::new(begin, &chip.known));
    for i in 1..=seconds * 200 {
        let now = f64::from(i) * 0.005;
        let reading = chip.reads(&drone.felt(now - 0.005, now), 0.005, &mut rng);
        navigator.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 40 == 0 {
            let mut fix = receive(&drone, now, &Vector3::zeros(), &mut rng);
            fix.position_sigma *= claims;
            fix.velocity_sigma *= claims;
            assert!(navigator.receive(&fix, 0.0).unwrap().accepted);
        }
    }
    (navigator, drone.at(f64::from(seconds)))
}

#[test]
fn it_learns_how_noisy_its_sensors_are() {
    // The first guess for the sensor is 100 and 300 times too much, and the receiver claims to be ten times better or worse than it is.
    for claims in [0.1, 1.0, 10.0] {
        let mut logs = [0.0; 6];
        for seed in 1..=6 {
            let (navigator, _) = learn::<27>(seed, 90, |new| new, claims);
            let noise = navigator.noise();
            let receiver = |source| navigator.scale(source) * claims;
            let found = [
                f64::from(noise.gyro) / USUAL.noise.gyro,
                f64::from(noise.accel) / USUAL.noise.accel,
                f64::from(receiver(source::POSITION_ACROSS)),
                f64::from(receiver(source::POSITION_UPWARDS)),
                f64::from(receiver(source::VELOCITY_ACROSS)),
                f64::from(receiver(source::VELOCITY_UPWARDS)),
            ];
            println!("{claims} {found:.2?}");
            for (sum, found) in logs.iter_mut().zip(found) {
                *sum += found.ln().powi(2) / 6.0;
            }
        }
        // The receiver to 20 %. The sensor is much better than it, so its own noise hardly shows.
        assert!(logs[2..].iter().all(|log| log.sqrt() < 0.2), "{logs:?}");
        assert!(logs[..2].iter().all(|log| log.sqrt() < 1.2), "{logs:?}");
    }
}

#[test]
fn a_navigator_that_learns_is_honest() {
    let mut ratios = Vector3::<f64>::zeros();
    let mut off = 0.0;
    let count = 16;
    for seed in 1..=count {
        let (navigator, truth) = learn::<27>(100 + seed, 60, |new| new, 1.0);
        let known = navigator.estimate();
        let orientation = Rotation::exp(&wide(&known.mean.orientation.log()));
        let turn: Vector3<f64> = (orientation.inverse() * truth.orientation).log();
        let velocity = truth.velocity - wide(&known.mean.velocity);
        let position = truth.position - known.mean.position;
        let covariance = known.covariance.map(f64::from);
        for (i, error) in [turn, velocity, position].iter().enumerate() {
            let block = covariance.fixed_view::<3, 3>(3 * i, 3 * i).into_owned();
            let fit = block.cholesky().unwrap().solve(error);
            ratios[i] += fit.dot(error) / (3.0 * count as f64);
        }
        off += position.norm_squared() / count as f64;
    }
    println!("{ratios} {}", off.sqrt());
    // It starts far too careful, and gives that up slowly.
    assert!(
        ratios.iter().all(|ratio| (0.15..1.8).contains(ratio)),
        "{ratios}"
    );
    // The receiver alone is off by 3.7 m.
    assert!(off.sqrt() < 1.2, "{off}");
}

#[test]
fn what_a_receiver_hides_counts_as_uncertain() {
    // It claims ten times more than what shows from fix to fix. So the rest may be there all the time.
    let (navigator, _) = learn::<15>(3, 60, |new| new, 10.0);
    let all = navigator.covariance();
    let to_map = PLACE.level::<f32>().inverse().matrix();
    let position = to_map * all.fixed_view::<3, 3>(6, 6) * to_map.transpose();
    let sigma = position.map_diagonal(f32::sqrt);
    let expected = Vector3::new(FIX[0], FIX[0], FIX[1]).map(|x| x as f32 * 10.0);
    assert!(
        (sigma.component_div(&expected) - Vector3::repeat(1.0)).norm() < 0.05,
        "{sigma}"
    );
    // The filter itself does not know about that.
    let known = &navigator.estimate().covariance;
    assert!(known[(6, 6)].sqrt() < 1.5);
    let velocity = (all - known.fixed_view::<9, 9>(0, 0))
        .fixed_view::<6, 6>(0, 0)
        .norm();
    assert!(velocity < 1e-9);
}

#[test]
fn a_learning_navigator_goes_on_from_a_saved_state() {
    let (mut first, _) = learn::<15>(8, 5, |new| new.with_gate(5.0), 1.0);
    let state = first.state();
    let start = first.estimate().mean;
    let mut second =
        LearningNavigator::<f32, 15>::new(start, &Uncertainty::default()).with_gate(5.0);
    second.restore(state);
    let reading = Imu {
        gyro: Vector3::new(0.1, 0.2, -0.3),
        accel: Vector3::new(0.5, 0.3, 9.9),
    };
    let fix = Fix::new(start.position, start.velocity, 1.0, 2.0, 0.1);
    for i in 0..200 {
        let steps = [&mut first, &mut second].map(|navigator| {
            let now = navigator.step(&reading, Elapsed::seconds(0.005));
            if i % 40 == 39 {
                navigator.receive(&fix, 0.05);
            }
            now
        });
        assert_eq!(steps[0], steps[1]);
    }
    assert_eq!(first.state(), second.state());
    assert_eq!(first.noise(), second.noise());
}

#[test]
fn it_learns_about_a_sensor_of_your_own() {
    // A compass that is off by 0.1 rad and not by 0.01, on a drone that stands still.
    let mut rng = Rng(4711);
    let start = NavigationState::<f32> {
        position: PLACE.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: PLACE.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator =
        LearningNavigator::<f32, 15, 9>::new(start, &Uncertainty::default()).with_noise(quiet());
    let reading = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 9.79),
    };
    let north = PLACE.level::<f32>().act(&Vector3::y());
    for i in 0..12_000 {
        navigator.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 40 == 39 {
            let off = Vector3::from_fn(|_, _| 0.1 * rng.normal() as f32);
            navigator.see(&(Vector3::y() + off), &north, 0.01, source::OWN);
            let fix = Fix::new(start.position, start.velocity, 1.5, 3.0, 0.1);
            navigator.receive(&fix, 0.0);
        }
    }
    let scale = navigator.scale(source::OWN);
    assert!((8.0..12.0).contains(&scale), "{scale}");
}

#[test]
fn a_learning_navigator_ignores_what_makes_no_sense() {
    let (mut navigator, truth) = learn::<15>(5, 3, |new| new, 1.0);
    let before = navigator.state();
    let nan = Imu {
        gyro: Vector3::new(f32::NAN, 0.0, 0.0),
        accel: Vector3::zeros(),
    };
    assert!(navigator.step(&nan, Elapsed::seconds(0.005)).is_none());
    let good = Fix::new(truth.position, Vector3::zeros(), 1.0, 1.0, 0.1);
    let mut bad = good;
    bad.position.x = f64::NAN;
    assert!(navigator.receive(&bad, 0.0).is_none());
    assert!(navigator.receive(&good, 100.0).is_none());
    assert!(navigator.receive(&good, -1.0).is_none());
    assert_eq!(navigator.state(), before);
}

#[test]
fn a_site_is_a_flat_piece_of_the_earth() {
    let site = Site::new(&PLACE);
    // A bit to the north and to the east, and higher. The radii of the curves of the ellipsoid there are from the usual formulas.
    let (e2, radius) = (6.694_379_990_14e-3, 6_378_137.0);
    let w2 = 1.0 - e2 * PLACE.latitude.sin().powi(2);
    let across = radius / w2.sqrt() + PLACE.height;
    let along = radius * (1.0 - e2) / w2.powf(1.5) + PLACE.height;
    let there = Geodetic {
        latitude: PLACE.latitude + 50.0 / along,
        longitude: PLACE.longitude + 30.0 / (across * PLACE.latitude.cos()),
        height: PLACE.height + 12.0,
    };
    let turned = Rotation::exp(&Vector3::new(0.2, -0.1, 0.7));
    let level = PLACE.level::<f64>();
    let rate = Vector3::new(0.1, 0.2, 0.3);
    let motion = site.locate(&Whereabouts {
        position: there.to_ecef(),
        velocity: level.act(&Vector3::new(1.0, 2.0, 3.0)),
        orientation: level * turned,
        rate,
    });
    let off = motion.pose.position - Vector3::new(30.0, 50.0, 12.0);
    assert!(off.norm() < 1e-3, "{off}");
    assert!((motion.velocity - Vector3::new(1.0, 2.0, 3.0)).norm() < 1e-9);
    assert!(motion.pose.rotation.minus(&turned).norm() < 1e-9);
    assert_eq!(motion.rate, rate);
    let back = site.to_ecef(&motion.pose.position) - there.to_ecef();
    assert!(back.norm() < 1e-6);
}

/// A drone that is held back by the air and leans as it has to for that, in a wind that never changes. For 60 s with satellites, and 30 s without. It believes that there is no wind, and that its
/// resistance is 0.35 per second. How far off it is in the end, and what it thinks about the air. `feel` also gets how high it really is.
fn blown<const N: usize, const S: usize>(
    seed: u64,
    drag: f64,
    wind: [f64; 3],
    mut feel: impl FnMut(&mut LearningNavigator<f32, N, S>, f64),
) -> (Vector3<f64>, Air<f32>, f32) {
    let mut rng = Rng(seed * 15_485_863);
    let chip = Chip::new(&mut rng, 0.01);
    let level = PLACE.level::<f64>();
    let origin = PLACE.to_ecef();
    let fall = level.inverse().act(&gravity(&origin));
    // It goes around in two loops of different size, on a map.
    let turning = [0.5, 0.31];
    let at = |t: f64| {
        let [a, b] = turning;
        let position = Vector3::new(
            14.0 * (a * t).sin(),
            18.0 * (b * t).sin(),
            3.0 * (0.2 * t).sin(),
        );
        let velocity = Vector3::new(
            14.0 * a * (a * t).cos(),
            18.0 * b * (b * t).cos(),
            0.6 * (0.2 * t).cos(),
        );
        let acceleration = Vector3::new(
            -14.0 * a * a * (a * t).sin(),
            -18.0 * b * b * (b * t).sin(),
            -0.12 * (0.2 * t).sin(),
        );
        // What it has to push: thrust along its z axis, and the air along the other two.
        let through = velocity - Vector3::from(wind);
        let force = acceleration - fall;
        let z = (force + through * drag).normalize();
        // Slowly turning around.
        let ahead = Vector3::new((0.1 * t).cos(), (0.1 * t).sin(), 0.0);
        let y = z.cross(&ahead).normalize();
        let turned = Matrix3::from_columns(&[y.cross(&z), y, z]);
        let turned = Rotation::from(UnitQuaternion::from_matrix(&turned));
        (position, velocity, turned, turned.inverse().act(&force))
    };
    let (position, velocity, turned, felt) = at(0.0);
    // The air pushes along x and y, and nothing else does.
    let through = turned.inverse().act(&(velocity - Vector3::from(wind)));
    assert!((felt.xy() + through.xy() * drag).norm() < 1e-9);
    let start = NavigationState {
        position: origin + level.act(&position),
        velocity: level.act(&velocity).map(|x| x as f32),
        orientation: Rotation::exp(&(level * turned).log().map(|x| x as f32)),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = LearningNavigator::<f32, N, S>::new(start, &chip.known);
    let dt = 0.005;
    for i in 1..=18_000 {
        let t = f64::from(i) * dt;
        let (_, _, before, _) = at(t - dt);
        let (_, _, _, felt) = at(t - 0.5 * dt);
        let (position, velocity, now, _) = at(t);
        let rate = (before.inverse() * now).log() / dt;
        let earth = now
            .inverse()
            .act(&level.inverse().act(&(Vector3::z() * EARTH_RATE)));
        let reading = Imu {
            gyro: rate + earth,
            accel: felt,
        };
        let reading = chip.reads(&reading, dt, &mut rng);
        navigator.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 40 == 0 {
            if t < 60.0 {
                let mut off = |sigma: f64| Vector3::from_fn(|_, _| sigma * rng.normal());
                let position = origin + level.act(&(position + off(0.02)));
                let velocity = level.act(&(velocity + off(0.05))).map(|x| x as f32);
                navigator.receive(&Fix::new(position, velocity, 0.02, 0.02, 0.05), 0.0);
            }
            let height = Geodetic::from_ecef(&(origin + level.act(&position))).height;
            feel(&mut navigator, height);
        }
    }
    let known = navigator.estimate();
    let truth = origin + level.act(&at(90.0).0);
    let off = level.inverse().act(&(navigator.now().position - truth));
    (off, known.mean.air, known.sigma(N - 3))
}

#[test]
fn it_learns_the_wind_and_its_resistance_from_flying() {
    for (seed, drag, wind) in [
        (1, 0.5, [4.0, -3.0, 0.0]),
        (2, 0.25, [-6.0, 1.0, 0.0]),
        (3, 0.4, [0.0; 3]),
    ] {
        let (_, air, _) = blown::<18, 8>(seed, drag, wind, |navigator, _| {
            assert!(navigator.feel_air().is_some_and(|verdict| verdict.accepted));
        });
        let off = [air.wind.x - wind[0] as f32, air.wind.y - wind[1] as f32];
        assert!(off[0].hypot(off[1]) < 1.0, "{wind:?} {air:?}");
        assert!(
            (air.drag / drag as f32 - 1.0).abs() < 0.15,
            "{drag} {air:?}"
        );
    }
}

#[test]
fn the_air_holds_the_drift_without_satellites() {
    let mut squares = [0.0; 2];
    for seed in 1..=8 {
        let wind = [5.0, -3.0, 0.0];
        let (with, _, _) = blown::<18, 8>(seed, 0.4, wind, |navigator, _| {
            navigator.feel_air();
        });
        let (without, _, _) = blown::<18, 8>(seed, 0.4, wind, |_, _| {});
        squares[0] += with.xy().norm_squared() / 8.0;
        squares[1] += without.xy().norm_squared() / 8.0;
    }
    let [with, without] = squares.map(f64::sqrt);
    println!("{with} {without}");
    assert!(with < 15.0 && with < 0.5 * without, "{with} {without}");
}

#[test]
fn air_that_was_not_felt_for_long_does_not_count() {
    let mut calls = 0;
    blown::<18, 8>(4, 0.4, [0.0; 3], |navigator, _| {
        calls += 1;
        // After 0.2 s, at once, and after more than a second.
        match calls {
            1 => assert!(navigator.feel_air().is_some() && navigator.feel_air().is_none()),
            10 => assert!(navigator.feel_air().is_none()),
            11 => assert!(navigator.feel_air().is_some()),
            _ => {}
        }
    });
}

#[test]
fn air_that_rises_is_not_taken_for_wind() {
    // It leans while it flies curves, so rising air pushes it along its x and y axes as well.
    for seed in 5..=7 {
        let (_, air, _) = blown::<18, 8>(seed, 0.4, [2.0, 1.0, 5.0], |navigator, _| {
            navigator.feel_air();
        });
        let off = (air.wind.x - 2.0).hypot(air.wind.y - 1.0);
        println!("rising {off} {}", air.drag);
        assert!(off < 1.0 && (air.drag - 0.4).abs() < 0.06, "{air:?}");
    }
}

/// The pressure at this height in m on a standard day, in Pa. From the definition of the standard atmosphere: 288.15 K and 101 325 Pa at the sea, and 6.5 K less for each km.
fn standard_pressure(height: f64) -> f64 {
    101_325.0 * (1.0 - 0.0065 * height / 288.15).powf(9.806_65 * 0.028_964_4 / (8.314_32 * 0.0065))
}

#[test]
fn pressure_and_height_belong_together() {
    // From the table of the standard atmosphere.
    for (height, pascals) in [
        (-200.0, 103_751.0),
        (0.0, 101_325.0),
        (1000.0, 89_874.6),
        (4000.0, 61_640.2),
    ] {
        assert!(
            (standard_pressure(height) - pascals).abs() < 5.0,
            "{height}"
        );
        assert!((pressure_height(pascals) - height).abs() < 0.5, "{height}");
        // An f32 is enough for centimeters.
        let exact = pressure_height(standard_pressure(height));
        assert!((exact - height).abs() < 0.05);
        let short = pressure_height(standard_pressure(height) as f32);
        assert!((f64::from(short) - exact).abs() < 0.02);
    }
}

#[test]
fn a_barometer_holds_the_height_without_satellites() {
    let mut squares = [0.0; 2];
    for seed in 1..=6 {
        // The weather makes 120 m, and nobody knows that.
        let mut rng = Rng(seed * 7919);
        let (with, _, _) = blown::<19, 10>(seed, 0.4, [2.0, 0.0, 0.0], |navigator, height| {
            let told = height + 120.0 + 0.3 * rng.normal();
            let pascals = standard_pressure(told) as f32;
            assert!(navigator.feel_pressure(pascals).is_some());
            navigator.feel_air();
        });
        let (without, _, _) = blown::<18, 8>(seed, 0.4, [2.0, 0.0, 0.0], |navigator, _| {
            navigator.feel_air();
        });
        squares[0] += with.z.powi(2) / 6.0;
        squares[1] += without.z.powi(2) / 6.0;
    }
    let [with, without] = squares.map(f64::sqrt);
    println!("height {with} {without}");
    assert!(with < 0.6 && without > 5.0 * with, "{with} {without}");
}

/// Lies on a table, with an accelerometer that is off by 0.05 m/s² upwards. Its receiver works for 30 s, and then not for another 30 s. How far its height is off then, and what it believes about its barometer, which
/// reads 50 times per second and is 35 m too high.
fn on_a_table<const N: usize>(
    mut feel: impl FnMut(&mut Navigator<f64, N>, f64) -> Option<skeg::kalman::Verdict<f64>>,
) -> (f64, f64) {
    let start = NavigationState {
        position: PLACE.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: PLACE.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = Navigator::<f64, N>::new(Noise::default(), start, &Uncertainty::default());
    let up = -gravity::<f64>(&start.position).norm();
    let reading = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 0.05 - up),
    };
    let mut used = 0;
    for i in 1..=12_000 {
        navigator.step(&reading, Elapsed::seconds(0.005)).unwrap();
        if i % 40 == 0 && i <= 6000 {
            let fix = Fix::new(start.position, Vector3::zeros(), 0.5, 0.5, 0.1);
            navigator.receive(&fix, 0.0).unwrap();
        }
        if i % 4 == 0 {
            used +=
                usize::from(feel(&mut navigator, standard_pressure(PLACE.height + 35.0)).is_some());
        }
    }
    // Five times per second, no matter how fast it reads.
    assert!(used == 0 || (299..=301).contains(&used), "{used}");
    let height = Geodetic::from_ecef(&navigator.now().position).height;
    (
        height - PLACE.height,
        navigator.estimate().mean.barometer.offset,
    )
}

#[test]
fn it_finds_the_offset_of_its_barometer() {
    let (height, offset) = on_a_table::<16>(Navigator::feel_pressure);
    assert!(
        height.abs() < 0.3 && (offset - 35.0).abs() < 0.3,
        "{height} {offset}"
    );
    let (alone, _) = on_a_table::<15>(|_, _| None);
    assert!(alone.abs() > 3.0 * height.abs(), "{alone} {height}");
}

#[test]
fn a_pressure_that_makes_no_sense_changes_nothing() {
    on_a_table::<16>(|navigator, _| {
        let before = navigator.state();
        for pascals in [f64::NAN, f64::INFINITY, -1.0, 0.0, 1013.25, 200_000.0] {
            assert!(navigator.feel_pressure(pascals).is_none());
        }
        assert_eq!(navigator.state(), before);
        None
    });
}

#[test]
fn a_fix_between_readings_of_a_barometer_does_not_confuse_it() {
    // It believes to be 20 m lower than it is, until a fix tells better. Half of the readings came before that.
    let truth = PLACE.to_ecef();
    let low = Geodetic {
        height: PLACE.height - 20.0,
        ..PLACE
    };
    let start = NavigationState {
        position: low.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: PLACE.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let uncertainty = Uncertainty {
        position: 50.0,
        ..Uncertainty::default()
    };
    let mut navigator = Navigator::<f64, 16>::new(Noise::default(), start, &uncertainty);
    let reading = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, gravity::<f64>(&truth).norm()),
    };
    let pascals = standard_pressure(PLACE.height + 35.0);
    for i in 1..=10 {
        navigator.step(&reading, Elapsed::seconds(0.02)).unwrap();
        if i == 6 {
            let fix = Fix::new(truth, Vector3::zeros(), 0.02, 0.02, 0.05);
            navigator.receive(&fix, 0.0).unwrap();
        }
        assert_eq!(navigator.feel_pressure(pascals).is_some(), i == 10);
    }
    let offset = navigator.estimate().mean.barometer.offset;
    assert!((offset - 35.0).abs() < 0.5, "{offset}");
}

#[test]
fn a_barometer_only_teaches_about_itself() {
    let mut own = [0.0; 2];
    let mut wild = 0.0;
    let mut rng = Rng(99);
    blown::<19, 10>(8, 0.4, [0.0; 3], |navigator, height| {
        // Errors that last for some readings.
        wild = 0.8 * wild + rng.normal();
        let before: [f32; 10] = core::array::from_fn(|source| navigator.scale(source));
        let pascals = standard_pressure(height + wild) as f32;
        navigator.feel_pressure(pascals).unwrap();
        for (source, scale) in before.into_iter().enumerate() {
            let change = f64::from((navigator.scale(source) - scale).abs());
            if source < source::OWN {
                assert!(change < 1e-9, "{source}");
            } else {
                own[source - source::OWN] += change;
            }
        }
    });
    assert!(own.iter().all(|sum| *sum > 0.1), "{own:?}");
}

#[test]
fn old_readings_of_a_barometer_do_not_count() {
    // It climbs with 2 m/s. The first reading was wrong by 100 m, and then the barometer said nothing for 3 s.
    let start = NavigationState {
        position: PLACE.to_ecef(),
        velocity: PLACE.level::<f64>().act(&(Vector3::z() * 2.0)),
        orientation: PLACE.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = Navigator::<f64, 16>::new(Noise::default(), start, &Uncertainty::default());
    let reading = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, gravity::<f64>(&start.position).norm()),
    };
    for i in 1..=160 {
        navigator.step(&reading, Elapsed::seconds(0.02)).unwrap();
        let height = PLACE.height + 2.0 * 0.02 * f64::from(i);
        if i == 5 {
            assert!(
                navigator
                    .feel_pressure(standard_pressure(height + 135.0))
                    .is_none()
            );
        }
        if i == 160 {
            assert!(
                navigator
                    .feel_pressure(standard_pressure(height + 35.0))
                    .is_some()
            );
        }
    }
    let offset = navigator.estimate().mean.barometer.offset;
    assert!((offset - 35.0).abs() < 0.3, "{offset}");
}
