//! What a real robot does to the attitude filter: vibration, bends, a gyroscope that gets warm, missing readings, and
//! lying around in any position in single precision.

mod common;

use std::f64::consts::TAU;

use common::Rng;
use skeg::{
    Controller, Elapsed,
    real::{Real, real},
};
use trimline::{
    Rotation,
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::{GRAVITY, Imu},
    nalgebra::Vector3,
};

/// A device with a cheap motion sensor, and what the filter makes of it.
struct Device<T: Real> {
    filter: AttitudeFilter<T>,
    /// From the device to the room.
    turned: Rotation<f64>,
    offset: Vector3<f64>,
    rate: f64,
    seconds: f64,
    rng: Rng,
}

/// What it did in some time: the largest error of the tilt in degrees, and the root of the mean square.
#[derive(Default)]
struct Ride {
    worst: f64,
    squares: f64,
    readings: u32,
}

impl Ride {
    fn typical(&self) -> f64 {
        (self.squares / f64::from(self.readings)).sqrt()
    }
}

const NOTHING: fn(f64) -> Vector3<f64> = |_| Vector3::new(0.0, 0.0, 0.0);

impl<T: Real> Device<T> {
    /// `rate` readings come per second.
    fn new(seed: u64, rate: f64, turned: Rotation<f64>) -> Self {
        Self {
            filter: AttitudeFilter::new(Noise::default()),
            turned,
            offset: Vector3::zeros(),
            rate,
            seconds: 0.0,
            rng: Rng((seed * 0x9E37_79B9) | 1),
        }
    }

    /// It turns with `turn` about its own axes, in rad/s, and `push` acts along those of the room, in m/s². Both depend
    /// on the time in seconds since the start of the device.
    fn go(
        &mut self,
        seconds: f64,
        turn: impl Fn(f64) -> Vector3<f64>,
        push: impl Fn(f64) -> Vector3<f64>,
    ) -> (Ride, Attitude<T>) {
        let dt = 1.0 / self.rate;
        let mut ride = Ride::default();
        let mut last = None;
        for _ in 0..(seconds * self.rate).round() as u32 {
            let middle = self.seconds + dt / 2.0;
            self.turned = self.turned * Rotation::exp(&(turn(middle) * dt));
            self.seconds += dt;
            let mut noise =
                |density: f64| Vector3::from_fn(|_, _| self.rng.normal() * density / dt.sqrt());
            let gyro = turn(self.seconds) + self.offset + noise(1.5e-4);
            let felt = push(self.seconds) + Vector3::z() * GRAVITY;
            let accel = self.turned.inverse().act(&felt) + noise(1.5e-3);
            let reading = Imu {
                gyro: gyro.map(real::<T>),
                accel: accel.map(real::<T>),
            };
            let seen = self
                .filter
                .step(&reading, Elapsed::seconds(real(dt)))
                .unwrap();
            let up = self.turned.inverse().act(&Vector3::z());
            let off = seen.up().map(wide).angle(&up).to_degrees();
            assert!(off.is_finite() && wide(seen.tilt_sigma()) > 0.0);
            ride.worst = ride.worst.max(off);
            ride.squares += off * off;
            ride.readings += 1;
            last = Some(seen);
        }
        (ride, last.unwrap())
    }

    fn rest(&mut self, seconds: f64) -> (Ride, Attitude<T>) {
        self.go(seconds, NOTHING, NOTHING)
    }
}

fn wide<T: Real>(x: T) -> f64 {
    x.to_subset().unwrap_or(f64::NAN)
}

/// In degrees per second.
fn offset<T: Real>(seen: &Attitude<T>) -> Vector3<f64> {
    seen.bias.map(wide).map(f64::to_degrees)
}

#[test]
fn it_can_lie_in_any_position_in_single_precision() {
    // Nothing shows the yaw, so it becomes very uncertain. At a tilt, that is in the same numbers as the rest.
    for rate in [50.0, 200.0, 1000.0] {
        for seed in 1..=8 {
            let mut rng = Rng(seed * 77 + 1);
            let mut random = |size: f64| Vector3::from_fn(|_, _| rng.normal() * size);
            let turned = Rotation::exp(&random(1.5));
            let mut device = Device::<f32>::new(seed, rate, turned);
            device.offset = random(0.02);
            device.rest(5.0);
            let (ride, _) = device.rest(150.0);
            assert!(ride.worst < 0.1, "{} at {rate}/s", ride.worst);
        }
    }
}

#[test]
fn a_bend_is_not_an_offset() {
    // A car that stood for a minute, and then drives around a long bend.
    for (rate, push) in [(0.2, 2.0), (0.1, 1.0)] {
        let mut device = Device::<f64>::new(1, 200.0, Rotation::identity());
        device.rest(60.0);
        let inwards = |t: f64| {
            let turned = rate * (t - 60.0);
            Vector3::new(-turned.sin(), turned.cos(), 0.0) * push
        };
        let (ride, seen) = device.go(20.0, |_| Vector3::z() * rate, inwards);
        assert!(offset(&seen).norm() < 0.5, "{}", offset(&seen));
        // It cannot feel what is up in there, as the docs say. But it is no worse than the push itself.
        assert!(ride.worst < 1.05 * (push / GRAVITY).atan().to_degrees());
        // And that ends soon after the bend.
        device.rest(20.0);
        let (ride, _) = device.rest(60.0);
        assert!(ride.worst < 0.3, "{}", ride.worst);
    }
}

#[test]
fn vibration_cancels_out() {
    for (strength, typical, worst) in [(2.0, 0.05, 0.2), (5.0, 0.1, 0.3), (10.0, 1.0, 4.0)] {
        for seed in 1..=5 {
            let mut rng = Rng(seed * 991 + 1);
            // Motors, each at its own speed.
            let tempo = Vector3::from_fn(|_, _| 100.0 + 8.0 * rng.normal());
            let phase = Vector3::from_fn(|_, _| 3.0 * rng.normal());
            let shake = |t: f64| (tempo * TAU * t + phase).map(|x| strength * x.sin());
            let mut device = Device::<f64>::new(seed, 500.0, Rotation::identity());
            device.go(5.0, NOTHING, shake);
            let (ride, _) = device.go(60.0, NOTHING, shake);
            let all = (ride.typical(), ride.worst);
            assert!(all.0 < typical && all.1 < worst, "{all:?} at {strength}");
        }
    }
}

#[test]
fn it_learns_the_offset_next_to_a_running_engine() {
    let mut device = Device::<f64>::new(3, 200.0, Rotation::identity());
    device.offset = Vector3::new(0.02, 0.01, -0.02);
    let idle = |t: f64| Vector3::new(1.0, 0.7, 1.0) * (0.4 * (TAU * 25.0 * t).sin());
    let (_, seen) = device.go(30.0, NOTHING, idle);
    let off = seen.bias - device.offset;
    assert!(off.norm() < 0.002, "{off}");
}

#[test]
fn an_offset_that_has_changed_is_learned_again() {
    let mut device = Device::<f64>::new(3, 200.0, Rotation::identity());
    device.rest(10.0);
    let wave = |t: f64| Vector3::new((1.1 * t).sin(), (1.7 * t).cos(), (0.6 * t).sin()) * 0.8;
    // It gets warm while it moves, by 4 degrees per second in 5 minutes.
    for _ in 0..100 {
        device.offset.x += 4_f64.to_radians() / 100.0;
        device.go(3.0, wave, NOTHING);
    }
    // The docs say a minute.
    device.rest(65.0);
    let (ride, seen) = device.rest(20.0);
    let off = seen.bias - device.offset;
    assert!(
        ride.worst < 0.2 && off.norm() < 0.002,
        "{} {off}",
        ride.worst
    );
}

#[test]
fn a_short_gap_does_not_make_it_believe_a_single_reading() {
    let mut device = Device::<f64>::new(3, 200.0, Rotation::identity());
    device.rest(60.0);
    // Somebody pushes at that very moment, so that it seems to be tilted by 17 degrees.
    let pushed = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(3.0, 0.0, GRAVITY),
    };
    let mut before = 0.0;
    for gap in [0.05, 0.1, 0.19, 0.21, 0.3, 0.5] {
        let mut filter = device.filter;
        let seen = filter.step(&pushed, Elapsed::seconds(gap)).unwrap();
        let off = seen.up().angle(&Vector3::z()).to_degrees();
        // Longer gaps make it less certain, but not at once.
        assert!(
            off >= before - 0.1 && off < before + 6.0,
            "{off} after {gap} s"
        );
        assert!(off < 4.0 * seen.tilt_sigma().to_degrees());
        assert!(seen.yaw_sigma().to_degrees() < 20.0);
        before = off;
    }
    assert!(before < 10.0);
}
