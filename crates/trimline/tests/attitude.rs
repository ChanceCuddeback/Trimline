//! The attitude filter, and filters made of its parts, against simulated boards whose true orientation is known.

mod common;

use common::Rng;
use skeg::{
    Controller, Either, Elapsed,
    kalman::{Estimate, Kalman, Motion, SensorModel},
};
use trimline::{
    Manifold, Pair, Rotation,
    attitude::{Attitude, AttitudeFilter, Direction, Drifting, Gyroscope, Noise},
    imu::{GRAVITY, Imu},
    nalgebra::{Matrix3, Matrix6, Vector3, Vector6},
};

/// The rotation matrix for a turn by `angle.norm()` around `angle` (Rodrigues' formula). No quaternions
/// here, so that the tests cannot share a mistake with the filter.
fn rotation(angle: Vector3<f64>) -> Matrix3<f64> {
    let size = angle.norm();
    if size < 1e-12 {
        return Matrix3::identity();
    }
    let k = (angle / size).cross_matrix();
    Matrix3::identity() + k * size.sin() + k * k * (1.0 - size.cos())
}

/// The small turn that a rotation matrix describes.
fn small_angle(r: &Matrix3<f64>) -> Vector3<f64> {
    Vector3::new(
        r[(2, 1)] - r[(1, 2)],
        r[(0, 2)] - r[(2, 0)],
        r[(1, 0)] - r[(0, 1)],
    ) / 2.0
}

fn vector(rng: &mut Rng, sigma: f64) -> Vector3<f64> {
    Vector3::new(rng.normal(), rng.normal(), rng.normal()) * sigma
}

/// A board that turns, with sensors that are as noisy as the filter believes.
struct World {
    rng: Rng,
    /// From the board to the room.
    turned: Matrix3<f64>,
    bias: Vector3<f64>,
    noise: Noise<f64>,
    /// What pushes besides gravity. It lasts for 0.1 s and then changes, as the filter believes.
    jolt: Vector3<f64>,
    steps: u32,
}

/// 200 readings per second.
const DT: f64 = 0.005;

impl World {
    fn new(seed: u64, bias: f64) -> Self {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        Self {
            turned: Matrix3::identity(),
            bias: vector(&mut rng, bias),
            rng,
            noise: Noise {
                arm: 0.0,
                ..Noise::default()
            },
            jolt: Vector3::zeros(),
            steps: 0,
        }
    }

    /// The next reading, while the board turns with a constant `rate`.
    fn next(&mut self, rate: Vector3<f64>, pushed: bool) -> Imu<f64> {
        if self.steps > 0 {
            self.turned *= rotation(rate * DT);
        }
        if self.steps.is_multiple_of(20) {
            self.jolt = vector(&mut self.rng, if pushed { self.noise.accel } else { 0.05 });
        }
        self.steps += 1;
        self.bias += vector(&mut self.rng, self.noise.drift * DT.sqrt());
        let up = Vector3::new(0.0, 0.0, GRAVITY);
        Imu {
            gyro: rate + self.bias + vector(&mut self.rng, self.noise.gyro / DT.sqrt()),
            accel: self.turned.transpose() * up + self.jolt,
        }
    }

    /// The filter's error: angles around the board's axes, and the bias.
    fn error(&self, seen: &Attitude<f64>) -> Vector6<f64> {
        let seen_turned = seen.orientation.matrix();
        let angle = small_angle(&(seen_turned.transpose() * self.turned));
        let bias = self.bias - seen.bias;
        Vector6::new(angle.x, angle.y, angle.z, bias.x, bias.y, bias.z)
    }
}

#[test]
fn the_first_reading_says_where_up_is() {
    for up in [
        Vector3::z(),
        -Vector3::z(),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.3, -0.8, 0.2),
    ] {
        let reading = Imu {
            gyro: Vector3::zeros(),
            accel: up.normalize() * GRAVITY,
        };
        let mut filter = AttitudeFilter::new(Noise::default());
        let seen = filter.step(&reading, Elapsed::seconds(0.0)).unwrap();
        assert!((seen.up() - up.normalize()).norm() < 1e-12);
    }
}

/// The squared error, compared to what the filter claims, is 6 on average for 6 numbers.
#[test]
fn the_claimed_uncertainty_is_the_real_one() {
    let (mut sum, mut count) = (0.0, 0.0);
    for seed in 1..=150 {
        let mut world = World::new(seed, 0.03);
        let mut filter = AttitudeFilter::new(world.noise).with_bias(Vector3::zeros(), 0.03);
        for i in 0..2000 {
            let rate = if i < 400 {
                Vector3::zeros()
            } else {
                Vector3::new(0.4, -0.3, 0.2)
            };
            let reading = world.next(rate, i >= 400);
            let seen = filter.step(&reading, Elapsed::seconds(DT)).unwrap();
            if i % 400 == 399 {
                // The first reading defines the yaw, so nobody knows it better than that.
                let error = world.error(&seen);
                let solver = seen.covariance.cholesky();
                if let Some(solver) = solver {
                    sum += error.dot(&solver.solve(&error));
                    count += 6.0;
                }
            }
        }
    }
    let ratio = sum / count;
    assert!(count > 3_000.0);
    assert!((0.5..1.5).contains(&ratio), "{ratio}");
}

#[test]
fn it_learns_the_offset_while_it_lies_still() {
    let mut world = World::new(3, 0.0);
    world.bias = Vector3::new(0.03, -0.05, 0.02);
    let mut filter = AttitudeFilter::new(Noise::default());
    let mut seen = None;
    for _ in 0..4000 {
        let reading = world.next(Vector3::zeros(), false);
        seen = filter.step(&reading, Elapsed::seconds(DT));
    }
    let seen = seen.unwrap();
    let off = world.bias - seen.bias;
    assert!(off.norm() < 0.003, "{off}");
}

#[test]
fn what_nobody_can_see_gets_less_certain_as_the_noise_figures_say() {
    // Around the vertical axis, only the gyroscope says something. Its offset wanders, so after `t`
    // seconds, the variance of the offset has grown by `drift² t`, and that of the yaw by
    // `gyro² t + offset² t² + drift² t³ / 3`.
    let (gyro, drift, offset) = (0.002, 0.003, 0.001);
    let noise = Noise {
        gyro,
        drift,
        rest: f64::INFINITY,
        ..Noise::default()
    };
    let mut filter = AttitudeFilter::new(noise).with_bias(Vector3::zeros(), offset);
    let flat = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::z() * GRAVITY,
    };
    let mut seen = filter.step(&flat, Elapsed::seconds(0.0)).unwrap();
    for _ in 0..1000 {
        seen = filter.step(&flat, Elapsed::seconds(DT)).unwrap();
    }
    let t: f64 = 5.0;
    let bias = offset * offset + drift * drift * t;
    let yaw = gyro * gyro * t + offset * offset * t * t + drift * drift * t.powi(3) / 3.0;
    assert!((seen.covariance[(5, 5)] / bias - 1.0).abs() < 1e-9);
    assert!((seen.yaw_sigma().powi(2) / yaw - 1.0).abs() < 1e-3);
}

#[test]
fn single_precision_and_a_long_rest_give_the_same() {
    // Half a second of small steps, which do not add up exactly in `f32`, decides when it is still.
    let mut world = World::new(5, 0.02);
    let mut fine = AttitudeFilter::new(Noise::default());
    let mut rough = AttitudeFilter::<f32>::new(Noise::default());
    for i in 0..20_000 {
        let rate = Vector3::x() * if (i / 1000) % 2 == 1 { 0.5 } else { 0.0 };
        let reading = world.next(rate, false);
        let exact = fine.step(&reading, Elapsed::seconds(DT)).unwrap();
        let single = Imu {
            gyro: reading.gyro.cast::<f32>(),
            accel: reading.accel.cast(),
        };
        let seen = rough.step(&single, Elapsed::seconds(DT as f32)).unwrap();
        assert!((seen.up().cast::<f64>() - exact.up()).norm() < 1e-3, "{i}");
        let rest = |readings: u32, micros: u64| (readings, micros);
        let (a, b) = (fine.state().unwrap().rest, rough.state().unwrap().rest);
        assert_eq!(rest(a.readings, a.micros), rest(b.readings, b.micros));
    }
}

#[test]
fn after_a_gap_it_finds_up_again_and_admits_that_the_yaw_is_lost() {
    let mut world = World::new(7, 0.0);
    let mut filter = AttitudeFilter::new(Noise::default());
    for _ in 0..100 {
        filter.step(&world.next(Vector3::zeros(), false), Elapsed::seconds(DT));
    }
    let turned = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, GRAVITY, 0.0),
    };
    for unknown in [false, true] {
        let mut filter = filter;
        let seen = if unknown {
            filter.step_after_gap(&turned)
        } else {
            filter.step(&turned, Elapsed::seconds(1.1))
        }
        .unwrap();
        assert!((seen.up() - Vector3::y()).norm() < 1e-9);
        assert!(seen.yaw_sigma().to_degrees() > 100.0);
    }
}

#[test]
fn nonsense_changes_nothing() {
    let mut world = World::new(9, 0.0);
    let mut filter = AttitudeFilter::new(Noise::default());
    let good = world.next(Vector3::zeros(), false);
    let nan = Imu {
        gyro: Vector3::x() * f64::NAN,
        ..good
    };
    let falling = Imu {
        accel: Vector3::zeros(),
        ..good
    };
    // Up cannot be found from these.
    assert!(filter.step(&nan, Elapsed::seconds(0.0)).is_none());
    assert!(filter.step(&falling, Elapsed::seconds(0.0)).is_none());
    assert!(filter.state().is_none());

    filter.step(&good, Elapsed::seconds(0.0)).unwrap();
    let before = format!("{:?}", filter.state());
    assert!(filter.step(&nan, Elapsed::seconds(DT)).is_none());
    assert!(filter.step_after_gap(&nan).is_none());
    assert!(filter.step(&good, Elapsed::seconds(-DT)).is_none());
    assert!(filter.step(&good, Elapsed::seconds(f64::NAN)).is_none());
    assert_eq!(format!("{:?}", filter.state()), before);
    // Without gravity, the gyroscope is enough for a while.
    let seen = filter.step(&falling, Elapsed::seconds(DT)).unwrap();
    assert!(!seen.verdict.accepted);
}

#[test]
fn a_missing_acceleration_does_not_hide_that_it_moves() {
    let mut filter = AttitudeFilter::new(Noise::default());
    let still = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::z() * GRAVITY,
    };
    let time = Elapsed::seconds(0.005);
    let mut step = |reading: &Imu<f64>| {
        filter.step(reading, time).unwrap();
        filter.state().unwrap().rest
    };
    for _ in 0..1000 {
        step(&still);
    }
    assert!(step(&still).micros > 4_000_000);
    // One is left out of the average. If all are missing, nobody knows whether it is still.
    let accel = Vector3::new(f64::NAN, 0.0, GRAVITY);
    assert!(step(&Imu { accel, ..still }).micros > 4_000_000);
    for _ in 0..40 {
        step(&Imu { accel, ..still });
    }
    assert_eq!(step(&still).micros, 0);
    // Somebody moves it back and forth.
    for i in 0..1000 {
        let push = Vector3::x() * if (i / 100) % 2 == 0 { 1.0 } else { -1.0 };
        let accel = still.accel + push;
        let rest = step(&Imu { accel, ..still });
        assert!(rest.micros <= 700_000, "{}", rest.micros);
    }
}

#[test]
fn it_goes_on_from_a_saved_state_and_can_forget() {
    let mut world = World::new(11, 0.02);
    let mut one = AttitudeFilter::new(Noise::default());
    let rate = Vector3::new(0.2, 0.1, 0.0);
    for _ in 0..500 {
        one.step(&world.next(rate, true), Elapsed::seconds(DT));
    }
    let mut other = AttitudeFilter::new(Noise::default());
    other.restore(one.state());
    for _ in 0..500 {
        let reading = world.next(rate, true);
        let time = Elapsed::seconds(DT);
        assert_eq!(one.step(&reading, time), other.step(&reading, time));
    }
    other.reset();
    assert!(other.state().is_none());
}

/// 200 bodies that turn for 20 s, with a gyroscope and sensors that each see one of the `known` directions. Returns the
/// squared error compared to what the filter claims, and how far off the yaw is and claims to be, in rad.
fn from_parts<S>(sensors: S, value: impl Fn(u32, &Rotation<f64>, &mut Rng) -> S::Value) -> [f64; 3]
where
    S: SensorModel<f64, 6, Drifting<f64>> + Copy,
{
    let (runs, start_sigma, bias_sigma) = (200, 0.3, 0.02);
    let mut sums = [0.0; 3];
    for seed in 1..=runs {
        let mut rng = Rng((seed * 0x9E37_79B9) | 1);
        let start = Pair(
            Rotation::exp(&vector(&mut rng, 1.0)),
            vector(&mut rng, bias_sigma),
        );
        let mut truth: Drifting<f64> = Pair(
            start.0.plus(&vector(&mut rng, start_sigma)),
            start.1 + vector(&mut rng, bias_sigma),
        );
        let sigmas = Vector6::from_fn(|i, _| if i < 3 { start_sigma } else { bias_sigma });
        let covariance = Matrix6::from_diagonal(&sigmas.component_mul(&sigmas));
        let gyroscope = Gyroscope {
            rate: Vector3::zeros(),
            noise: 1e-3,
            drift: 1e-4,
        };
        let mut filter = Kalman::new(gyroscope, sensors, Estimate::new(start, covariance));
        let dt = 0.02;
        for i in 0..1000 {
            let t = f64::from(i) * dt;
            let rate = Vector3::new((1.3 * t).sin(), (0.7 * t).cos(), 0.3 * (0.5 * t).sin());
            truth.0 = truth.0.plus(&(rate * dt));
            truth.1 += vector(&mut rng, gyroscope.drift * dt.sqrt());
            filter.motion_mut().rate =
                rate + truth.1 + vector(&mut rng, gyroscope.noise / dt.sqrt());
            let seen = value(i, &truth.0, &mut rng);
            filter.step(&seen, Elapsed::seconds(dt)).unwrap();
        }
        let Estimate { mean, covariance } = *filter.estimate();
        let off: Vector6<f64> = truth.minus(&mean);
        let up = mean.0.inverse().act(&Vector3::z());
        let angles = covariance.fixed_view::<3, 3>(0, 0).into_owned();
        sums[0] += off.dot(&covariance.cholesky().unwrap().solve(&off));
        sums[1] += off.fixed_rows::<3>(0).dot(&up).powi(2);
        sums[2] += up.dot(&(angles * up));
    }
    let [error, yaw, claimed] = sums.map(|sum| sum / runs as f64);
    [error, yaw.sqrt(), claimed.sqrt()]
}

const UP: Direction<f64> = Direction {
    known: Vector3::new(0.0, 0.0, 1.0),
    sigma: 0.05,
};

/// Magnetic north. In much of Europe and North America, it points into the ground by about 60 degrees.
const NORTH: Direction<f64> = Direction {
    known: Vector3::new(0.5, 0.0, -0.866),
    sigma: 0.05,
};

fn see(direction: &Direction<f64>, turned: &Rotation<f64>, rng: &mut Rng) -> Vector3<f64> {
    turned.inverse().act(&direction.known) + vector(rng, direction.sigma)
}

#[test]
fn with_a_compass_it_knows_the_yaw() {
    let [error, yaw, claimed] = from_parts((UP, NORTH), |i, turned, rng| {
        if i % 2 == 0 {
            Either::First(see(&UP, turned, rng))
        } else {
            Either::Second(see(&NORTH, turned, rng))
        }
    });
    // Within four sigmas of what an honest filter gives for 6 numbers.
    assert!((error - 6.0).abs() < 1.0, "{error}");
    assert!(
        yaw < 0.02 && (yaw / claimed - 1.0).abs() < 0.2,
        "{yaw} {claimed}"
    );
}

#[test]
fn without_a_compass_it_does_not_believe_to_know_the_yaw() {
    let [error, yaw, claimed] = from_parts(UP, |_, turned, rng| see(&UP, turned, rng));
    assert!((error - 6.0).abs() < 1.0, "{error}");
    assert!(
        yaw > 0.25 && (yaw / claimed - 1.0).abs() < 0.2,
        "{yaw} {claimed}"
    );
}

#[test]
fn the_gyroscope_says_how_its_errors_grow() {
    let mut rng = Rng(77);
    for _ in 0..200 {
        // Up to some rad in one step, as after a gap.
        let state: Drifting<f64> =
            Pair(Rotation::exp(&vector(&mut rng, 1.0)), vector(&mut rng, 0.1));
        let gyroscope = Gyroscope {
            rate: vector(&mut rng, 1.0),
            noise: 0.0,
            drift: 0.0,
        };
        let step = gyroscope.step(&state, 0.7);
        let small = 1e-6;
        for column in 0..6 {
            let mut change = Vector6::zeros();
            change[column] = small;
            let after = |change: Vector6<f64>| gyroscope.step(&state.plus(&change), 0.7).state;
            let seen = after(change).minus(&after(-change)) / (2.0 * small);
            let claimed = step.transition.column(column).into_owned();
            assert!((seen - claimed).norm() < 1e-7, "{seen} {claimed}");
        }
    }
}

/// A filter that lies still for so many seconds, and what it read all that time.
fn rested(seconds: u32) -> (AttitudeFilter<f64>, Imu<f64>) {
    let mut filter = AttitudeFilter::new(Noise::default());
    let still = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::z() * GRAVITY,
    };
    for _ in 0..200 * seconds {
        filter.step(&still, Elapsed::seconds(DT)).unwrap();
    }
    (filter, still)
}

#[test]
fn a_gap_makes_it_less_certain_and_ends_the_rest() {
    let (filter, still) = rested(5);
    for (gap, stays) in [(0.15, true), (0.3, false), (0.9, false)] {
        let mut filter = filter;
        let before = filter.step(&still, Elapsed::seconds(DT)).unwrap();
        let after = filter.step(&still, Elapsed::seconds(gap)).unwrap();
        // Somebody turned it by 5 rad/s² in the middle, and back. The gyroscope sees nothing of that.
        let missed = 5.0 * (gap / 2.0) * (gap / 2.0);
        let more = after.yaw_sigma().powi(2) - before.yaw_sigma().powi(2);
        assert!(missed < 3.0 * more.sqrt(), "{missed} {more}");
        assert_eq!(filter.state().unwrap().rest.micros > 1_000_000, stays);
    }
}

#[test]
fn a_strong_push_counts_less() {
    // Something hits it from the side for half a second, with as much as gravity. Up is felt 45° off then.
    let (mut filter, still) = rested(5);
    let hit = Imu {
        accel: still.accel + Vector3::x() * GRAVITY,
        ..still
    };
    let mut worst = 0.0_f64;
    for _ in 0..100 {
        let seen = filter.step(&hit, Elapsed::seconds(DT)).unwrap();
        worst = worst.max(seen.up().angle(&Vector3::z()).to_degrees());
    }
    assert!(worst < 0.5, "{worst}");
}
