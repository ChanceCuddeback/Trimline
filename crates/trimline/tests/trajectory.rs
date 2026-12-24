//! Trajectories against closed formulas, their own derivatives, and their limits.

mod common;

use common::Rng;
use skeg::real::{Real, real};
use trimline::{
    nalgebra::{SVector, Vector1, Vector3},
    trajectory::{Chain, Limits, Line, Moment, Quintic, Trajectory},
};

fn limits(speed: f64, acceleration: f64, jerk: f64) -> Limits<f64> {
    Limits {
        speed,
        acceleration,
        jerk,
    }
}

fn line(distance: f64, limits: &Limits<f64>) -> Line<f64, 1> {
    Line::new(Vector1::zeros(), Vector1::new(distance), limits).unwrap()
}

#[test]
fn a_line_takes_as_long_as_the_formulas_say() {
    let none = f64::INFINITY;
    for (distance, speed, acceleration, jerk, seconds) in [
        // Up to full speed, and not.
        (10.0, 2.0, 1.0, none, 10.0 / 2.0 + 2.0 / 1.0),
        (1.0, 2.0, 1.0, none, 2.0),
        // The jerk makes each ramp longer.
        (10.0, 2.0, 1.0, 2.0, 5.0 + 2.0 + 0.5),
        // The speed is reached before the full acceleration: two times √(v / j) for each ramp.
        (12.0, 1.0, 10.0, 4.0, 12.0 + 1.0),
        // Neither is reached: four times the cube root of d / (2 j).
        (1.0, 100.0, 100.0, 4.0, 2.0),
        // Only the acceleration: 1 s to reach it, 1 s of it, and 1 s to end it, at 2 m/s in the end.
        (6.0, 100.0, 1.0, 1.0, 6.0),
        (0.0, 1.0, 1.0, 1.0, 0.0),
        (0.0, 1.0, 1.0, none, 0.0),
    ] {
        let line = line(distance, &limits(speed, acceleration, jerk));
        assert!((line.duration() - seconds).abs() < 1e-12, "{line:?}");
    }
}

/// Something that is always at one of its limits cannot be faster.
#[test]
fn a_line_is_always_at_a_limit() {
    let mut rng = Rng(21);
    for _ in 0..500 {
        let mut size = || 10_f64.powf(2.0 * rng.uniform() - 1.0);
        let (distance, limits) = (size(), limits(size(), size(), size()));
        let line = line(distance, &limits);
        let h = line.duration() * 1e-5;
        let mut idle = 0;
        for i in 0..1000 {
            let time = line.duration() * (f64::from(i) + 0.5) / 1000.0;
            let at = |time| line.sample(time).unwrap();
            let now = at(time);
            let jerk = (at(time + h).acceleration - at(time - h).acceleration)[0] / (2.0 * h);
            let used = [
                now.velocity[0] / limits.speed,
                now.acceleration[0].abs() / limits.acceleration,
                jerk.abs() / limits.jerk,
            ];
            assert!(used.iter().all(|used| *used < 1.0 + 1e-6), "{used:?}");
            idle += u32::from(used.iter().all(|used| *used < 1.0 - 1e-6));
        }
        // Up to one for each time that the jerk changes.
        assert!(idle <= 7, "{idle} {line:?}");
    }
}

/// Speed and acceleration are the derivatives of the position.
fn moves_as_it_says<const N: usize>(way: &impl Trajectory<f64, N>, digits: f64) {
    let steps = 2000;
    let h = way.duration() / f64::from(steps);
    for i in 0..steps {
        let at = |part: f64| way.sample(h * (f64::from(i) + part)).unwrap();
        let (a, middle, b) = (at(0.0), at(0.5), at(1.0));
        let mean = |x: SVector<f64, N>, m: SVector<f64, N>, y: SVector<f64, N>| {
            (x + m * 4.0 + y) * (h / 6.0)
        };
        let moved = mean(a.velocity, middle.velocity, b.velocity);
        let sped_up = mean(a.acceleration, middle.acceleration, b.acceleration);
        assert!((b.position - a.position - moved).norm() < digits, "{i}");
        assert!((b.velocity - a.velocity - sped_up).norm() < digits, "{i}");
    }
}

#[test]
fn lines_move_as_they_say() {
    let mut rng = Rng(22);
    for _ in 0..50 {
        let (from, to) = (rng.vector::<3>(3.0), rng.vector::<3>(2.0));
        let mut size = || 10_f64.powf(rng.uniform() - 0.5);
        let limits = limits(size(), size(), size());
        let line = Line::new(from, to, &limits).unwrap();
        moves_as_it_says(&line, 1e-5);
        let ends = [(0.0, from), (line.duration(), to)];
        for (time, place) in ends {
            let end = line.sample(time).unwrap();
            assert_eq!((end.position, end.velocity.norm()), (place, 0.0));
        }
    }
}

fn keeps_limits<T: Real + Into<f64>>(slack: f64) {
    let mut rng = Rng(23);
    for i in 0..300 {
        let mut size = || real::<T>(10_f64.powf(3.0 * rng.uniform() - 1.5));
        let limits = Limits {
            speed: size(),
            acceleration: size(),
            jerk: if i % 3 == 0 {
                real(f64::INFINITY)
            } else {
                size()
            },
        };
        let to = Vector3::new(size(), size(), size());
        let line = Line::new(-to, to, &limits).unwrap();
        let mut before = line.sample(real(0.0)).unwrap();
        for i in 1..=1000 {
            let time = line.duration() * real(f64::from(i) / 1000.0);
            let now = line.sample(time).unwrap();
            let used = |x: Vector3<T>, limit: T| -> f64 { (x.norm() / limit).into() };
            assert!(used(now.velocity, limits.speed) < 1.0 + slack);
            assert!(used(now.acceleration, limits.acceleration) < 1.0 + slack);
            // It never goes back, up to rounding.
            let ahead: f64 = ((now.position - before.position).dot(&to) / to.norm_squared()).into();
            assert!(ahead > -slack, "{ahead}");
            before = now;
        }
        assert_eq!(before.position, to);
    }
}

#[test]
fn lines_keep_their_limits_in_both_precisions() {
    keeps_limits::<f32>(2e-5);
    keeps_limits::<f64>(1e-12);
}

#[test]
fn a_quintic_finds_the_polynomial_again() {
    let mut rng = Rng(24);
    for _ in 0..200 {
        let c: [Vector3<f64>; 6] = core::array::from_fn(|_| rng.vector(1.0));
        // Written out by hand, power by power.
        let truth = |t: f64| Moment {
            position: c[0]
                + c[1] * t
                + c[2] * t.powi(2)
                + c[3] * t.powi(3)
                + c[4] * t.powi(4)
                + c[5] * t.powi(5),
            velocity: c[1]
                + c[2] * (2.0 * t)
                + c[3] * (3.0 * t.powi(2))
                + c[4] * (4.0 * t.powi(3))
                + c[5] * (5.0 * t.powi(4)),
            acceleration: c[2] * 2.0
                + c[3] * (6.0 * t)
                + c[4] * (12.0 * t.powi(2))
                + c[5] * (20.0 * t.powi(3)),
        };
        let duration = 0.3 + 2.0 * rng.uniform();
        let way = Quintic::new(&truth(0.0), &truth(duration), duration).unwrap();
        for i in 0..=20 {
            let time = duration * f64::from(i) / 20.0;
            let (now, right) = (way.sample(time).unwrap(), truth(time));
            assert!((now.position - right.position).norm() < 1e-11);
            assert!((now.velocity - right.velocity).norm() < 1e-10);
            assert!((now.acceleration - right.acceleration).norm() < 1e-9);
        }
    }
}

#[test]
fn a_quintic_from_rest_to_rest_is_as_fast_as_the_docs_say() {
    let (from, to) = (Vector1::new(1.0_f64), Vector1::new(4.0));
    let way = Quintic::new(&Moment::at_rest(from), &Moment::at_rest(to), 2.0).unwrap();
    moves_as_it_says(&way, 1e-10);
    let highest = |f: fn(&Moment<f64, 1>) -> f64| {
        (0..=10_000)
            .map(|i| f(&way.sample(f64::from(i) * 2e-4).unwrap()))
            .fold(0.0, f64::max)
    };
    assert!((highest(|now| now.velocity[0]) - 15.0 / 8.0 * 3.0 / 2.0).abs() < 1e-6);
    let most = 10.0 / 3_f64.sqrt() * 3.0 / 4.0;
    assert!((highest(|now| now.acceleration[0].abs()) - most).abs() < 1e-6);
}

#[test]
fn a_chain_goes_on_without_a_jump() {
    let turn = Moment {
        position: Vector3::new(1.0, 2.0, 0.0),
        velocity: Vector3::new(0.5, -0.5, 0.1),
        acceleration: Vector3::new(0.0, 0.3, 0.0),
    };
    let ends = [
        Moment::at_rest(Vector3::zeros()),
        turn,
        Moment::at_rest(Vector3::new(3.0, 0.0, 1.0)),
    ];
    let first = Quintic::new(&ends[0], &ends[1], 1.5_f64).unwrap();
    let second = Quintic::new(&ends[1], &ends[2], 2.5).unwrap();
    let mut chain = Chain::<_, 2>::new();
    assert_eq!(chain.sample(0.0), None);
    assert_eq!(chain.push(first), Ok(()));
    assert_eq!(chain.push(second), Ok(()));
    assert_eq!(chain.push(first), Err(first));
    assert!((chain.duration() - 4.0).abs() < 1e-15);
    moves_as_it_says(&chain, 1e-9);
    for (time, right) in [(-1.0, ends[0]), (1.5, turn), (4.0, ends[2]), (9.0, ends[2])] {
        let now = chain.sample(time).unwrap();
        assert!((now.position - right.position).norm() < 1e-13);
        assert!((now.velocity - right.velocity).norm() < 1e-13);
    }
    assert_eq!(chain.sample(f64::NAN), None);
}

#[test]
fn nonsense_gives_nothing() {
    let (a, b) = (Vector1::new(0.0), Vector1::new(1.0));
    let good = limits(1.0, 1.0, 1.0);
    assert_eq!(line(1.0, &good).sample(f64::NAN), None);
    assert_eq!(Line::new(a, Vector1::new(f64::NAN), &good), None);
    for bad in [0.0, -1.0, f64::NAN] {
        assert_eq!(Line::new(a, b, &limits(bad, 1.0, 1.0)), None);
        assert_eq!(Line::new(a, b, &limits(1.0, bad, 1.0)), None);
        assert_eq!(Line::new(a, b, &limits(1.0, 1.0, bad)), None);
        let rest = (Moment::at_rest(a), Moment::at_rest(b));
        assert_eq!(Quintic::new(&rest.0, &rest.1, bad), None);
    }
}
