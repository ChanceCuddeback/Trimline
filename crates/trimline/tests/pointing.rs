//! Pointing against the behavior that it promises, on simulated bodies.

mod common;

use std::f64::consts::PI;

use common::Rng;
use skeg::{
    Controller, Elapsed,
    optimize::{
        Mpc, Number, Task,
        sets::{Range, Set},
    },
    real::Real,
};
use trimline::{
    Manifold, Pose, Rotation,
    body::{Body, BodyState, Wrench},
    nalgebra::{self, Matrix3, SVector, Vector3},
    pointing::{Pointing, Slew, Target, Tracking, aim},
};

/// Not along the axes of the body.
fn inertia() -> Matrix3<f64> {
    let turn = Rotation::exp(&Vector3::new(0.4, -0.7, 0.3)).matrix();
    let inertia =
        turn * Matrix3::from_diagonal(&Vector3::new(0.03, 0.02, 0.045)) * turn.transpose();
    (inertia + inertia.transpose()) / 2.0
}

fn resting(rotation: Rotation<f64>) -> BodyState<f64> {
    BodyState::at_rest(Pose::new(Vector3::zeros(), rotation))
}

fn tracking(target: Target<f64>, motion: &BodyState<f64>) -> Tracking<f64> {
    Tracking {
        target,
        rotation: motion.pose.rotation,
        rate: motion.rate,
    }
}

const DT: f64 = 0.001;

/// Runs the loop with 1 kHz, as on a chip, where the torque stays the same between two commands.
fn follow(
    control: &Pointing<f64>,
    truth: &Body<f64>,
    mut motion: BodyState<f64>,
    seconds: f64,
    target: impl Fn(f64, &BodyState<f64>) -> Target<f64>,
    mut each: impl FnMut(f64, &BodyState<f64>, &Vector3<f64>),
) -> BodyState<f64> {
    for i in 0..(seconds / DT).round() as u32 {
        let t = f64::from(i) * DT;
        let input = tracking(target(t, &motion), &motion);
        let torque = control.command(&input).unwrap();
        each(t, &motion, &torque);
        motion = truth.step(&motion, DT, |_| Wrench {
            torque,
            ..Wrench::none()
        });
    }
    motion
}

fn angle(a: &Rotation<f64>, b: &Rotation<f64>) -> f64 {
    a.minus(b).norm()
}

/// How far a spring with a damper is from its rest, if it started at 1 without a speed.
fn spring(bandwidth: f64, damping: f64, t: f64) -> f64 {
    let decay = (-damping * bandwidth * t).exp();
    let slower = 1.0 - damping * damping;
    if slower.abs() < 1e-9 {
        return decay * (1.0 + bandwidth * t);
    }
    if slower > 0.0 {
        let wave = bandwidth * slower.sqrt();
        return decay * ((wave * t).cos() + damping * bandwidth / wave * (wave * t).sin());
    }
    let wave = bandwidth * (-slower).sqrt();
    decay * ((wave * t).cosh() + damping * bandwidth / wave * (wave * t).sinh())
}

/// From small errors to almost half a turn, about any axis, with a full inertia.
#[test]
fn it_reacts_like_the_spring_and_the_damper_that_were_asked_for() {
    let mut rng = Rng(31);
    let truth = Body::new(1.0, inertia());
    for (bandwidth, damping) in [(5.0, 0.7), (5.0, 1.0), (12.0, 0.4), (3.0, 1.5)] {
        let control = Pointing::new(inertia(), bandwidth, damping);
        for size in [0.01, 1.0, 3.1] {
            let start = Rotation::exp(&rng.vector::<3>(2.0));
            let turn = rng.vector::<3>(size);
            let target = Target::at_rest(start.plus(&turn));
            let mut motion = resting(start);
            for i in 1..=2_000 {
                // The command follows the motion within a step too, as if the loop were infinitely fast.
                motion = truth.step(&motion, DT, |motion| Wrench {
                    torque: control.command(&tracking(target, motion)).unwrap(),
                    ..Wrench::none()
                });
                let left = target.rotation.minus(&motion.pose.rotation);
                let known = turn * spring(bandwidth, damping, f64::from(i) * DT);
                assert!(
                    (left - known).norm() < 1e-8 * size.max(1.0),
                    "{left}{known}"
                );
            }
        }
    }
}

#[test]
fn large_turns_arrive_the_short_way() {
    let mut rng = Rng(32);
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(inertia(), 8.0, 1.0);
    for _ in 0..100 {
        let start = Rotation::exp(&rng.vector::<3>(3.0));
        // It may turn at first, but slowly, so that the short way stays the short one.
        let mut motion = resting(start);
        motion.rate = rng.vector::<3>(0.02);
        let size = PI - 0.05 * rng.uniform() - 0.01;
        let target = start.plus(&rng.vector::<3>(size));
        let (mut way, mut last) = (0.0, start);
        let end = follow(
            &control,
            &truth,
            motion,
            4.0,
            |_, _| Target::at_rest(target),
            |_, motion, _| {
                way += angle(&motion.pose.rotation, &last);
                last = motion.pose.rotation;
            },
        );
        assert!(angle(&end.pose.rotation, &target) < 1e-6);
        assert!((way - size).abs() < 0.02, "{way} instead of {size}");
    }
}

#[test]
fn it_stops_a_body_that_tumbles() {
    let mut rng = Rng(33);
    let truth = Body::new(1.0, inertia());
    let limits = Vector3::new(0.8, 0.5, 0.3);
    let control = Pointing::new(inertia(), 6.0, 1.0).with_limits(limits);
    for _ in 0..100 {
        let mut motion = resting(Rotation::exp(&rng.vector::<3>(3.0)));
        motion.rate = rng.vector::<3>(10.0);
        let target = Target::at_rest(Rotation::exp(&rng.vector::<3>(3.0)));
        let mut most = Vector3::<f64>::zeros();
        let end = follow(
            &control,
            &truth,
            motion,
            10.0,
            |_, _| target,
            |_, _, torque| most = most.sup(&torque.abs()),
        );
        assert!(angle(&end.pose.rotation, &target.rotation) < 1e-6);
        assert!(end.rate.norm() < 1e-6);
        assert!(
            limits
                .iter()
                .zip(most.iter())
                .all(|(limit, most)| most <= limit)
        );
        // It needed all of the strength at first.
        assert!(most.component_div(&limits).amax() > 1.0 - 1e-12);
    }
}

/// A slew with a wrong model, and with the right one.
fn slew_errors(guess: Matrix3<f64>) -> (f64, f64) {
    let mut rng = Rng(34);
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(guess, 10.0, 1.0);
    let (mut worst, mut last) = (0.0_f64, 0.0_f64);
    for _ in 0..50 {
        let start = Rotation::exp(&rng.vector::<3>(3.0));
        let to = start.plus(&rng.vector::<3>(3.0));
        let slew = Slew::new(&start, &to, 2.0, 4.0).unwrap();
        let end = follow(
            &control,
            &truth,
            resting(start),
            slew.duration() + 2.0,
            |t, _| slew.at(t),
            |t, motion, _| {
                worst = worst.max(angle(&motion.pose.rotation, &slew.at(t).rotation));
            },
        );
        last = last.max(angle(&end.pose.rotation, &to));
    }
    (worst, last)
}

#[test]
fn it_follows_a_slew() {
    let (worst, last) = slew_errors(inertia());
    println!("right inertia: {worst:e} rad on the way, {last:e} rad in the end");
    assert!(worst < 5e-4 && last < 1e-9, "{worst:e} {last:e}");
    for factor in [0.8, 1.2] {
        let (worst, last) = slew_errors(inertia() * factor);
        println!("{factor} of the inertia: {worst} rad on the way, {last:e} rad in the end");
        assert!(worst < 0.02 && last < 1e-6, "{worst} {last:e}");
    }
}

/// A target that turns about an axis that itself turns, so that its rate and its acceleration both count.
fn moving(t: f64) -> Target<f64> {
    // About z with 0.7 rad/s, and nodding about y.
    let (nod, faster) = (0.8 * (1.3 * t).sin(), 0.8 * 1.3 * (1.3 * t).cos());
    let change = -0.8 * 1.3 * 1.3 * (1.3 * t).sin();
    let (sin, cos) = nod.sin_cos();
    let spin = 0.7;
    Target {
        rotation: Rotation::exp(&(Vector3::z() * (spin * t)))
            * Rotation::exp(&(Vector3::y() * nod)),
        // The axis z of the world, as the target sees it.
        rate: Vector3::new(-sin * spin, faster, cos * spin),
        acceleration: Vector3::new(-cos * faster * spin, change, -sin * faster * spin),
    }
}

#[test]
fn the_moving_target_is_right() {
    for i in 0..10 {
        let (t, small) = (f64::from(i), 1e-5);
        let (ahead, behind) = (moving(t + small), moving(t - small));
        let rate = ahead.rotation.minus(&behind.rotation) / (2.0 * small);
        let change = (ahead.rate - behind.rate) / (2.0 * small);
        assert!((rate - moving(t).rate).norm() < 1e-8);
        assert!((change - moving(t).acceleration).norm() < 1e-8);
    }
}

/// If the body starts with the rate of the target, only the error of the rotation is left, and that is the spring again, however large it is.
#[test]
fn it_reacts_to_a_moving_target_like_the_same_spring() {
    let mut rng = Rng(38);
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(inertia(), 4.0, 0.7);
    for _ in 0..10 {
        // Along the axes of the body.
        let error = rng.vector::<3>(2.5);
        let ahead = Rotation::exp(&error);
        let mut motion = resting(moving(0.0).rotation * ahead.inverse());
        motion.rate = ahead.act(&moving(0.0).rate);
        // It flies with 1 m/s, so its place tells the time, also within a step.
        motion.velocity = Vector3::x();
        for i in 1..=2_000 {
            motion = truth.step(&motion, DT, |motion| Wrench {
                torque: control
                    .command(&tracking(moving(motion.pose.position[0]), motion))
                    .unwrap(),
                ..Wrench::none()
            });
            let t = f64::from(i) * DT;
            let left = moving(t).rotation.minus(&motion.pose.rotation);
            let known = error * spring(4.0, 0.7, t);
            // About a fixed axis as the target sees it, which is the same one as the body sees.
            assert!((left - known).norm() < 1e-8, "{t} {left}{known}");
        }
    }
}

#[test]
fn it_catches_up_with_a_target_that_keeps_moving() {
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(inertia(), 5.0, 1.0);
    let start = resting(Rotation::exp(&Vector3::new(2.0, -1.0, 0.5)));
    let mut worst = 0.0_f64;
    follow(
        &control,
        &truth,
        start,
        10.0,
        |t, _| moving(t),
        |t, motion, _| {
            if t > 5.0 {
                worst = worst.max(angle(&motion.pose.rotation, &moving(t).rotation));
            }
        },
    );
    println!("moving target: {worst:e} rad");
    assert!(worst < 1e-4, "{worst:e}");
}

/// With an error that stays, because of a torque from outside.
#[test]
fn a_torque_from_outside_leaves_the_error_that_the_docs_say() {
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(inertia(), 5.0, 1.0);
    let push = Vector3::new(0.01, -0.02, 0.005);
    let mut motion = resting(Rotation::identity());
    for _ in 0..5_000 {
        motion = truth.step(&motion, DT, |motion| Wrench {
            torque: push
                + control
                    .command(&tracking(Target::at_rest(Rotation::identity()), motion))
                    .unwrap(),
            ..Wrench::none()
        });
    }
    let known = inertia().try_inverse().unwrap() * push / 25.0;
    assert!((motion.pose.rotation.log() - known).norm() < 1e-7);
}

#[test]
fn aim_is_the_closest_rotation_that_points_there() {
    let mut rng = Rng(35);
    for i in 0..500 {
        let now = Rotation::exp(&rng.vector::<3>(3.0));
        let (axis, direction) = (rng.vector::<3>(2.0), rng.vector::<3>(5.0));
        let direction = if i % 10 == 0 {
            -now.act(&axis)
        } else {
            direction
        };
        let there = aim(&now, &axis, &direction).unwrap();
        let seen = there.act(&axis).normalize();
        assert!((seen - direction.normalize()).norm() < 1e-12);
        let size = angle(&there, &now);
        // It is as far as the angle between the directions.
        let known = now.act(&axis).angle(&direction);
        assert!((size - known).abs() < 1e-7);
        // Others that point there too are further away.
        for _ in 0..20 {
            let spin = axis.normalize() * (6.0 * rng.uniform() - 3.0);
            assert!(angle(&there.plus(&spin), &now) > size - 1e-9);
        }
    }
    let (x, now) = (Vector3::<f64>::x(), Rotation::identity());
    for bad in [Vector3::zeros(), x * f64::NAN, x * f64::INFINITY] {
        assert_eq!(aim(&now, &bad, &x), None);
        assert_eq!(aim(&now, &x, &bad), None);
    }
    let nowhere = Rotation::exp(&Vector3::repeat(f64::NAN));
    assert_eq!(aim(&nowhere, &x, &x), None);
}

#[test]
fn a_single_axis_points_and_the_rest_does_not_matter() {
    let mut rng = Rng(36);
    let truth = Body::new(1.0, inertia());
    let control = Pointing::new(inertia(), 6.0, 1.0);
    for i in 0..50 {
        let axis = rng.vector::<3>(1.0);
        let start = Rotation::exp(&rng.vector::<3>(3.0));
        // Exactly behind it too.
        let direction = if i % 5 == 0 {
            -start.act(&axis)
        } else {
            rng.vector::<3>(1.0)
        };
        let size = start.act(&axis).angle(&direction);
        let aimed = |motion: &BodyState<f64>| {
            Target::at_rest(aim(&motion.pose.rotation, &axis, &direction).unwrap())
        };
        let end = follow(
            &control,
            &truth,
            resting(start),
            4.0,
            |_, motion| aimed(motion),
            |_, _, _| {},
        );
        assert!((end.pose.rotation.act(&axis) - direction).norm() < 1e-6);
        assert!(end.rate.norm() < 1e-6);
        // It took the shortest turn, so it did not turn around the axis.
        assert!((angle(&end.pose.rotation, &start) - size).abs() < 1e-3);

        // It may also spin around the axis meanwhile.
        let spin = axis * 3.0;
        let end = follow(
            &control,
            &truth,
            end,
            4.0,
            |_, motion| Target {
                rate: spin,
                ..aimed(motion)
            },
            |_, _, _| {},
        );
        assert!((end.pose.rotation.act(&axis) - direction).norm() < 2e-3);
        assert!((end.rate - spin).norm() < 2e-2);
    }
}

/// Such as an antenna that follows a satellite.
#[test]
fn a_single_axis_follows_a_direction_that_moves() {
    let truth = Body::new(1.0, inertia());
    let (bandwidth, damping) = (5.0, 1.0);
    let control = Pointing::new(inertia(), bandwidth, damping);
    let axis = Vector3::new(0.6, 0.0, 0.8);
    let turning = Vector3::new(0.0, 0.0, 0.1);
    let direction = |t: f64| Rotation::exp(&(turning * t)).act(&Vector3::x());
    let error = |knows_rate: bool| {
        let end = follow(
            &control,
            &truth,
            resting(Rotation::identity()),
            10.0,
            |t, motion| {
                let rotation = aim(&motion.pose.rotation, &axis, &direction(t)).unwrap();
                let mut target = Target::at_rest(rotation);
                if knows_rate {
                    target.rate = rotation.inverse().act(&turning);
                }
                target
            },
            |_, _, _| {},
        );
        end.pose.rotation.act(&axis).angle(&direction(10.0))
    };
    let (with, without) = (error(true), error(false));
    println!("moving direction: {with:e} rad with its rate, {without} rad without");
    assert!(with < 1e-4, "{with:e}");
    // A spring with a damper lags like this.
    let known = 2.0 * damping / bandwidth * turning.norm();
    assert!((without / known - 1.0).abs() < 0.01, "{without} {known}");
}

#[test]
fn a_slew_keeps_its_limits_and_takes_the_known_time() {
    let mut rng = Rng(37);
    for _ in 0..300 {
        let size = rng.angle();
        let from = Rotation::exp(&rng.vector::<3>(3.0));
        let to = if size > 0.0 {
            from.plus(&rng.vector::<3>(size))
        } else {
            from
        };
        let (rate, acceleration) = (0.1 + rng.uniform(), 0.1 + rng.uniform());
        let slew = Slew::new(&from, &to, rate, acceleration).unwrap();

        // Two parabolas, with a straight line between them if it gets to the full rate.
        let known = if size < rate * rate / acceleration {
            2.0 * (size / acceleration).sqrt()
        } else {
            size / rate + rate / acceleration
        };
        assert!((slew.duration() - known).abs() < 1e-6, "{size}");
        assert_eq!(slew.at(0.0), Target::at_rest(from));
        assert_eq!(slew.at(-1.0), Target::at_rest(from));
        assert_eq!(slew.at(slew.duration()), Target::at_rest(to));
        assert_eq!(slew.at(1e9), Target::at_rest(to));
        assert!(angle(&slew.at(slew.duration() * (1.0 - 1e-12)).rotation, &to) < 1e-9);

        let small = 1e-6;
        for k in 1..40 {
            let t = slew.duration() * f64::from(k) / 40.0;
            let now = slew.at(t);
            assert!(now.rate.norm() <= rate * (1.0 + 1e-12));
            assert!(now.acceleration.norm() <= acceleration * (1.0 + 1e-12));
            // The short way: so far from the start, and so far to go.
            let (done, left) = (angle(&now.rotation, &from), angle(&to, &now.rotation));
            assert!((done + left - size).abs() < 1e-9);
            // Do the parts belong together?
            let (ahead, behind) = (slew.at(t + small), slew.at(t - small));
            if size > 0.01 && ahead.acceleration == behind.acceleration {
                let seen = ahead.rotation.minus(&behind.rotation) / (2.0 * small);
                assert!((seen - now.rate).norm() < 1e-7, "{seen}{}", now.rate);
                let seen = (ahead.rate - behind.rate) / (2.0 * small);
                assert!((seen - now.acceleration).norm() < 1e-7);
            }
        }
    }
    let nowhere = Rotation::exp(&Vector3::repeat(f64::NAN));
    let here = Rotation::identity();
    assert_eq!(Slew::new(&here, &nowhere, 1.0, 1.0), None);
    assert_eq!(Slew::new(&nowhere, &here, 1.0, 1.0), None);
}

#[test]
fn nonsense_gives_no_torque() {
    let mut control = Pointing::new(inertia(), 5.0, 1.0).with_limits(Vector3::repeat(0.1));
    let good = Tracking {
        target: Target::at_rest(Rotation::identity()),
        rotation: Rotation::exp(&Vector3::new(0.1, 0.2, 0.3)),
        rate: Vector3::new(0.1, 0.2, 0.3),
    };
    assert_eq!(
        control.step(&good, Elapsed::seconds(0.01)),
        control.command(&good)
    );
    assert!(control.command(&good).is_some());
    for bad in [f64::NAN, f64::INFINITY] {
        for i in 0..3 {
            let bad = Vector3::ith(i, bad);
            let turned = Rotation::exp(&bad);
            let mut inputs = [good; 5];
            inputs[0].rate = bad;
            inputs[1].rotation = turned;
            inputs[2].target.rotation = turned;
            inputs[3].target.rate = bad;
            inputs[4].target.acceleration = bad;
            for input in inputs {
                assert_eq!(control.step(&input, Elapsed::seconds(0.01)), None);
            }
        }
    }
    // A slew at no time.
    let slew = Slew::new(&good.rotation, &Rotation::identity(), 1.0, 1.0).unwrap();
    let target = slew.at(f64::NAN);
    assert_eq!(control.command(&Tracking { target, ..good }), None);
}

/// Turns a body, whose state is a turn vector and a turning rate, to where both are 0.
struct Turn;

impl<S: Real> Task<S, 6, 3> for Turn {
    fn next<T: Number<S>>(&self, x: &SVector<T, 6>, torque: &Vector3<T>) -> SVector<T, 6> {
        let body = Body::<S>::new(S::one(), nalgebra::convert(inertia()));
        let motion = BodyState {
            rate: x.fixed_rows::<3>(3).into_owned(),
            ..BodyState::at_rest(Pose::new(
                Vector3::from_element(T::zero()),
                Rotation::exp(&x.fixed_rows::<3>(0).into_owned()),
            ))
        };
        let next = body.step(&motion, skeg::real::real(0.1), |_| Wrench {
            torque: *torque,
            ..Wrench::none()
        });
        let turn = next.pose.rotation.log();
        SVector::from_fn(|i, _| if i < 3 { turn[i] } else { next.rate[i - 3] })
    }

    fn cost<T: Number<S>>(&self, _: usize, x: &SVector<T, 6>, u: &Vector3<T>) -> T {
        let sum = |all: &[T]| all.iter().fold(T::zero(), |sum, x| sum + x.squared());
        sum(x.as_slice()) + sum(u.as_slice())
    }

    fn final_cost<T: Number<S>>(&self, x: &SVector<T, 6>) -> T {
        x.iter().fold(T::zero(), |sum, x| sum + x.squared()) * T::constant(10.0)
    }

    fn allowed(&self) -> impl Set<S, 3> {
        Range::within(skeg::real::real(0.05))
    }
}

#[test]
fn a_planner_of_skeg_can_turn_a_body() {
    let mut control = Mpc::<f32, Turn, 6, 3, 15>::new(Turn, 0.1);
    let mut x = SVector::<f32, 6>::from([1.5, -1.0, 0.8, 0.5, -0.5, 1.0]);
    let mut time = Elapsed::START;
    for _ in 0..100 {
        let decision = control.step(&x, time).unwrap();
        assert!(decision.input.amax() <= 0.05);
        x = Turn.next(&x, &decision.input);
        time = Elapsed::seconds(0.1);
    }
    assert!(x.norm() < 0.01, "{x}");
}
