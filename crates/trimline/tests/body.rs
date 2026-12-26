//! A rigid body against motions that are known from mechanics, and against the plain equations.

mod common;

use std::f64::consts::PI;

use common::Rng;
use skeg::optimize::{Number, Slope};
use trimline::{
    Manifold, Pose, Rotation,
    body::{Body, BodyState, Wrench},
    nalgebra::{Matrix3, SMatrix, SVector, Vector3},
};

const INERTIA: [f64; 3] = [0.3, 0.2, 0.1];

/// Three different inertias, along the axes of the body.
fn brick() -> Body<f64> {
    Body::new(2.0, Matrix3::from_diagonal(&INERTIA.into()))
}

/// One that is not along the axes of the body.
fn skewed() -> Matrix3<f64> {
    let turn = Rotation::exp(&Vector3::new(0.4, -0.7, 0.3)).matrix();
    let inertia = turn * Matrix3::from_diagonal(&INERTIA.into()) * turn.transpose();
    (inertia + inertia.transpose()) / 2.0
}

fn turning(rate: Vector3<f64>) -> BodyState<f64> {
    let rotation = Rotation::exp(&Vector3::new(0.5, 1.1, -0.8));
    BodyState {
        rate,
        ..BodyState::at_rest(Pose::new(Vector3::zeros(), rotation))
    }
}

fn run(
    body: &Body<f64>,
    mut motion: BodyState<f64>,
    seconds: f64,
    steps: u32,
    wrench: impl Fn(&BodyState<f64>) -> Wrench<f64>,
) -> BodyState<f64> {
    for _ in 0..steps {
        motion = body.step(&motion, seconds / f64::from(steps), &wrench);
    }
    motion
}

fn free(_: &BodyState<f64>) -> Wrench<f64> {
    Wrench::none()
}

/// Energy of the turn, and the angular momentum along the axes of the world.
fn kept(inertia: &Matrix3<f64>, motion: &BodyState<f64>) -> (f64, Vector3<f64>) {
    let momentum = inertia * motion.rate;
    (
        motion.rate.dot(&momentum) / 2.0,
        motion.pose.rotation.act(&momentum),
    )
}

#[test]
fn without_torque_energy_and_momentum_stay() {
    let inertia = skewed();
    let body = Body::new(1.0, inertia);
    let start = turning(Vector3::new(1.0, 2.0, -1.5));
    let end = run(&body, start, 100.0, 10_000, free);
    let ((energy, momentum), (energy_then, momentum_then)) =
        (kept(&inertia, &start), kept(&inertia, &end));
    assert!((energy_then / energy - 1.0).abs() < 1e-7);
    assert!((momentum_then - momentum).norm() / momentum.norm() < 1e-7);
}

/// A body with two equal inertias turns evenly about its momentum, and evenly about its own axis.
fn top(start: &BodyState<f64>, across: f64, along: f64, t: f64) -> Rotation<f64> {
    let inertia = Matrix3::from_diagonal(&Vector3::new(across, across, along));
    let (_, momentum) = kept(&inertia, start);
    let own = Vector3::z() * ((1.0 - along / across) * start.rate[2] * t);
    Rotation::exp(&(momentum / across * t)) * start.pose.rotation * Rotation::exp(&own)
}

#[test]
fn a_symmetric_body_precesses_at_the_known_rate() {
    // A pencil and a plate.
    for (across, along) in [(0.5, 0.1), (0.2, 0.39)] {
        let inertia = Matrix3::from_diagonal(&Vector3::new(across, across, along));
        let body = Body::new(1.0, inertia);
        let start = turning(Vector3::new(0.4, 0.3, 3.0));
        let mut motion = start;
        for i in 1..=20 {
            motion = run(&body, motion, 1.0, 200, free);
            let known = top(&start, across, along, f64::from(i));
            let off = motion.pose.rotation.minus(&known).norm();
            assert!(off < 1e-6, "{off}");
        }
    }
}

/// Half the step has to make the error 16 times smaller.
#[test]
fn it_converges_with_the_fourth_order() {
    let (across, along) = (0.5, 0.1);
    let body = Body::new(
        1.0,
        Matrix3::from_diagonal(&Vector3::new(across, across, along)),
    );
    let start = turning(Vector3::new(0.8, 0.6, 3.0));
    let known = top(&start, across, along, 5.0);
    let error = |steps| {
        let end = run(&body, start, 5.0, steps, free);
        end.pose.rotation.minus(&known).norm()
    };
    for steps in [100, 200, 400] {
        let better = error(steps) / error(2 * steps);
        println!("{steps}: {:e}, {better} times better", error(steps));
        assert!((14.0..18.0).contains(&better), "{steps}: {better}");
    }

    // Everything at once, with a wrench that depends on all of the motion.
    let body = Body::new(2.0, skewed()).with_gravity(Vector3::new(0.1, 0.2, -9.81));
    let start = BodyState {
        velocity: Vector3::new(1.0, -2.0, 0.5),
        ..turning(Vector3::new(1.0, 2.0, -1.5))
    };
    let known = run(&body, start, 2.0, 20_000, windy);
    let error = |steps| run(&body, start, 2.0, steps, windy).minus(&known).norm();
    for steps in [100, 200] {
        let better = error(steps) / error(2 * steps);
        assert!((14.0..18.0).contains(&better), "{steps}: {better}");
    }
}

/// A made-up force and torque that depend on everything.
fn windy<S: skeg::real::Real, T: Number<S>>(motion: &BodyState<T>) -> Wrench<T> {
    let back = motion.pose.rotation.inverse();
    let (drag, spring) = (
        back.act(&motion.velocity.map(|v| v * T::constant(-0.5))),
        back.act(&motion.pose.position.map(|p| p * T::constant(-3.0))),
    );
    Wrench {
        force: Vector3::new(T::constant(1.0), T::constant(0.0), T::constant(12.0)) + drag + spring,
        torque: Vector3::new(
            drag[1] * T::constant(0.1),
            drag[0] * T::constant(-0.1),
            T::constant(0.02),
        ) - motion.rate.map(|w| w * T::constant(0.03)),
    }
}

/// The same equations without any of the library: a matrix for the rotation, and tiny steps.
#[test]
fn it_agrees_with_the_plain_equations() {
    let (mass, inertia) = (2.0, skewed());
    let gravity = Vector3::new(0.1, 0.2, -9.81);
    let wrench = Wrench {
        force: Vector3::new(3.0, -1.0, 15.0),
        torque: Vector3::new(0.05, -0.1, 0.02),
    };
    let start = BodyState {
        velocity: Vector3::new(1.0, -2.0, 0.5),
        ..turning(Vector3::new(1.0, 2.0, -1.5))
    };
    let end = run(
        &Body::new(mass, inertia).with_gravity(gravity),
        start,
        1.0,
        1_000,
        |_| wrench,
    );

    let inverse = inertia.try_inverse().unwrap();
    let mut turn = start.pose.rotation.matrix();
    let (mut place, mut velocity, mut rate) = (Vector3::zeros(), start.velocity, start.rate);
    let count = 200_000;
    let dt = 1.0 / f64::from(count);
    for _ in 0..count {
        // Euler's method at half a step gives the slopes for a whole one.
        let half = dt / 2.0;
        let spin = |rate: &Vector3<f64>| inverse * (wrench.torque - rate.cross(&(inertia * rate)));
        let push = |turn: &Matrix3<f64>| turn * wrench.force / mass + gravity;
        let rate_between = rate + spin(&rate) * half;
        let turn_between = turn + turn * rate.cross_matrix() * half;
        place += (velocity + push(&turn) * half) * dt;
        velocity += push(&turn_between) * dt;
        turn += turn_between * rate_between.cross_matrix() * dt;
        rate += spin(&rate_between) * dt;
    }
    assert!((end.pose.position - place).norm() < 1e-7);
    assert!((end.velocity - velocity).norm() < 1e-7);
    assert!((end.pose.rotation.matrix() - turn).norm() < 1e-7);
    assert!((end.rate - rate).norm() < 1e-7);
}

/// The complete elliptic integral of the first kind.
fn quarter_period(modulus_squared: f64) -> f64 {
    let (mut a, mut b) = (1.0, (1.0 - modulus_squared).sqrt());
    for _ in 0..10 {
        (a, b) = (f64::midpoint(a, b), (a * b).sqrt());
    }
    PI / (2.0 * a)
}

/// Around the middle one of its axes, a body flips again and again. (Known as the tennis racket theorem.)
#[test]
fn a_body_flips_around_its_middle_axis_only() {
    let [large, middle, small] = INERTIA;
    let start = turning(Vector3::new(0.001, 5.0, 0.0));
    // The time between two flips, from Landau and Lifshitz, Mechanics, §37.
    let inertia = Matrix3::from_diagonal(&INERTIA.into());
    let (energy, momentum) = kept(&inertia, &start);
    let (twice, square) = (2.0 * energy, momentum.norm_squared());
    let (a, b) = (twice * large - square, square - twice * small);
    let (modulus, speed) = if square > twice * middle {
        (
            (middle - small) * a / ((large - middle) * b),
            (large - middle) * b / (large * middle * small),
        )
    } else {
        (
            (large - middle) * b / ((middle - small) * a),
            (middle - small) * a / (large * middle * small),
        )
    };
    let known = 2.0 * quarter_period(modulus) / speed.sqrt();

    let dt = 0.001;
    let (mut motion, mut flips) = (start, Vec::new());
    for i in 0..30_000 {
        let next = brick().step(&motion, dt, free);
        let (before, after) = (motion.rate[1], next.rate[1]);
        if before * after < 0.0 {
            flips.push((f64::from(i) + before / (before - after)) * dt);
        }
        motion = next;
    }
    println!("flips every {known} s, seen at {flips:?}");
    assert!(flips.len() >= 3);
    for pair in flips.windows(2) {
        assert!(
            (pair[1] - pair[0] - known).abs() < 1e-3,
            "{known} {flips:?}"
        );
    }

    for axis in [0, 2] {
        let mut rate = Vector3::repeat(0.001);
        rate[axis] = 5.0;
        let mut motion = turning(rate);
        for _ in 0..30_000 {
            motion = brick().step(&motion, dt, free);
            assert!(motion.rate[axis] > 4.99);
        }
    }
}

#[test]
fn a_thrown_body_flies_a_parabola_while_it_tumbles() {
    let gravity = Vector3::new(0.0, 0.0, -9.81);
    let velocity = Vector3::new(3.0, -1.0, 8.0);
    let start = BodyState {
        velocity,
        ..turning(Vector3::new(1.0, 5.0, -2.0))
    };
    let end = run(&brick().with_gravity(gravity), start, 1.5, 100, free);
    let known = velocity * 1.5 + gravity * 1.5 * 1.5 / 2.0;
    assert!((end.pose.position - known).norm() < 1e-12);
    assert!((end.velocity - velocity - gravity * 1.5).norm() < 1e-12);
    // Without gravity it goes straight on.
    let end = run(&brick(), start, 1.5, 100, free);
    assert!((end.pose.position - velocity * 1.5).norm() < 1e-12);
}

/// The force turns with the body: a push forward while it turns evenly.
#[test]
fn a_force_is_along_the_axes_of_the_body() {
    let (push, rate, t) = (4.0, 1.7, 2.0);
    let start = turning(Vector3::z() * rate);
    let end = run(&brick(), start, t, 1_000, |_| Wrench {
        force: Vector3::x() * push,
        ..Wrench::none()
    });
    let (sin, cos) = f64::sin_cos(rate * t);
    let speed = push / 2.0 / rate;
    let velocity = Vector3::new(sin, 1.0 - cos, 0.0) * speed;
    let place = Vector3::new(1.0 - cos, rate * t - sin, 0.0) * (speed / rate);
    let to_world = start.pose.rotation;
    assert!((end.velocity - to_world.act(&velocity)).norm() < 1e-10);
    assert!((end.pose.position - to_world.act(&place)).norm() < 1e-10);
}

#[test]
fn a_constant_torque_about_a_main_axis_speeds_it_up_evenly() {
    for (axis, inertia) in INERTIA.into_iter().enumerate() {
        let torque = Vector3::ith(axis, 0.05);
        let start = turning(Vector3::zeros());
        let end = run(&brick(), start, 2.0, 100, |_| Wrench {
            torque,
            ..Wrench::none()
        });
        let acceleration = torque / inertia;
        assert!((end.rate - acceleration * 2.0).norm() < 1e-13);
        let turned = end.pose.rotation.minus(&start.pose.rotation);
        assert!((turned - acceleration * 2.0).norm() < 1e-12);
    }
}

#[test]
fn an_f32_is_good_enough_for_a_chip() {
    let inertia = Matrix3::from_diagonal(&Vector3::new(0.5_f32, 0.5, 0.1));
    let start = turning(Vector3::new(0.4, 0.3, 3.0));
    let mut motion = BodyState::<f32> {
        rate: start.rate.cast(),
        ..BodyState::at_rest(Pose::new(
            Vector3::zeros(),
            Rotation::exp(&start.pose.rotation.log().cast()),
        ))
    };
    let body = Body::new(1.0, inertia);
    for _ in 0..10_000 {
        motion = body.step(&motion, 0.001, |_| Wrench::none());
    }
    let known = top(&start, 0.5, 0.1, 10.0);
    let off = (motion.pose.rotation.matrix().cast::<f64>() - known.matrix()).norm();
    println!("f32: off by {off} after 10 000 steps");
    assert!(off < 2e-3, "{off}");
}

/// The state as a vector, as a planner needs it, and a wrench. For any number.
fn next<T: Number<f64>>(x: &SVector<T, 18>) -> [Vector3<T>; 4] {
    let part = |i| x.fixed_rows::<3>(i).into_owned();
    let motion = BodyState {
        pose: Pose::new(part(0), Rotation::exp(&part(3))),
        velocity: part(6),
        rate: part(9),
    };
    let body = Body::new(2.0, skewed()).with_gravity(Vector3::new(0.0, 0.0, -9.81));
    let end = body.step(&motion, 0.05, |motion| {
        let wind = windy(motion);
        Wrench {
            force: wind.force + part(12),
            torque: wind.torque + part(15),
        }
    });
    [
        end.pose.position,
        end.pose.rotation.log(),
        end.velocity,
        end.rate,
    ]
}

#[test]
fn slopes_agree_with_small_differences() {
    let mut rng = Rng(21);
    for i in 0..200 {
        // At rest and not turned too, where an angle has no direction.
        let x = if i == 0 {
            SVector::zeros()
        } else {
            rng.vector::<18>(2.5)
        };
        let exact = next(&SVector::from(Slope::<f64, 18>::inputs(x.into())));
        let small = 1e-5;
        for column in 0..18 {
            let mut change = SVector::<f64, 18>::zeros();
            change[column] = small;
            let (ahead, behind) = (next(&(x + change)), next(&(x - change)));
            for part in 0..4 {
                let seen = (ahead[part] - behind[part]) / (2.0 * small);
                let claimed = exact[part].map(|x| x.slopes[column]);
                assert!((seen - claimed).norm() < 1e-7, "{i} {seen} {claimed}");
            }
        }
    }
}

#[test]
fn a_motion_is_a_state_for_a_filter() {
    let mut rng = Rng(22);
    let step = |rng: &mut Rng| {
        let mut step = rng.vector::<12>(3.0);
        let angle = rng.angle();
        step.fixed_rows_mut::<3>(3)
            .copy_from(&rng.vector::<3>(angle));
        step
    };
    let mut x = turning(Vector3::zeros());
    for i in 0..1_000 {
        let a = step(&mut rng);
        let y = x.plus(&step(&mut rng));
        assert!(x.minus(&x).norm() < 1e-13);
        assert!((x.plus(&a).minus(&x) - a).norm() < 1e-11);
        assert!(x.plus(&y.minus(&x)).minus(&y).norm() < 1e-11);

        let (there, small) = (x.plus(&a), 1e-5);
        let seen = SMatrix::<f64, 12, 12>::from_fn(|row, column| {
            let mut change = SVector::zeros();
            change[column] = small;
            let (ahead, behind) = (x.plus(&change).plus(&a), x.plus(&-change).plus(&a));
            (ahead.minus(&there)[row] - behind.minus(&there)[row]) / (2.0 * small)
        });
        assert!((x.transport(&a) - seen).norm() < 1e-6, "{seen}");
        x = if i % 10 == 0 {
            turning(Vector3::zeros())
        } else {
            y
        };

        let mut bad = a;
        bad[i % 12] = f64::NAN;
        assert!(x.plus(&bad).minus(&x).iter().any(|x| x.is_nan()));
    }
}

#[test]
fn bodies_that_cannot_be_are_refused() {
    let good = Matrix3::identity();
    let mut lopsided = good;
    lopsided[(0, 1)] = 0.1;
    let refused = |mass: f64, inertia: Matrix3<f64>| {
        std::panic::catch_unwind(|| Body::new(mass, inertia)).is_err()
    };
    assert!(!refused(1.0, good) && !refused(1.0, skewed()));
    for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(refused(mass, good), "{mass}");
    }
    let flat = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, 0.0));
    for inertia in [lopsided, -good, flat, good * f64::NAN, good * f64::INFINITY] {
        assert!(refused(1.0, inertia), "{inertia}");
    }
}
