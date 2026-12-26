//! Flying: against formulas, and with a simulated body whose rotors do what they are told.

use std::f64::consts::FRAC_PI_4;

use trimline::{
    Manifold, Pose, Rotation,
    body::{Body, BodyState, Wrench},
    flight::{Flight, Flying, Goal, Push},
    imu::GRAVITY,
    nalgebra::{Matrix3, SVector, Vector3},
    pointing::{Pointing, Tracking},
    rotors::{Drag, Mixer, Rotors},
    skeg::{
        Controller, Elapsed,
        real::{Real, real},
    },
    trajectory::{Chain, Limits, Line, Moment, Quintic, Trajectory},
};

const MASS: f64 = 1.3;
const DT: f64 = 0.002;

fn inertia() -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(0.007, 0.008, 0.012))
}

fn body() -> Body<f64> {
    Body::new(MASS, inertia()).with_gravity(Vector3::new(0.0, 0.0, -GRAVITY))
}

/// A steady circle that climbs, at a speed at which the air matters.
struct Spiral {
    radius: f64,
    rate: f64,
    climb: f64,
}

impl Trajectory<f64, 3> for Spiral {
    fn duration(&self) -> f64 {
        f64::INFINITY
    }

    fn sample(&self, time: f64) -> Option<Moment<f64, 3>> {
        let (sin, cos) = (self.rate * time).sin_cos();
        let (r, w) = (self.radius, self.rate);
        Some(Moment {
            position: Vector3::new(r * cos, r * sin, self.climb * time),
            velocity: Vector3::new(-r * w * sin, r * w * cos, self.climb),
            acceleration: Vector3::new(-r * w * w * cos, -r * w * w * sin, 0.0),
        })
    }

    fn jerk(&self, time: f64) -> Option<SVector<f64, 3>> {
        let (sin, cos) = (self.rate * time).sin_cos();
        Some(Vector3::new(sin, -cos, 0.0) * (self.radius * self.rate.powi(3)))
    }
}

/// A body that is turned as it should be at once, so that only `Flight` matters.
fn fly_ideally(
    flight: &mut Flight<f64>,
    start: BodyState<f64>,
    seconds: f64,
    goal: impl Fn(f64) -> Goal<f64>,
    outside: impl Fn(&BodyState<f64>) -> Vector3<f64>,
    mut watch: impl FnMut(f64, &BodyState<f64>, &Push<f64>),
) -> BodyState<f64> {
    let mut motion = start;
    let steps = (seconds / DT).round() as u32;
    for i in 0..steps {
        let time = f64::from(i) * DT;
        let flying = |motion| Flying {
            goal: goal(time),
            motion,
        };
        // Turn first, and then push as it is right for that.
        let mut unused = *flight;
        let first = unused.step(&flying(motion), Elapsed::seconds(DT)).unwrap();
        motion.pose.rotation = first.target.rotation;
        motion.rate = first.target.rate;
        let push = flight.step(&flying(motion), Elapsed::seconds(DT)).unwrap();
        watch(time, &motion, &push);
        motion = body().step(&motion, DT, |now| Wrench {
            force: Vector3::z() * push.thrust + now.pose.rotation.inverse().act(&outside(now)),
            torque: Vector3::zeros(),
        });
    }
    motion
}

fn at(x: f64, y: f64, z: f64) -> BodyState<f64> {
    BodyState::at_rest(Pose::new(Vector3::new(x, y, z), Rotation::identity()))
}

#[test]
fn an_error_shrinks_like_a_spring_with_a_damper() {
    // Close enough that no limit matters. With a damping of 1, the error is `(1 + b t) exp(-b t)` of the first one.
    let bandwidth = 2.0;
    let mut flight = Flight::new(MASS, bandwidth, 1.0);
    let first = Vector3::new(0.3, -0.2, 0.25);
    let start = at(first.x, first.y, first.z);
    let mut worst = 0.0_f64;
    fly_ideally(
        &mut flight,
        start,
        4.0,
        |_| Goal::hold(Vector3::zeros(), 0.7),
        |_| Vector3::zeros(),
        |time, motion, _| {
            let left = (1.0 + bandwidth * time) * (-bandwidth * time).exp();
            worst = worst.max((motion.pose.position - first * left).norm());
        },
    );
    // The commands only change every 2 ms.
    assert!(worst < 2e-3, "{worst}");
}

#[test]
fn it_follows_a_fast_spiral_without_an_error_if_it_knows_the_air() {
    let drag = Drag {
        across: 0.5,
        along: 0.1,
    };
    // 10 m/s, and 1.7 g to the side.
    let way = Spiral {
        radius: 6.0,
        rate: 10.0 / 6.0,
        climb: 1.0,
    };
    let start = way.sample(0.0).unwrap();
    let start = BodyState {
        velocity: start.velocity,
        ..at(start.position.x, start.position.y, start.position.z)
    };
    let error = |flight: Flight<f64>| {
        let mut flight = flight.with_limits([1.0, 40.0], 1.4);
        let mut worst = 0.0_f64;
        fly_ideally(
            &mut flight,
            start,
            8.0,
            |time| Goal::along(&way, time, 0.4).unwrap(),
            |now| {
                let back = now.pose.rotation.inverse();
                now.pose.rotation.act(&drag.force(&back.act(&now.velocity)))
            },
            |time, motion, _| {
                let wanted = way.sample(time).unwrap().position;
                worst = worst.max((motion.pose.position - wanted).norm());
            },
        );
        worst
    };
    let flight = Flight::new(MASS, 3.0, 1.0);
    let (knows, does_not) = (error(flight.with_drag(drag)), error(flight));
    assert!(knows < 0.02, "{knows}");
    assert!(does_not > 0.3, "{does_not}");
}

#[test]
fn it_tells_how_fast_the_target_turns() {
    // Compared to how the target really changes, for a curve in space and a heading that turns as well.
    let way = Quintic::new(
        &Moment {
            position: Vector3::zeros(),
            velocity: Vector3::new(4.0, 0.0, 1.0),
            acceleration: Vector3::new(0.0, 5.0, 0.0),
        },
        &Moment {
            position: Vector3::new(4.0, 6.0, 1.0),
            velocity: Vector3::new(-2.0, 5.0, -1.0),
            acceleration: Vector3::new(-3.0, 0.0, 4.0),
        },
        1.6,
    )
    .unwrap();
    let mut flight = Flight::new(MASS, 3.0, 1.0)
        .with_limits([0.1, 100.0], 1.5)
        .with_drag(Drag {
            across: 0.4,
            along: 0.0,
        });
    let mut target = |time: f64| {
        let heading = 0.3 + 1.5 * time;
        let goal = Goal {
            turning: 1.5,
            ..Goal::along(&way, time, heading).unwrap()
        };
        // It is where it should be, so only the trajectory counts.
        let moment = way.sample(time).unwrap();
        let mut motion = at(moment.position.x, moment.position.y, moment.position.z);
        motion.velocity = moment.velocity;
        flight
            .step(&Flying { goal, motion }, Elapsed::seconds(0.0))
            .unwrap()
            .target
    };
    let mut fastest = 0.0_f64;
    for i in 1..16 {
        let time = 0.1 * f64::from(i);
        let step = 1e-5;
        let (before, now, after) = (target(time - step), target(time), target(time + step));
        let truth = after.rotation.minus(&before.rotation) / (2.0 * step);
        assert!(
            (now.rate - truth).norm() < 1e-4,
            "{time}: {} {truth}",
            now.rate
        );
        fastest = fastest.max(truth.norm());
    }
    assert!(fastest > 3.0);
}

#[test]
fn the_heading_is_where_x_points_on_a_map() {
    let mut flight = Flight::new(MASS, 3.0, 1.0).with_limits([1.0, 60.0], 1.4);
    for heading in [-3.0, -1.0, 0.0, 0.5, 2.0] {
        let goal = Goal {
            acceleration: Vector3::new(15.0, -8.0, 3.0),
            ..Goal::hold(Vector3::zeros(), heading)
        };
        let motion = at(0.0, 0.0, 0.0);
        let push = flight
            .step(&Flying { goal, motion }, Elapsed::seconds(0.0))
            .unwrap();
        let x = push.target.rotation.act(&Vector3::x());
        assert!((x.y.atan2(x.x) - heading).abs() < 1e-9);
        let z = push.target.rotation.act(&Vector3::z());
        let force = Vector3::new(15.0, -8.0, 3.0 + GRAVITY);
        assert!(z.cross(&force.normalize()).norm() < 1e-9);
    }
}

#[test]
fn the_integral_takes_away_a_steady_wind_and_a_wrong_mass() {
    let wind = Vector3::new(1.5, -0.8, 0.0);
    let hold = |flight: Flight<f64>| {
        let mut flight = flight;
        let end = fly_ideally(
            &mut flight,
            at(0.0, 0.0, 0.0),
            25.0,
            |_| Goal::hold(Vector3::zeros(), 0.0),
            |_| wind,
            |_, _, _| {},
        );
        (end.pose.position, flight.state())
    };
    // It believes to weigh 10 % more.
    let flight = Flight::new(MASS * 1.1, 2.0, 1.0);
    let (without, _) = hold(flight);
    // What is left is what the spring needs to push back.
    let truth = (wind + Vector3::z() * (0.1 * MASS * GRAVITY)) / (1.1 * MASS * 4.0);
    assert!((without - truth).norm() < 1e-3, "{without} {truth}");
    let (with, sum) = hold(flight.with_integral(0.5, 5.0));
    assert!(with.norm() < 1e-3, "{with}");
    assert!((sum + truth * 4.0).norm() < 0.01, "{sum}");
}

#[test]
fn at_its_limits_it_keeps_its_height_first() {
    let (least, most, lean) = (2.0, 20.0, 0.6);
    let mut flight = Flight::new(MASS, 3.0, 1.0)
        .with_limits([least, most], lean)
        .with_integral(0.6, 3.0);
    let mut push = |goal, motion| {
        flight
            .step(&Flying { goal, motion }, Elapsed::seconds(0.01))
            .unwrap()
    };
    let start = at(0.0, 0.0, 0.0);
    // Far away to the side: as much as it may lean, and no less height for that.
    let sideways = push(Goal::hold(Vector3::new(100.0, 0.0, 0.0), 0.0), start);
    let z = sideways.target.rotation.act(&Vector3::z());
    assert!((z.z.acos() - lean).abs() < 1e-9 && z.y.abs() < 1e-9);
    assert!(sideways.target.rate.norm() < 1e-12);
    let mut leaning = start;
    leaning.pose.rotation = sideways.target.rotation;
    let there = push(Goal::hold(Vector3::new(100.0, 0.0, 0.0), 0.0), leaning);
    assert!((there.thrust * z.z - MASS * GRAVITY).abs() < 1e-6);
    // Far below and to the side: it still pushes a bit, so that it can turn.
    let down = push(Goal::hold(Vector3::new(50.0, 0.0, -100.0), 0.0), start);
    assert!((down.thrust - least).abs() < 1e-9);
    // Far above: all of the thrust.
    let up = push(Goal::hold(Vector3::new(50.0, 0.0, 100.0), 0.0), start);
    assert!((up.thrust - most).abs() < 1e-9);
    assert!(up.target.rotation.log().norm() < 1e-9);
    // It did not learn from what it cannot do.
    assert_eq!(flight.state(), Vector3::zeros());
}

#[test]
fn without_a_place_only_the_velocity_counts() {
    let mut flight = Flight::new(MASS, 2.0, 1.0).with_integral(0.4, 3.0);
    let velocity = Vector3::new(3.0, 1.0, -0.5);
    let end = fly_ideally(
        &mut flight,
        at(5.0, 5.0, 5.0),
        10.0,
        |_| Goal::fly(velocity, 0.0),
        |_| Vector3::new(0.5, 0.0, 0.0),
        |_, _, _| {},
    );
    assert!((end.velocity - velocity).norm() < 0.01, "{}", end.velocity);
}

/// Flies a course with rotors, an attitude that takes its time, and numbers of any kind. The largest error of the position on the way.
fn course<T: Real>(rotors: &Rotors<f64, 8>, broken: Option<usize>) -> f64 {
    let gate = |x: f64, y: f64, z: f64, vx: f64, vy: f64| Moment {
        position: Vector3::new(x, y, z).map(real::<T>),
        velocity: Vector3::new(vx, vy, 0.0).map(real::<T>),
        acceleration: Vector3::zeros(),
    };
    let gates = [
        gate(0.0, 0.0, 1.0, 0.0, 0.0),
        gate(6.0, 0.0, 2.0, 5.0, 2.0),
        gate(8.0, 6.0, 1.5, -2.0, 4.0),
        gate(0.0, 6.0, 1.0, 0.0, 0.0),
    ];
    let mut way = Chain::<Quintic<T, 3>, 3>::new();
    for (pair, seconds) in gates.windows(2).zip([2.0, 1.6, 2.4]) {
        way.push(Quintic::new(&pair[0], &pair[1], real(seconds)).unwrap())
            .unwrap();
    }
    let drag = Drag {
        across: 0.3,
        along: 0.0,
    };
    let narrow = |matrix: Matrix3<f64>| matrix.map(real::<T>);
    let mut flight = Flight::<T>::new(real(MASS), real(3.0), T::one())
        .with_limits([real(2.0), real(28.0)], real(0.9))
        .with_drag(Drag {
            across: real(0.3),
            along: T::zero(),
        });
    let pointing = Pointing::<T>::new(narrow(inertia()), real(20.0), T::one());
    let limits = rotors.limits().map(real::<T>);
    let ring = Rotors::<T, 8>::ring(real(0.15), T::zero(), real(0.015), limits);
    let mut mixer = Mixer::new(&ring);
    if let Some(rotor) = broken {
        mixer = mixer.without(rotor);
    }

    let mut motion = at(0.0, 0.0, 1.0);
    let mut worst = 0.0_f64;
    for i in 0..3500 {
        let time = real::<T>(f64::from(i) * DT);
        let goal = Goal::along(&way, time, T::zero()).unwrap();
        let seen = BodyState {
            pose: Pose::new(
                motion.pose.position.map(real::<T>),
                Rotation::exp(&motion.pose.rotation.log().map(real::<T>)),
            ),
            velocity: motion.velocity.map(real::<T>),
            rate: motion.rate.map(real::<T>),
        };
        let push = flight
            .step(
                &Flying { goal, motion: seen },
                Elapsed {
                    since_last: real(DT),
                    give_or_take: T::zero(),
                },
            )
            .unwrap();
        let torque = pointing
            .command(&Tracking {
                target: push.target,
                rotation: seen.pose.rotation,
                rate: seen.rate,
            })
            .unwrap();
        let thrusts = mixer.mix(push.thrust, &torque).unwrap().thrusts;
        let mut thrusts = thrusts.map(|x| x.to_subset().unwrap());
        if let Some(rotor) = broken {
            thrusts[rotor] = 0.0;
        }
        motion = body().step(&motion, DT, |now| {
            let mut push = rotors.wrench(&thrusts);
            let back = now.pose.rotation.inverse();
            push.force += drag.force(&back.act(&now.velocity));
            push
        });
        let wanted: Vector3<f64> = goal.position.unwrap().map(|x| x.to_subset().unwrap());
        worst = worst.max((motion.pose.position - wanted).norm());
    }
    assert!(motion.velocity.norm() < 0.05, "{}", motion.velocity);
    worst
}

#[test]
fn all_parts_together_fly_a_course() {
    let rotors = Rotors::<f64, 8>::ring(0.15, 0.0, 0.015, [0.1, 4.0]);
    let (double, single) = (course::<f64>(&rotors, None), course::<f32>(&rotors, None));
    assert!(double < 0.03, "{double}");
    assert!((double - single).abs() < 1e-3, "{double} {single}");
    // With seven of its eight motors as well.
    let broken = course::<f32>(&rotors, Some(1));
    assert!(broken < 0.03, "{broken}");
}

#[test]
fn nonsense_changes_nothing() {
    let mut flight = Flight::new(MASS, 2.0, 1.0).with_integral(0.4, 3.0);
    let good = Flying {
        goal: Goal::hold(Vector3::new(0.1, 0.0, 0.0), 0.0),
        motion: at(0.0, 0.0, 0.0),
    };
    flight.step(&good, Elapsed::seconds(0.1)).unwrap();
    let before = flight;
    let mut bad = [good; 5];
    bad[0].goal.heading = f64::NAN;
    bad[1].goal.jerk.x = f64::INFINITY;
    bad[2].motion.velocity.z = f64::NAN;
    bad[3].motion.pose.position.y = f64::NAN;
    bad[4].goal.position = Some(Vector3::repeat(f64::NAN));
    for bad in bad {
        assert!(flight.step(&bad, Elapsed::seconds(0.1)).is_none());
    }
    assert!(flight.step(&good, Elapsed::seconds(-1.0)).is_none());
    assert_eq!(flight, before);
}

#[test]
fn jerk_is_how_the_acceleration_changes() {
    fn check(way: &impl Trajectory<f64, 3>) {
        let step = 1e-6;
        let mut most = 0.0_f64;
        for i in 1..97 {
            let time = way.duration() * (f64::from(i) + 0.137) / 97.3;
            let at = |time| way.sample(time).unwrap().acceleration;
            let truth = (at(time + step) - at(time - step)) / (2.0 * step);
            let jerk = way.jerk(time).unwrap();
            assert!((jerk - truth).norm() < 1e-3, "{time}: {jerk} {truth}");
            most = most.max(jerk.norm());
        }
        assert!(most > 1.0);
        assert_eq!(way.jerk(-1.0).unwrap(), Vector3::zeros());
        assert_eq!(way.jerk(way.duration() + 1.0).unwrap(), Vector3::zeros());
        assert!(way.jerk(f64::NAN).is_none());
    }
    let limits = Limits {
        speed: 3.0,
        acceleration: 4.0,
        jerk: 10.0,
    };
    let (from, to) = (Vector3::zeros(), Vector3::new(3.0, 4.0, 1.0));
    let long = Line::new(from, to, &limits).unwrap();
    let short = Line::new(from, to * 0.1, &limits).unwrap();
    check(&long);
    check(&short);
    let smooth =
        |from, to| Quintic::new(&Moment::at_rest(from), &Moment::at_rest(to), 1.5).unwrap();
    check(&smooth(from, to));
    let mut chain = Chain::<_, 2>::new();
    chain.push(smooth(from, to)).unwrap();
    chain.push(smooth(to, from)).unwrap();
    check(&chain);
}

#[test]
fn a_ring_is_what_you_get_by_hand() {
    let rotors = Rotors::<f64, 4>::ring(0.2, FRAC_PI_4, 0.02, [0.0, 5.0]);
    let arm = 0.2 / 2.0_f64.sqrt();
    // Front left, rear left, rear right, front right.
    let thrusts = SVector::from([1.0, 2.0, 3.0, 4.0]);
    let push = rotors.wrench(&thrusts);
    assert!((push.force - Vector3::new(0.0, 0.0, 10.0)).norm() < 1e-12);
    // What pushes on the left rolls it to the right (+x), and what pushes at the rear pitches it forward (+y).
    let truth = Vector3::new(
        arm * (1.0 + 2.0 - 3.0 - 4.0),
        arm * (-1.0 + 2.0 + 3.0 - 4.0),
        0.02 * (1.0 - 2.0 + 3.0 - 4.0),
    );
    assert!((push.torque - truth).norm() < 1e-12, "{}", push.torque);
}

#[test]
fn the_mixer_gives_up_the_turn_first() {
    let rotors = Rotors::<f32, 4>::ring(0.15, 0.785, 0.015, [0.1, 5.0]);
    let mixer = Mixer::new(&rotors);
    // Possible, so it does just that.
    let torque = Vector3::new(0.2, -0.1, 0.02);
    let easy = mixer.mix(11.0, &torque).unwrap();
    assert!((easy.torque - torque).norm() < 1e-4 && (easy.thrust - 11.0).abs() < 1e-3);
    assert!((rotors.wrench(&easy.thrusts).torque - easy.torque).norm() < 1e-6);
    // Too much of everything.
    let torque = Vector3::new(0.35, 0.0, 0.12);
    let hard = mixer.mix(15.0, &torque).unwrap();
    assert!((hard.torque.x - 0.35).abs() < 0.01, "{}", hard.torque);
    assert!(hard.torque.y.abs() < 0.01 && (hard.thrust - 15.0).abs() < 0.6);
    assert!(hard.torque.z < 0.08);
    assert!(hard.thrusts.iter().all(|x| (0.1..=5.0).contains(x)));
    assert!(mixer.mix(f32::NAN, &torque).is_none());
}

#[test]
fn a_motor_follows_with_a_lag() {
    let motor = trimline::rotors::Propeller {
        lift: 1.5e-6_f64,
        lag: 0.03,
    };
    let speed = motor.speed(4.0);
    assert!((motor.thrust(speed) - 4.0).abs() < 1e-12);
    assert!(motor.speed(-1.0).abs() < 1e-12);
    let after = motor.follow(0.0, speed, 0.03);
    assert!((after / speed - (1.0 - (-1.0_f64).exp())).abs() < 1e-12);
    // Two half steps are the same as a whole one.
    let half = motor.follow(motor.follow(200.0, speed, 0.01), speed, 0.01);
    assert!((half - motor.follow(200.0, speed, 0.02)).abs() < 1e-9);
}
