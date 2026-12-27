//! Counts what the math costs on an emulated Cortex-M4F.
#![no_std]
#![no_main]

use core::{hint::black_box, panic::PanicInfo};

use cortex_m::peripheral::{SYST, syst::SystClkSource};
use cortex_m_rt::entry;
use cortex_m_semihosting::{
    debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
    hprintln,
};
use trimline::{
    Heading, Manifold, PlanarPose, Pose, Rotation,
    attitude::{AttitudeFilter, Noise},
    body::{Body, BodyState, Wrench},
    flight::{Flight, Flying, Goal},
    guidance::{LegFollower, Pace, Path, PathFollower},
    imu::Imu,
    nalgebra::{Matrix3, Vector2, Vector3, Vector6},
    navigation::{
        Air, Aligner, BarometerErrors, Fix, Geodetic, LearningNavigator, NavigationState,
        Navigator, Noise as MotionNoise, SensorErrors, Uncertainty,
    },
    pointing::{Pointing, Slew, Target, Tracking, aim},
    rotors::{Mixer, Rotors},
    skeg::{Controller, Elapsed},
    trajectory::{Limits, Line, Moment, Quintic, Trajectory},
};

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hprintln!("{}", info);
    debug::exit(EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}

/// How many instructions something takes, over 64 inputs.
fn cost<T>(what: &str, mut work: impl FnMut(usize) -> T) {
    let (mut total, mut most) = (0, 0);
    for i in 0..64 {
        let count = count(|| work(black_box(i)));
        total += count;
        most = most.max(count);
    }
    print(total / 64, most, what);
}

/// How far the timer gets during one call. The emulated processor takes 32 ns for each instruction, and its timer counts with 25 MHz. So a count is
/// 1.25 instructions.
fn count<T>(work: impl FnOnce() -> T) -> u32 {
    let start = SYST::get_current();
    black_box(work());
    start.wrapping_sub(SYST::get_current()) & 0x00FF_FFFF
}

fn print(usual: u32, most: u32, what: &str) {
    let (usual, most) = (usual * 10 / 8, most * 10 / 8);
    hprintln!("{:>7} instructions, {:>7} at most: {}", usual, most, what);
}

#[entry]
fn main() -> ! {
    let mut timer = cortex_m::Peripherals::take()
        .expect("nobody else took them")
        .SYST;
    timer.set_clock_source(SystClkSource::Core);
    timer.set_reload(0x00FF_FFFF);
    timer.clear_current();
    timer.enable_counter();

    if cfg!(feature = "large") {
        learning::<27, 8>();
    } else {
        everything();
    }
    debug::exit(EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
}

/// All that fits into 128 KB.
#[inline(never)]
fn everything() {
    // From small turns to large ones.
    let turns: [Vector3<f32>; 64] =
        core::array::from_fn(|i| Vector3::new(0.7, -0.4, 0.55) * ((i + 1) as f32 / 25.0));
    let steps: [Vector6<f32>; 64] = core::array::from_fn(|i| {
        let (movement, turn) = (turns[63 - i], turns[i]);
        Vector6::from_fn(|k, _| if k < 3 { movement[k] } else { turn[k - 3] })
    });
    let rotations = turns.map(|turn| Rotation::exp(&turn));
    let poses = steps.map(|step| Pose::exp(&step));

    hprintln!("Rotation");
    cost("exp", |i| Rotation::exp(&turns[i]));
    cost("log", |i| rotations[i].log());
    cost("right_jacobian", |i| Rotation::right_jacobian(&turns[i]));
    cost("right_jacobian_inverse", |i| {
        Rotation::right_jacobian_inverse(&turns[i])
    });
    cost("product", |i| rotations[i] * rotations[63 - i]);
    cost("act", |i| rotations[i].act(&turns[63 - i]));
    cost("plus", |i| rotations[i].plus(&turns[63 - i]));
    cost("minus", |i| rotations[i].minus(&rotations[63 - i]));
    cost("between", |i| Rotation::between(&turns[i], &turns[63 - i]));

    hprintln!("Pose");
    cost("exp", |i| Pose::exp(&steps[i]));
    cost("log", |i| poses[i].log());
    cost("right_jacobian", |i| Pose::right_jacobian(&steps[i]));
    cost("right_jacobian_inverse", |i| {
        Pose::right_jacobian_inverse(&steps[i])
    });
    cost("product", |i| poses[i] * poses[63 - i]);
    cost("act", |i| poses[i].act(&turns[63 - i]));
    cost("plus", |i| poses[i].plus(&steps[63 - i]));
    cost("minus", |i| poses[i].minus(&poses[63 - i]));

    hprintln!("AttitudeFilter");
    let mut filter = AttitudeFilter::new(Noise::default());
    // So that it has noticed that the board lies still, and learns from that.
    let still = Imu::from_dps_and_g([0.0; 3], [0.1, 0.0, 1.0]);
    for _ in 0..200 {
        filter.step(&still, Elapsed::seconds(0.005));
    }
    cost("step, at rest", |_| {
        filter.step(&still, Elapsed::seconds(0.005))
    });
    cost("step, in motion", |i| {
        let gyro = [turns[i].x, turns[i].y, turns[i].z];
        filter.step(
            &Imu::from_dps_and_g(gyro, [0.1, 0.0, 1.0]),
            Elapsed::seconds(0.005),
        )
    });
    navigation::<15>();
    navigation::<21>();
    navigation::<27>();
    learning::<15, 8>();
    learning::<18, 8>();
    learning::<19, 10>();
    extras();
    alignment();
    bodies(&turns, &poses);
    guidance(&turns);
    flight(&turns);
}

/// From where a drone should be to what its motors should do.
#[inline(never)]
fn flight(turns: &[Vector3<f32>; 64]) {
    hprintln!("Flight");
    let mut flight = Flight::new(1.0_f32, 2.0, 1.0)
        .with_limits([1.0, 20.0], 0.8)
        .with_integral(0.4, 3.0);
    cost("Flight::step", |i| {
        let mut motion = BodyState::at_rest(Pose::new(turns[i], Rotation::identity()));
        motion.velocity = turns[63 - i];
        let goal = Goal {
            jerk: turns[63 - i],
            ..Goal::hold(Vector3::zeros(), 0.5)
        };
        flight.step(&Flying { goal, motion }, Elapsed::seconds(0.01))
    });
    let four = Mixer::new(&Rotors::<f32, 4>::ring(0.12, 0.785, 0.015, [0.1, 5.0]));
    let eight = Mixer::new(&Rotors::<f32, 8>::ring(0.12, 0.0, 0.015, [0.1, 2.5]));
    let (easy, hard) = (0.05, 0.6);
    cost("Mixer::mix, 4 rotors", |i| {
        four.mix(9.8, &(turns[i] * easy))
    });
    cost("the same at their limits", |i| {
        four.mix(18.0, &(turns[i] * hard))
    });
    cost("Mixer::mix, 8 rotors", |i| {
        eight.mix(9.8, &(turns[i] * easy))
    });
    cost("the same at their limits", |i| {
        eight.mix(18.0, &(turns[i] * hard))
    });
}

/// A motion sensor at 1000 readings per second together with a satellite receiver.
#[inline(never)]
fn navigation<const N: usize>() {
    hprintln!("Navigator with {} errors", N);
    let place = Geodetic {
        latitude: 0.58,
        longitude: -1.95,
        height: 340.0,
    };
    let start = NavigationState {
        position: place.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: place.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator =
        Navigator::<f32, N>::new(MotionNoise::default(), start, &Uncertainty::default());
    let reading = Imu::from_dps_and_g([10.0, -5.0, 20.0], [0.1, 0.2, 1.0]);
    let fix = Fix::new(place.to_ecef(), Vector3::zeros(), 1.5, 3.0, 0.1);
    for _ in 0..300 {
        navigator.step(&reading, Elapsed::seconds(0.001));
    }
    cost("step", |_| {
        navigator.step(&reading, Elapsed::seconds(0.001)).is_some()
    });
    cost("receive, 0.1 s late", |_| {
        navigator.receive(&fix, 0.1).is_some()
    });
    hprintln!("{:>7} bytes", size_of::<Navigator<f32, N>>());
}

/// The same, but it finds out by itself how noisy the sensors are.
#[inline(never)]
fn learning<const N: usize, const S: usize>() {
    hprintln!("LearningNavigator with {} errors", N);
    let place = Geodetic {
        latitude: 0.58,
        longitude: -1.95,
        height: 340.0,
    };
    let start = NavigationState {
        position: place.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: place.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = LearningNavigator::<f32, N, S>::new(start, &Uncertainty::default());
    let reading = Imu::from_dps_and_g([10.0, -5.0, 20.0], [0.1, 0.2, 1.0]);
    let fix = Fix::new(place.to_ecef(), Vector3::zeros(), 1.5, 3.0, 0.1);
    for _ in 0..300 {
        navigator.step(&reading, Elapsed::seconds(0.001));
    }
    cost("step", |_| {
        navigator.step(&reading, Elapsed::seconds(0.001)).is_some()
    });
    cost("receive, 0.1 s late", |_| {
        navigator.receive(&fix, 0.1).is_some()
    });
    hprintln!("{:>7} bytes", size_of::<LearningNavigator<f32, N, S>>());
}

/// To feel the resistance of the air and its pressure. Both need some time since the last call, and that is not counted.
#[inline(never)]
fn extras() {
    let place = Geodetic {
        latitude: 0.58,
        longitude: -1.95,
        height: 340.0,
    };
    let start = NavigationState {
        position: place.to_ecef(),
        velocity: Vector3::zeros(),
        orientation: place.level(),
        sensor: SensorErrors::none(),
        air: Air::still(),
        barometer: BarometerErrors::none(),
    };
    let mut navigator = LearningNavigator::<f32, 19, 10>::new(start, &Uncertainty::default());
    let reading = Imu::from_dps_and_g([1.0, -0.5, 2.0], [0.0, 0.01, 1.0]);
    let [mut air, mut added, mut used] = [Costs::default(); 3];
    for _ in 0..64 {
        for i in 1..=200 {
            navigator.step(&reading, Elapsed::seconds(0.001));
            if i % 20 != 0 {
                continue;
            }
            let mut is_used = false;
            let cost = count(|| is_used = navigator.feel_pressure(97_300.0).is_some());
            if is_used {
                used.add(cost);
            } else {
                added.add(cost);
            }
        }
        air.add(count(|| {
            navigator
                .feel_air()
                .expect("0.2 s have passed since the last time")
        }));
    }
    air.print("feel_air, 19 errors");
    added.print("feel_pressure, adding");
    used.print("feel_pressure, correcting");
}

/// The average and the largest of some costs.
#[derive(Clone, Copy, Default)]
struct Costs {
    total: u32,
    count: u32,
    most: u32,
}

impl Costs {
    fn add(&mut self, cost: u32) {
        self.total += cost;
        self.count += 1;
        self.most = self.most.max(cost);
    }

    fn print(&self, what: &str) {
        print(self.total / self.count, self.most, what);
    }
}

/// Finding the first orientation, while it speeds up and brakes.
#[inline(never)]
fn alignment() {
    hprintln!("Aligner");
    let place = Geodetic {
        latitude: 0.58,
        longitude: -1.95,
        height: 340.0,
    };
    let mut aligner = Aligner::<f32>::new(
        MotionNoise::default(),
        SensorErrors::none(),
        Uncertainty::default(),
    );
    let push = |i: usize| if (i / 16) % 2 == 0 { 0.2 } else { -0.2 };
    cost("add", |i| {
        aligner.add(
            &Imu::from_dps_and_g([10.0, -5.0, 20.0], [push(i), 0.1, 1.0]),
            0.005,
        )
    });
    cost("receive", |i| {
        for _ in 0..4 {
            aligner.add(
                &Imu::from_dps_and_g([10.0, -5.0, 20.0], [push(i), 0.1, 1.0]),
                0.005,
            );
        }
        let velocity = Vector3::new(push(i), 0.3, push(i + 8));
        aligner
            .receive(&Fix::new(place.to_ecef(), velocity, 1.5, 3.0, 0.1), 0.0)
            .is_some()
    });
    hprintln!("{:>7} bytes", size_of::<Aligner<f32>>());
}

/// Trajectories, paths and followers, between places that are a few m apart.
fn guidance(places: &[Vector3<f32>; 64]) {
    hprintln!("Trajectories in 3D");
    let limits = Limits {
        speed: 1.0,
        acceleration: 2.0,
        jerk: 10.0,
    };
    let origin = Vector3::zeros();
    cost("Line::new", |i| Line::new(origin, places[i], &limits));
    let line = Line::new(origin, places[63], &limits).expect("it is finite");
    // Over the whole time.
    let part = |i: usize| i as f32 / 63.0;
    cost("Line::sample", |i| line.sample(part(i) * line.duration()));
    let ends = places.map(|place| Moment {
        position: place,
        velocity: place,
        acceleration: place,
    });
    cost("Quintic::new", |i| {
        Quintic::new(&ends[i], &ends[63 - i], 2.0)
    });
    let quintic = Quintic::new(&ends[0], &ends[63], 2.0).expect("it is finite");
    cost("Quintic::sample", |i| quintic.sample(part(i) * 2.0));

    hprintln!("Paths and followers");
    let poses: [PlanarPose<f32>; 64] = core::array::from_fn(|i| {
        let place = places[i * 29 % 64];
        PlanarPose::new(
            Vector2::new(place[0], place[1]) * 3.0,
            Heading::exp(i as f32),
        )
    });
    cost("Path::dubins", |i| {
        Path::dubins(&poses[i], &poses[63 - i], 1.0)
    });
    let path = Path::dubins(&poses[1], &poses[62], 1.0).expect("it is finite");
    cost("Path::closest, 3 parts", |i| {
        path.closest(&poses[i].position)
    });
    let pace = Pace {
        speed: 1.0,
        lookahead: 0.5,
        braking: 1.0,
    };
    let time = Elapsed::seconds(0.01);
    let mut follower = PathFollower::new(path, pace, 2.0);
    // Along the path, a bit next to it.
    let aside = PlanarPose::new(Vector2::new(0.0, 0.1), Heading::exp(0.1));
    let near: [PlanarPose<f32>; 64] =
        core::array::from_fn(|i| path.pose_at(part(i) * path.length()) * aside);
    cost("PathFollower::step, 3 parts", |i| {
        follower.step(&near[i], time)
    });
    let mut follower = LegFollower::new(origin, places[63], pace);
    cost("LegFollower::step", |i| {
        follower.step(&ends[i].position, time)
    });
}

/// Rigid bodies, and the control of how they are turned.
fn bodies(turns: &[Vector3<f32>; 64], poses: &[Pose<f32>; 64]) {
    let inertia = Matrix3::new(0.03, 0.001, 0.0, 0.001, 0.02, 0.002, 0.0, 0.002, 0.045);
    let motions: [BodyState<f32>; 64] = core::array::from_fn(|i| BodyState {
        pose: poses[i],
        velocity: turns[63 - i],
        rate: turns[i],
    });

    hprintln!("Body");
    let body = Body::new(1.2, inertia).with_gravity(Vector3::new(0.0, 0.0, -9.81));
    cost("step", |i| {
        body.step(&motions[i], 0.01, |_| Wrench {
            force: turns[i],
            torque: turns[63 - i],
        })
    });

    hprintln!("Pointing");
    let control = Pointing::new(inertia, 5.0, 1.0).with_limits(Vector3::repeat(1.0));
    cost("command", |i| {
        control.command(&Tracking {
            target: Target {
                rotation: poses[63 - i].rotation,
                rate: turns[63 - i],
                acceleration: turns[i],
            },
            rotation: motions[i].pose.rotation,
            rate: motions[i].rate,
        })
    });
    cost("aim", |i| {
        aim(&poses[i].rotation, &turns[i], &turns[63 - i])
    });
    cost("Slew::new", |i| {
        Slew::new(&poses[i].rotation, &poses[63 - i].rotation, 1.0, 2.0)
    });
    let slew = Slew::new(&poses[0].rotation, &poses[63].rotation, 1.0, 2.0)
        .expect("both rotations are finite");
    cost("Slew::at", |i| slew.at(i as f32 * slew.duration() / 63.0));
}
