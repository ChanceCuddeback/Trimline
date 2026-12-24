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
    Manifold, Pose, Rotation,
    attitude::{AttitudeFilter, Noise},
    body::{Body, Motion, Wrench},
    imu::Imu,
    nalgebra::{Matrix3, Vector3, Vector6},
    pointing::{Pointing, Slew, Target, Tracking, aim},
    skeg::{Controller, Elapsed},
};

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hprintln!("{}", info);
    debug::exit(EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}

/// The emulated processor takes 32 ns for each instruction, and its timer counts with 25 MHz. So a count is
/// 1.25 instructions.
fn cost<T>(what: &str, mut work: impl FnMut(usize) -> T) {
    let mut total = 0;
    for i in 0..64 {
        let start = SYST::get_current();
        black_box(work(black_box(i)));
        total += (start.wrapping_sub(SYST::get_current())) & 0x00FF_FFFF;
    }
    hprintln!("{:>7} instructions: {}", total * 10 / 8 / 64, what);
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

    bodies(&turns, &poses);
    hprintln!("AttitudeFilter");
    let mut filter = AttitudeFilter::new(Noise::default());
    cost("step", |i| {
        let gyro = [turns[i].x, turns[i].y, turns[i].z];
        filter.step(
            &Imu::from_dps_and_g(gyro, [0.1, 0.0, 1.0]),
            Elapsed::seconds(0.005),
        )
    });

    debug::exit(EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
}

/// Rigid bodies, and the control of how they are turned.
fn bodies(turns: &[Vector3<f32>; 64], poses: &[Pose<f32>; 64]) {
    let inertia = Matrix3::new(0.03, 0.001, 0.0, 0.001, 0.02, 0.002, 0.0, 0.002, 0.045);
    let motions: [Motion<f32>; 64] = core::array::from_fn(|i| Motion {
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
