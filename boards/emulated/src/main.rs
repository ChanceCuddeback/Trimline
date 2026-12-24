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
    guidance::{LineFollower, Pace, Path, PathFollower},
    nalgebra::{Vector2, Vector3, Vector6},
    skeg::{Controller, Elapsed},
    trajectory::{Limits, Line, Motion, Quintic, Trajectory},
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

    guidance(&turns);

    debug::exit(EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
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
    let ends = places.map(|place| Motion {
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
    let mut follower = LineFollower::new(origin, places[63], pace);
    cost("LineFollower::step", |i| {
        follower.step(&ends[i].position, time)
    });
}
