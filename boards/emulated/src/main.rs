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
use helicoid::{LieGroup, SE3, SO3, SO3Tangent};
use helicoid_linalg::Vector;
use nalgebra::{UnitQuaternion, Vector3};
use trimline::Rotation;

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hprintln!("{}", info);
    debug::exit(EXIT_FAILURE);
    loop {}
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
    let mut timer = cortex_m::Peripherals::take().unwrap().SYST;
    timer.set_clock_source(SystClkSource::Core);
    timer.set_reload(0x00FF_FFFF);
    timer.clear_current();
    timer.enable_counter();

    let turns: [Vector3<f32>; 64] =
        core::array::from_fn(|i| Vector3::new(0.7, -0.4, 0.55) * ((i + 1) as f32 / 25.0));
    let small: [Vector3<f32>; 64] = core::array::from_fn(|i| turns[i] * 0.01);
    let theirs = |t: &Vector3<f32>| SO3Tangent { phi: Vector([t[0], t[1], t[2]]) };

    hprintln!("ours:");
    let ours: [Rotation<f32>; 64] = core::array::from_fn(|i| Rotation::exp(&turns[i]));
    cost("exp", |i| Rotation::exp(&turns[i]));
    cost("exp of a small turn", |i| Rotation::exp(&small[i]));
    cost("log", |i| ours[i].log());
    cost("right Jacobian", |i| Rotation::right_jacobian(&turns[i]));
    cost("its inverse", |i| Rotation::right_jacobian_inverse(&turns[i]));
    cost("one after the other", |i| ours[i] * ours[63 - i]);
    cost("a vector", |i| ours[i].act(&turns[63 - i]));

    hprintln!("helicoid:");
    let h: [SO3<f32>; 64] = core::array::from_fn(|i| SO3::exp(&theirs(&turns[i])));
    cost("exp", |i| SO3::exp(&theirs(&turns[i])));
    cost("exp of a small turn", |i| SO3::exp(&theirs(&small[i])));
    cost("log", |i| h[i].log());
    cost("right Jacobian", |i| SO3::jr(&theirs(&turns[i])));
    cost("its inverse", |i| SO3::jr_inv(&theirs(&turns[i])));
    cost("one after the other", |i| h[i] * h[63 - i]);
    cost("a vector", |i| h[i] * theirs(&turns[63 - i]).phi);
    let poses: [SE3<f32>; 64] =
        core::array::from_fn(|i| SE3::from_rt(h[i], theirs(&turns[63 - i]).phi));
    cost("log of a pose", |i| poses[i].log());

    hprintln!("nalgebra:");
    let n: [UnitQuaternion<f32>; 64] =
        core::array::from_fn(|i| UnitQuaternion::from_scaled_axis(turns[i]));
    cost("exp", |i| UnitQuaternion::from_scaled_axis(turns[i]));
    cost("log", |i| n[i].scaled_axis());
    cost("one after the other", |i| n[i] * n[63 - i]);
    cost("a vector", |i| n[i] * turns[63 - i]);

    debug::exit(EXIT_SUCCESS);
    loop {}
}
