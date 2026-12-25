//! Keeps a platform level while somebody tilts what it stands on: `cargo run --release --features surf --example gimbal`.
//!
//! A cheap motion sensor on the platform, Trimline's attitude filter, a small controller and two motors, as riders of Surf.
//! On a real gimbal, the riders and the math would be the same. Only [`Imu`](trimline::imu::Imu) and torques would come
//! from and go to drivers instead.

mod rig;

fn main() {
    println!("   time   base   platform   believed");
    // Once per second.
    for moment in rig::run(20, true).iter().step_by(200) {
        println!(
            "{:>5.0} s {:>5.1}° {:>9.2}° {:>9.2}°",
            moment.time, moment.base, moment.platform, moment.believed
        );
    }
}
