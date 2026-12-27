//! A simulated drone takes off, flies through three gates, and lands. It only knows what its own cheap sensors tell: `cargo run --release --example drone`.
//!
//! What runs on the drone is all from Trimline: `AttitudeFilter` on the ground, `LearningNavigator` in the air, `Flight`, `Pointing` and `Mixer`.

mod flight;

use flight::{Conditions, rms};
use trimline_lab::receiver::Receiver;

fn main() {
    let windy = Conditions {
        receiver: Receiver::PRECISE,
        wind: [3.0, -2.0],
        gusts: 1.0,
        hidden: None,
        feels_air: true,
        has_barometer: true,
        seed: 1,
    };
    let (sights, landing) = flight::run(&windy);
    println!(
        "   time   wanted: east, north, up      was off by   believed to be off by   speed   leans"
    );
    for sight in sights.iter().step_by(100) {
        let [x, y, z] = sight.wanted.into();
        println!(
            "{:>5.1} s {x:>8.1} {y:>8.1} {z:>8.1} m {:>12.2} m {:>21.2} m {:>4.1} m/s {:>5.0}°",
            sight.time,
            (sight.position - sight.wanted).norm(),
            (sight.believed - sight.wanted).norm(),
            sight.speed,
            sight.lean.to_degrees(),
        );
    }
    let off = rms(sights.iter().map(|s| (s.position - s.wanted).norm()));
    println!("Off by {off:.2} m (RMS).");
    let [x, y, _] = landing.position.into();
    if landing.is_noticed && landing.speed < 0.01 && landing.lean < 0.02 {
        println!("Landed {:.2} m from where it began.", x.hypot(y));
    } else {
        println!("That was no good landing: {landing:?}");
    }
}
