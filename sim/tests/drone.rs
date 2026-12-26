//! The drone of the example flies its course under several conditions, on sensors that are different each time.

#[path = "../examples/drone/flight.rs"]
mod flight;

use flight::{Conditions, Sight, rms};
use trimline_lab::receiver::Receiver;

const WINDY: Conditions = Conditions {
    receiver: Receiver::PRECISE,
    wind: [3.0, -2.0],
    gusts: 1.0,
    hidden: None,
    seed: 0,
};

/// How far ten drones are from where they should be: all of the time (RMS), at the worst, and compared to where they believe to be (RMS). In m.
fn fly(conditions: &Conditions) -> [f64; 3] {
    let mut flights: Vec<Vec<Sight>> = vec![];
    for seed in 1..=10 {
        let (sights, landing) = flight::run(&Conditions {
            seed,
            ..*conditions
        });
        // That was no walk: fast, and far from level.
        let most = |what: fn(&Sight) -> f64| sights.iter().map(what).fold(0.0, f64::max);
        assert!(most(|sight| sight.speed) > 6.0 && most(|sight| sight.lean) > 0.4);
        assert!(sights.last().expect("it flew").time > 24.0);
        flights.push(sights);
        // It stands upright, and its motors are off.
        assert!(landing.is_noticed, "{seed}: {landing:?}");
        assert!(
            landing.position.z < 0.07 && landing.lean < 0.02,
            "{seed}: {landing:?}"
        );
        assert!(landing.speed < 0.01, "{seed}: {landing:?}");
    }
    let all = || flights.iter().flatten();
    let off = |sight: &Sight| (sight.position - sight.wanted).norm();
    let result = [
        rms(all().map(off)),
        all().map(off).fold(0.0, f64::max),
        rms(all().map(|sight| (sight.believed - sight.wanted).norm())),
    ];
    println!("{conditions:?}: {result:.2?}");
    result
}

#[test]
fn it_flies_the_course_in_wind() {
    let [off, worst, _] = fly(&WINDY);
    assert!(off < 0.2 && worst < 1.0, "{off} {worst}");
    let calm = Conditions {
        wind: [0.0; 2],
        gusts: 0.0,
        ..WINDY
    };
    let [off, worst, _] = fly(&calm);
    assert!(off < 0.12 && worst < 0.6, "{off} {worst}");
}

#[test]
fn it_lands_with_a_cheap_receiver() {
    let cheap = Conditions {
        receiver: Receiver::CHEAP,
        ..WINDY
    };
    // The receiver is off by 3 m, and nothing on board can know that. But it flies where it believes to be.
    let [off, _, believed] = fly(&cheap);
    assert!(off < 5.0 && believed < 0.5, "{off} {believed}");
}

#[test]
fn it_goes_on_without_satellites_for_a_while() {
    let hidden = Conditions {
        hidden: Some([16.0, 21.0]),
        ..WINDY
    };
    let [off, worst, _] = fly(&hidden);
    assert!(off < 1.8 && worst < 10.0, "{off} {worst}");
}
