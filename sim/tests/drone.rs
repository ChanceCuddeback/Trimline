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
    feels_air: true,
    seed: 0,
};

/// How ten drones did.
struct Result {
    /// How far they were from where they should be, in m (RMS).
    off: f64,
    /// The same at the worst.
    worst: f64,
    /// How far they were from it by their own belief, in m (RMS).
    believed: f64,
    /// How many of them stood upright at the end, with their motors off.
    landed: usize,
}

fn fly(conditions: &Conditions) -> Result {
    let mut flights: Vec<Vec<Sight>> = vec![];
    let mut landed = 0;
    for seed in 1..=10 {
        let (sights, landing) = flight::run(&Conditions {
            seed,
            ..*conditions
        });
        // That was no walk: fast, and far from level.
        let most = |what: fn(&Sight) -> f64| sights.iter().map(what).fold(0.0, f64::max);
        assert!(most(|sight| sight.speed) > 5.0 && most(|sight| sight.lean) > 0.4);
        assert!(sights.last().expect("it flew").time > 24.0);
        flights.push(sights);
        let is_still = landing.position.z < 0.07 && landing.speed < 0.01;
        landed += usize::from(landing.is_noticed && is_still && landing.lean < 0.02);
    }
    let all = || flights.iter().flatten();
    let off = |sight: &Sight| (sight.position - sight.wanted).norm();
    let result = Result {
        off: rms(all().map(off)),
        worst: all().map(off).fold(0.0, f64::max),
        believed: rms(all().map(|sight| (sight.believed - sight.wanted).norm())),
        landed,
    };
    let Result {
        off,
        worst,
        believed,
        landed,
    } = result;
    let hidden = conditions.hidden;
    let feels = conditions.feels_air;
    println!("hidden {hidden:?}, feels {feels}: {off:.2} {worst:.2} {believed:.2} {landed}");
    result
}

#[test]
fn it_flies_the_course_in_wind() {
    let windy = fly(&WINDY);
    assert!(windy.off < 0.2 && windy.worst < 1.0 && windy.landed == 10);
    let calm = fly(&Conditions {
        wind: [0.0; 2],
        gusts: 0.0,
        ..WINDY
    });
    assert!(calm.off < 0.12 && calm.worst < 0.6 && calm.landed == 10);
}

#[test]
fn it_lands_with_a_cheap_receiver() {
    let cheap = fly(&Conditions {
        receiver: Receiver::CHEAP,
        ..WINDY
    });
    // The receiver is off by 3 m, and nothing on board can know that. But it flies where it believes to be.
    assert!(cheap.off < 5.0 && cheap.believed < 0.5 && cheap.landed == 10);
}

#[test]
fn it_goes_on_without_satellites_for_a_while() {
    let hidden = fly(&Conditions {
        hidden: Some([16.0, 21.0]),
        ..WINDY
    });
    assert!(hidden.off < 2.0 && hidden.worst < 12.0 && hidden.landed == 10);
}

/// How far they are off on the map after 10 s without satellites, in m (RMS). Without a barometer, some believe to be so much too high by then that they fly into the ground. Those do not count, because
/// from there on, chance decides.
fn drift(conditions: &Conditions) -> f64 {
    let hidden = [13.0, 23.0];
    let ends: Vec<f64> = (1..=20)
        .filter_map(|seed| {
            let (sights, _) = flight::run(&Conditions {
                hidden: Some(hidden),
                seed,
                ..*conditions
            });
            let gap = || {
                let [from, to] = hidden;
                sights
                    .iter()
                    .filter(move |sight| (from..to).contains(&sight.time))
            };
            let flew = gap().all(|sight| sight.position.z > 0.15);
            let end = gap().next_back().expect("it flew");
            flew.then(|| (end.believed - end.position).xy().norm())
        })
        .collect();
    assert!(ends.len() >= 10, "only {} stayed in the air", ends.len());
    rms(ends.into_iter())
}

#[test]
fn it_drifts_less_if_it_feels_the_air() {
    let steady = Conditions {
        gusts: 0.0,
        ..WINDY
    };
    let deaf = Conditions {
        feels_air: false,
        ..steady
    };
    let (with, without) = (drift(&steady), drift(&deaf));
    println!("{with:.2} {without:.2}");
    assert!(with < 4.0 && with < 0.5 * without);
}
