//! One real flight that CI can afford. If a change makes navigation clearly worse, one of these fails.

use std::path::Path;

use trimline_lab::{
    lineup::{
        ALIGNED, CHEAP, DATASHEET, FIFTEEN, LEARNING, LEARNING_AIR, LEARNING_AIR_PRESSED,
        LEARNING_FIFTEEN, LONG_OUTAGE, OUTAGE, PRECISE, RECEIVER, TOO_CAREFUL_LEARNING,
        TOO_SURE_LEARNING, TWENTY_SEVEN, UNFILTERED,
    },
    receiver::Receiver,
    recording::{Error, Recording},
    score::Score,
    trial::{Candidate, Scenario, fly},
};

fn flight() -> Recording {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("data");
    Recording::read(&folder, "flight-14a-trackRATM").unwrap()
}

fn score(recording: &Recording, scenario: &Scenario, candidate: &Candidate) -> Score {
    let outcomes: Vec<_> = (0..10)
        .map(|seed| fly(recording, scenario, candidate, seed))
        .collect();
    for outcome in &outcomes {
        assert!(
            outcome.ready.is_some() && outcome.lost == 0,
            "{}",
            candidate.name
        );
    }
    let score = Score::of(outcomes.iter().flat_map(|outcome| &outcome.samples));
    println!("{}, {}: {score:.3?}", scenario.name, candidate.name);
    score
}

#[test]
fn sensor_and_cameras_fit_together() {
    let quality = flight().quality;
    println!("{quality:?}");
    // Gravity in Abu Dhabi, a level floor, and a sensor that sits in the middle of the drone.
    assert!((quality.gravity - 9.79).abs() < 0.2);
    assert!(quality.slope.to_degrees() < 1.0 && quality.arm.norm() < 0.05);
    assert!(quality.rate_left < 0.15 && quality.push_left < 0.3);
    let missing = Recording::read(Path::new("nowhere"), "flight");
    assert!(matches!(missing, Err(Error::File { .. })));
}

#[test]
fn the_trial_itself_adds_no_errors() {
    // A perfect receiver that is never late, and an algorithm that only repeats what it says.
    let perfect = Scenario {
        receiver: Receiver {
            rate: 500.0,
            late: 0.0,
            scatter: [1e-9; 2],
            wander: [1e-9; 2],
            memory: 1.0,
            speed: [1e-9; 2],
        },
        ..PRECISE
    };
    let score = score(&flight(), &perfect, &RECEIVER);
    // A reading later, at up to 21 m/s and 5 g.
    assert!(score.cep95 < 0.005 && score.velocity_rms < 0.2, "{score:?}");
}

#[test]
fn navigation_stays_as_good_as_it_is() {
    let flight = flight();
    let precise = score(&flight, &PRECISE, &TWENTY_SEVEN);
    assert!(precise.cep < 0.035 && precise.cep95 < 0.15 && precise.velocity_rms < 0.4);
    assert!(precise.tilt_rms < 2.0 && precise.heading_rms < 7.0);
    let cheap = score(&flight, &CHEAP, &TWENTY_SEVEN);
    let receiver = score(&flight, &CHEAP, &RECEIVER);
    assert!(cheap.cep < receiver.cep && cheap.velocity_rms < 0.2 * receiver.velocity_rms);
    let drift = score(&flight, &OUTAGE, &TWENTY_SEVEN);
    assert!(drift.cep < 5.0 && drift.velocity_rms < 3.0);
    // And it knows how far off it is: neither much more nor much less than it claims.
    for claimed in [precise.claimed, drift.claimed] {
        assert!(claimed.iter().all(|x| (0.1..6.0).contains(x)), "{claimed}");
    }
    score(&flight, &PRECISE, &FIFTEEN);
    let aligned = score(&flight, &PRECISE, &ALIGNED);
    assert!(aligned.cep < 0.035 && aligned.heading_rms < 7.0);
}

#[test]
fn the_figures_tell_good_from_bad() {
    let flight = flight();
    // Too much trust in the sensor makes the filter sure of what is wrong.
    let honest = score(&flight, &PRECISE, &TWENTY_SEVEN);
    let sure = score(&flight, &PRECISE, &DATASHEET);
    assert!(sure.claimed.y > 20.0 * honest.claimed.y);
    // In a fast flight like this one, the filter of the accelerometer matters.
    let sharp = score(&flight, &PRECISE, &UNFILTERED);
    assert!(sharp.velocity_rms < 0.8 * honest.velocity_rms);
}

#[test]
fn it_learns_the_noise_of_a_real_drone() {
    let flight = flight();
    let precise = score(&flight, &PRECISE, &LEARNING);
    assert!(precise.cep < 0.035 && precise.cep95 < 0.15 && precise.velocity_rms < 0.4);
    assert!(precise.tilt_rms < 3.0 && precise.heading_rms < 7.0);
    score(&flight, &PRECISE, &LEARNING_FIFTEEN);
    let drift = score(&flight, &OUTAGE, &LEARNING);
    assert!(drift.cep < 5.0 && drift.velocity_rms < 3.0);
    for wrong in [TOO_SURE_LEARNING, TOO_CAREFUL_LEARNING] {
        // The first guess hardly matters.
        let score = score(&flight, &PRECISE, &wrong);
        assert!(score.cep < 1.3 * precise.cep, "{}", wrong.name);
    }
    // It knows that the errors of a cheap receiver last, unlike the others.
    let cheap = score(&flight, &CHEAP, &LEARNING);
    let fixed = score(&flight, &CHEAP, &TWENTY_SEVEN);
    assert!(cheap.claimed.z < 3.0 && fixed.claimed.z > 10.0);
    for claimed in [precise.claimed, drift.claimed] {
        assert!(claimed.iter().all(|x| (0.1..6.0).contains(x)), "{claimed}");
    }
}

#[test]
fn a_real_drone_feels_the_air() {
    // This flight is fast, and has a gap of 15 s.
    let flight = flight();
    let (without, with) = (
        score(&flight, &LONG_OUTAGE, &LEARNING),
        score(&flight, &LONG_OUTAGE, &LEARNING_AIR),
    );
    assert!(with.velocity_rms < 0.8 * without.velocity_rms);
    assert!(with.cep95 < without.cep95);
    assert!(
        with.claimed.iter().all(|x| (0.02..6.0).contains(x)),
        "{}",
        with.claimed
    );
    // It does no harm while there are satellites.
    let precise = score(&flight, &PRECISE, &LEARNING_AIR);
    assert!(precise.cep < 0.035 && precise.cep95 < 0.15 && precise.velocity_rms < 0.4);
}

#[test]
fn a_barometer_holds_the_height_of_a_real_drone() {
    let flight = flight();
    let (without, with) = (
        score(&flight, &LONG_OUTAGE, &LEARNING_AIR),
        score(&flight, &LONG_OUTAGE, &LEARNING_AIR_PRESSED),
    );
    assert!(with.vertical_rms < 1.2 && with.vertical_rms < 0.6 * without.vertical_rms);
    // It does no harm on the map, nor while there are satellites.
    assert!(with.velocity_rms < 1.2 * without.velocity_rms);
    let precise = score(&flight, &PRECISE, &LEARNING_AIR_PRESSED);
    assert!(precise.cep < 0.035 && precise.vertical_rms < 0.05 && precise.velocity_rms < 0.4);
}
