//! Judges all navigation algorithms on all flights in a folder, and prints a report in Markdown.
//!
//! ```sh
//! cargo run --release -p trimline-lab --bin report -- <folder> [test|tune|all] [repetitions]
//! ```

use std::{error::Error, fs, path::Path, thread};

use trimline_lab::{
    lineup::{CANDIDATES, SCENARIOS, TWENTY_SEVEN},
    recording::Recording,
    score::{Sample, Score, change, interval},
    trial::{Outcome, fly},
};

/// The number in a name such as `flight-14a-trackRATM`.
fn number(name: &str) -> u64 {
    let digits = name.trim_start_matches(|c: char| !c.is_ascii_digit());
    let digits: String = digits.chars().take_while(char::is_ascii_digit).collect();
    digits.parse().unwrap_or(0)
}

/// Does the same for all of them, on all cores. The results are in the same order.
fn each<T: Sync, R: Send>(all: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let cores = thread::available_parallelism().map_or(1, usize::from);
    let size = all.len().div_ceil(cores).max(1);
    let work = &work;
    thread::scope(|scope| {
        let threads: Vec<_> = all
            .chunks(size)
            .map(|part| scope.spawn(move || part.iter().map(work).collect::<Vec<R>>()))
            .collect();
        let parts = threads.into_iter();
        parts
            .flat_map(|part| part.join().expect("no flight panics"))
            .collect()
    })
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut arguments = std::env::args().skip(1);
    let folder = arguments.next().ok_or("which folder has the flights?")?;
    let part = arguments.next().unwrap_or_else(|| "test".into());
    let repetitions: u64 = arguments.next().map_or(Ok(8), |n| n.parse())?;
    let mut names = vec![];
    for file in fs::read_dir(&folder)? {
        let file = file?.file_name().to_string_lossy().into_owned();
        let name = file
            .strip_prefix("imu_")
            .and_then(|n| n.strip_suffix(".csv"));
        names.extend(name.map(String::from));
    }
    names.sort();
    names.retain(|name| match part.as_str() {
        "test" => number(name).is_multiple_of(2),
        "tune" => !number(name).is_multiple_of(2),
        _ => true,
    });
    let recordings = each(&names, |name| Recording::read(Path::new(&folder), name));
    let recordings = recordings.into_iter().collect::<Result<Vec<_>, _>>()?;

    println!(
        "# {} flights ({part}), each {repetitions} times\n",
        recordings.len()
    );
    println!("## The reference\n");
    println!("| Flight | In the air | Clock | Mounting | Slope | Gravity | Filter | Left over |");
    println!("|---|---|---|---|---|---|---|---|");
    for recording in &recordings {
        let quality = &recording.quality;
        println!(
            "| {} | {:.0} s | {:.0} ms | {:.1}° | {:.1}° | {:.2} m/s² | {} Hz | {:.2} rad/s, {:.2} m/s² |",
            recording.name,
            recording.flying.1 - recording.flying.0,
            quality.shift * 1e3,
            quality.mounting.to_degrees(),
            quality.slope.to_degrees(),
            quality.gravity,
            quality.filter,
            quality.rate_left,
            quality.push_left,
        );
    }
    for scenario in &SCENARIOS {
        println!("\n## {}\n", scenario.name);
        println!(
            "| Algorithm | CEP | 95 % sure | CEP95 | RMS, map | RMS, height | SEP | Velocity | Tilt | Heading | Claims: turn, velocity, position | CEP against 27 errors |"
        );
        println!("|---|---|---|---|---|---|---|---|---|---|---|---|");
        let results: Vec<Vec<Vec<Outcome>>> = CANDIDATES
            .iter()
            .map(|candidate| {
                each(&recordings, |recording| {
                    let seeds = (0..repetitions).map(|k| 1000 * number(&recording.name) + k);
                    let seeds =
                        seeds.map(|seed| 2 * seed + u64::from(recording.name.contains("p-")));
                    seeds
                        .map(|seed| fly(recording, scenario, candidate, seed))
                        .collect()
                })
            })
            .collect();
        let samples = |result: &Vec<Vec<Outcome>>| -> Vec<Vec<Sample>> {
            let all = result
                .iter()
                .map(|flight| flight.iter().flat_map(|one| one.samples.clone()));
            all.map(Iterator::collect).collect()
        };
        let reference = CANDIDATES.iter().position(|c| c.name == TWENTY_SEVEN.name);
        let reference = samples(&results[reference.ok_or("27 errors have to take part")?]);
        for (candidate, result) in CANDIDATES.iter().zip(&results) {
            let flights = samples(result);
            let score = Score::of(flights.iter().flatten());
            let (low, high) = interval(&flights, |score| score.cep);
            let (least, most) = change(&reference, &flights, |score| score.cep);
            let claimed = if score.claimed.x.is_nan() {
                "nothing".into()
            } else {
                format!(
                    "{:.1}, {:.1}, {:.1}",
                    score.claimed.x, score.claimed.y, score.claimed.z
                )
            };
            // Three digits that matter.
            let m = |x: f64| {
                if x < 1.0 {
                    format!("{x:.3}")
                } else {
                    format!("{x:.2}")
                }
            };
            let turned = |degrees: f64| {
                if candidate.name == CANDIDATES[0].name {
                    "unknown".into()
                } else {
                    format!("{degrees:.1}°")
                }
            };
            println!(
                "| {} | **{} m** | {} to {} | {} m | {} m | {} m | {} m | {:.2} m/s | {} | {} | {claimed} | {least:.2} to {most:.2} |",
                candidate.name,
                m(score.cep),
                m(low),
                m(high),
                m(score.cep95),
                m(score.horizontal_rms),
                m(score.vertical_rms),
                m(score.sep),
                score.velocity_rms,
                turned(score.tilt_rms),
                turned(score.heading_rms),
            );
        }
        for (candidate, result) in CANDIDATES.iter().zip(&results) {
            for (recording, flight) in recordings.iter().zip(result) {
                let lost: usize = flight.iter().map(|one| one.lost).sum();
                let never = flight.iter().filter(|one| one.ready.is_none()).count();
                if lost + never > 0 {
                    println!(
                        "\n**{}, {}: lost {lost} samples, and {never} runs never knew where they were.**",
                        candidate.name, recording.name
                    );
                }
            }
        }
    }
    Ok(())
}
