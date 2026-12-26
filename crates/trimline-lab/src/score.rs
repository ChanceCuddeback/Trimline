//! Figures for how good a navigation algorithm is.

use nalgebra::{Matrix3, Vector3};

/// How far off an algorithm was at one moment. Directions are those of a map: to the east, to the north and upwards.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// In m.
    pub position: Vector3<f64>,
    /// In m/s.
    pub velocity: Vector3<f64>,
    /// The turn from the truth to what it says, about the same axes, in rad. The last number is the heading.
    pub turn: Vector3<f64>,
    /// The squared error divided by what the algorithm claims, for the turn, the velocity and the position, each per axis. 1 on average is honest. (That is the normalized estimation error squared, NEES.)
    pub claimed: Option<Vector3<f64>>,
}

impl Sample {
    /// Compares three numbers with a claimed covariance. Larger than any number if that makes no sense.
    #[must_use]
    pub fn ratio(error: &Vector3<f64>, covariance: &Matrix3<f64>) -> f64 {
        covariance
            .cholesky()
            .map_or(f64::INFINITY, |c| c.solve(error).dot(error) / 3.0)
    }
}

/// The figures of many samples. All lengths are in m, speeds in m/s and angles in degrees.
///
/// | Figure | Meaning |
/// |---|---|
/// | RMS | the root of the mean of the squares. Large errors count more |
/// | CEP | circular error probable: half of all positions on the map are closer to the truth than that |
/// | CEP95 | the same for 95 %. Also called R95 |
/// | SEP | spherical error probable: as the CEP, with the height |
///
/// CEP and CEP95 are counted from the errors themselves, and not worked out from the RMS. The usual formulas for that only hold if the errors scatter evenly around the truth, which those of a receiver do not.
/// If they do, the CEP is 0.83 times the horizontal RMS, and the CEP95 is 1.73 times it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Score {
    /// How many samples there are.
    pub count: usize,
    /// RMS of the distance on the map (DRMS).
    pub horizontal_rms: f64,
    /// RMS of the height.
    pub vertical_rms: f64,
    /// Half of all positions are within this circle.
    pub cep: f64,
    /// 95 % of all positions are within this circle.
    pub cep95: f64,
    /// Half of all positions are within this ball.
    pub sep: f64,
    /// RMS of the velocity, all three axes together.
    pub velocity_rms: f64,
    /// RMS of the angle between what is up and what it takes for up.
    pub tilt_rms: f64,
    /// RMS of the direction on the map.
    pub heading_rms: f64,
    /// The mean of [`Sample::claimed`]. NaN if the algorithm claims nothing.
    pub claimed: Vector3<f64>,
}

/// The value below which a part of them lies, between the two closest ones.
fn percentile(values: &mut [f64], part: f64) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    let Some(last) = values.len().checked_sub(1) else {
        return f64::NAN;
    };
    let place = part * last as f64;
    let (below, above) = (place.floor() as usize, place.ceil() as usize);
    values[below] + (values[above] - values[below]) * place.fract()
}

impl Score {
    /// Works them out. All figures are NaN if there is no sample.
    #[must_use]
    pub fn of<'a>(samples: impl IntoIterator<Item = &'a Sample>) -> Self {
        let samples: Vec<&Sample> = samples.into_iter().collect();
        let count = samples.len();
        let mean = |of: &dyn Fn(&Sample) -> f64| {
            samples.iter().map(|sample| of(sample)).sum::<f64>() / count as f64
        };
        let rms = |of: &dyn Fn(&Sample) -> f64| mean(of).sqrt();
        let mut across: Vec<f64> = samples.iter().map(|s| s.position.xy().norm()).collect();
        let mut all: Vec<f64> = samples.iter().map(|s| s.position.norm()).collect();
        let claimed = |i: usize| mean(&|s| s.claimed.map_or(f64::NAN, |claimed| claimed[i]));
        Self {
            count,
            horizontal_rms: rms(&|s| s.position.xy().norm_squared()),
            vertical_rms: rms(&|s| s.position.z * s.position.z),
            cep: percentile(&mut across, 0.5),
            cep95: percentile(&mut across, 0.95),
            sep: percentile(&mut all, 0.5),
            velocity_rms: rms(&|s| s.velocity.norm_squared()),
            tilt_rms: rms(&|s| s.turn.xy().norm_squared()).to_degrees(),
            heading_rms: rms(&|s| s.turn.z * s.turn.z).to_degrees(),
            claimed: Vector3::new(claimed(0), claimed(1), claimed(2)),
        }
    }
}

/// How many times to draw flights anew.
const DRAWS: usize = 400;

/// Between which values a figure lies with 95 % certainty, if other flights of the same kind had been recorded (bootstrap).
///
/// It draws whole flights and not single samples, because the errors within a flight belong together. A thousand samples of one flight are not a thousand proofs.
#[must_use]
pub fn interval(flights: &[Vec<Sample>], figure: impl Fn(&Score) -> f64) -> (f64, f64) {
    let mut random = crate::Random::new(1);
    let mut values: Vec<f64> = (0..DRAWS)
        .map(|_| {
            let drawn = flights.iter().map(|_| random.below(flights.len()));
            let drawn: Vec<usize> = drawn.collect();
            figure(&Score::of(drawn.iter().flat_map(|i| &flights[*i])))
        })
        .collect();
    (
        percentile(&mut values, 0.025),
        percentile(&mut values, 0.975),
    )
}

/// Between which values the figure of `new` divided by that of `old` lies with 95 % certainty. Both have to hold the same flights in the same order. If all of it is below 1, `new` is better.
///
/// This is much sharper than to compare two [intervals](interval), because a hard flight is hard for both.
///
/// # Panics
///
/// If they do not have the same number of flights.
#[must_use]
pub fn change(
    old: &[Vec<Sample>],
    new: &[Vec<Sample>],
    figure: impl Fn(&Score) -> f64,
) -> (f64, f64) {
    assert_eq!(old.len(), new.len(), "both need the same flights");
    let mut random = crate::Random::new(2);
    let mut values: Vec<f64> = (0..DRAWS)
        .map(|_| {
            let drawn: Vec<usize> = old.iter().map(|_| random.below(old.len())).collect();
            let of = |all: &[Vec<Sample>]| figure(&Score::of(drawn.iter().flat_map(|i| &all[*i])));
            of(new) / of(old)
        })
        .collect();
    (
        percentile(&mut values, 0.025),
        percentile(&mut values, 0.975),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Random;

    fn sample(position: Vector3<f64>) -> Sample {
        Sample {
            position,
            velocity: position * 0.1,
            turn: position * 0.01,
            claimed: Some(Vector3::repeat(position.norm_squared() / 3.0)),
        }
    }

    #[test]
    fn a_round_scatter_has_the_known_figures() {
        let mut random = Random::new(5);
        let sigma = 2.0;
        let samples: Vec<Sample> = (0..200_000)
            .map(|_| sample(random.vector() * sigma))
            .collect();
        let score = Score::of(&samples);
        // Rayleigh and Maxwell distributions.
        for (found, known) in [
            (score.horizontal_rms, sigma * 2_f64.sqrt()),
            (score.vertical_rms, sigma),
            (score.cep, sigma * (2.0 * 2_f64.ln()).sqrt()),
            (score.cep95, sigma * (2.0 * 20_f64.ln()).sqrt()),
            (score.sep, sigma * 1.538_172),
            (score.velocity_rms, 0.1 * sigma * 3_f64.sqrt()),
            (score.tilt_rms, (0.01 * sigma * 2_f64.sqrt()).to_degrees()),
            (score.heading_rms, (0.01 * sigma).to_degrees()),
            (score.claimed.x, sigma * sigma),
        ] {
            assert!((found / known - 1.0).abs() < 0.01, "{found} {known}");
        }
        assert!((score.cep / score.horizontal_rms - 0.8326).abs() < 0.005);
        assert!((score.cep95 / score.horizontal_rms - 1.7308).abs() < 0.01);
    }

    #[test]
    fn a_constant_offset_is_not_a_scatter() {
        // Everything is 3 m to the north. A formula that takes the standard deviation would say 0.
        let samples = [sample(Vector3::new(0.0, 3.0, 4.0)); 7];
        let score = Score::of(&samples);
        assert!((score.cep - 3.0).abs() < 1e-12 && (score.cep95 - 3.0).abs() < 1e-12);
        assert!((score.sep - 5.0).abs() < 1e-12 && (score.horizontal_rms - 3.0).abs() < 1e-12);
        assert!(Score::of(&[]).cep.is_nan());
    }

    #[test]
    fn the_interval_holds_the_truth_as_often_as_it_says() {
        // 20 flights whose errors belong together: each is off by its own offset. The true RMS of all possible flights is known.
        let mut random = Random::new(9);
        let mut hits = 0;
        for _ in 0..200 {
            let flights: Vec<Vec<Sample>> =
                (0..20).map(|_| vec![sample(random.vector()); 10]).collect();
            let (low, high) = interval(&flights, |score| score.horizontal_rms);
            hits += u32::from((low..high).contains(&2_f64.sqrt()));
        }
        // A bit less than 95 %, as for every bootstrap with so few flights.
        assert!((170..=198).contains(&hits), "{hits}");
    }

    #[test]
    fn a_small_change_shows_between_hard_and_easy_flights() {
        // Flights differ by a factor of 10, and the new algorithm is 10 % better in each of them.
        let mut random = Random::new(11);
        let old: Vec<Vec<Sample>> = (0..15)
            .map(|i| {
                let hard = 10_f64.powf(f64::from(i) / 14.0);
                (0..200).map(|_| sample(random.vector() * hard)).collect()
            })
            .collect();
        let better =
            |flight: &Vec<Sample>| flight.iter().map(|s| sample(s.position * 0.9)).collect();
        let new: Vec<Vec<Sample>> = old.iter().map(better).collect();
        let (low, high) = change(&old, &new, |score| score.cep);
        assert!(
            (low - 0.9).abs() < 1e-9 && (high - 0.9).abs() < 1e-9,
            "{low} {high}"
        );
        // Their own intervals overlap by far.
        let (old, new) = (interval(&old, |s| s.cep), interval(&new, |s| s.cep));
        assert!(new.1 > old.0 * 1.2);
    }

    #[test]
    fn a_claim_is_compared_in_all_directions() {
        let covariance = Matrix3::new(4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.25);
        let ratio = Sample::ratio(&Vector3::new(2.0, 1.0, 0.5), &covariance);
        assert!((ratio - 1.0).abs() < 1e-12);
        let nonsense = Sample::ratio(&Vector3::x(), &(covariance * -1.0));
        assert!(nonsense.is_infinite());
    }
}
