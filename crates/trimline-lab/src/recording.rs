//! Recordings of real flights: what the motion sensor read, and where a motion capture system saw the drone.
//!
//! The data is that of "Race Against the Machine" by Bosello et al. (2024), see `data/README.md`. A small racing drone with a flight controller that anybody can buy flies by itself or with a pilot, with up to 21 m/s. The motion
//! sensor reads 500 times per second, and the cameras see the drone 275 times per second to within a millimeter.
//!
//! Both have clocks and axes of their own, and nobody wrote down how they fit together. [`Recording::read`] finds that out, from the data and without any navigation algorithm:
//!
//! 1. **The clocks and the mounting.** The gyroscope and the cameras see the same turns. The shift and the rotation that make both fit best are the right ones.
//! 2. **What is up, and where the sensor is.** The accelerometer has to feel gravity, and what the cameras see of the movement. That gives the direction of gravity in the room, the place of the sensor and the offsets of the accelerometer,
//!    as a linear problem. The flight controller filters its accelerometer strongly before it hands it on, so the same is done to what the cameras saw.
//!
//! What is left over tells how far the reference can be trusted, see [`Quality`].

use std::{fs, path::Path};

use nalgebra::{Matrix3, SMatrix, SVector, UnitQuaternion, Vector3};
use trimline::{
    Manifold, Rotation,
    imu::Imu,
    navigation::{Geodetic, Integrator},
};

/// Why a recording cannot be used.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// A file cannot be read.
    #[error("cannot read {path}")]
    File {
        /// Which one.
        path: String,
        /// Why.
        source: std::io::Error,
    },
    /// A column is missing, or something is not a number.
    #[error("{path}: {problem}")]
    Content {
        /// In which file.
        path: String,
        /// What is wrong.
        problem: String,
    },
    /// The clocks or axes do not fit together.
    #[error("the sensor and the cameras saw different flights")]
    NoFit,
}

/// Where the drone is, how it moves and how its motion sensor is turned at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moment {
    /// Of the motion sensor, in m from the center of the Earth.
    pub position: Vector3<f64>,
    /// In m/s along the axes of the Earth.
    pub velocity: Vector3<f64>,
    /// From the axes of the motion sensor to those of the Earth.
    pub orientation: Rotation<f64>,
    /// In rad/s about the axes of the motion sensor.
    pub rate: Vector3<f64>,
}

/// How well both sources fit together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quality {
    /// By how many seconds the clock of the cameras is ahead.
    pub shift: f64,
    /// How the axes of the sensor are turned against those that the cameras follow, in rad.
    pub mounting: f64,
    /// How far the floor of the cameras is from level, in rad.
    pub slope: f64,
    /// Where the sensor is, seen from the point that the cameras follow, in m.
    pub arm: Vector3<f64>,
    /// The strength of gravity that the accelerometer shows, in m/s². The true one is 9.79 there.
    pub gravity: f64,
    /// At how many Hz the flight controller filters its accelerometer (two filters of first order).
    pub filter: f64,
    /// The typical difference that is left of the turning rate, in rad/s. The vibration of the gyroscope is in there.
    pub rate_left: f64,
    /// The same for the acceleration, in m/s².
    pub push_left: f64,
}

/// A place where the cameras saw the drone.
#[derive(Clone, Copy, Debug)]
struct Seen {
    seconds: f64,
    position: Vector3<f64>,
    turned: Rotation<f64>,
}

/// The movement around one moment, along the axes of the room, and those of the drone for turns.
struct Motion {
    position: Vector3<f64>,
    velocity: Vector3<f64>,
    acceleration: Vector3<f64>,
    turned: Rotation<f64>,
    rate: Vector3<f64>,
    spin: Vector3<f64>,
}

/// How many places before and after a moment tell how the drone moves then. Together, that is 40 ms.
const AROUND: usize = 5;
const WINDOW: usize = 2 * AROUND + 1;

/// All that the cameras saw.
#[derive(Clone, Debug)]
struct Track(Vec<Seen>);

impl Track {
    /// Fits a polynomial of third degree to the places around a moment. `None` close to both ends.
    fn at(&self, seconds: f64) -> Option<Motion> {
        let after = self.0.partition_point(|seen| seen.seconds < seconds);
        let first = after.checked_sub(AROUND + 1)?;
        let around = self.0.get(first..first + WINDOW)?;
        let middle = around[AROUND];
        let scale = 0.02;
        let powers = SMatrix::<f64, WINDOW, 4>::from_fn(|row, column| {
            let since = (around[row].seconds - seconds) / scale;
            [1.0, since, since * since, since * since * since][column]
        });
        let solver = (powers.transpose() * powers).cholesky()?;
        let fit = |values: SMatrix<f64, WINDOW, 3>| solver.solve(&(powers.transpose() * values));
        let places = SMatrix::<f64, WINDOW, 3>::from_fn(|row, i| {
            around[row].position[i] - middle.position[i]
        });
        let turns = around.iter().map(|seen| seen.turned.minus(&middle.turned));
        let turns: Vec<Vector3<f64>> = turns.collect();
        let turns = SMatrix::<f64, WINDOW, 3>::from_fn(|row, i| turns[row][i]);
        let (places, turns) = (fit(places), fit(turns));
        let row = |m: &SMatrix<f64, 4, 3>, k: usize| m.row(k).transpose();
        let turn: Vector3<f64> = row(&turns, 0);
        let faster: Vector3<f64> = row(&turns, 1) / scale;
        Some(Motion {
            position: middle.position + row(&places, 0),
            velocity: row(&places, 1) / scale,
            acceleration: row(&places, 2) * (2.0 / (scale * scale)),
            turned: middle.turned.plus(&turn),
            rate: Rotation::right_jacobian(&turn) * faster,
            // The turn within this window is small.
            spin: row(&turns, 2) * (2.0 / (scale * scale)),
        })
    }

    fn turned(&self, seconds: f64) -> Option<Rotation<f64>> {
        let after = self.0.partition_point(|seen| seen.seconds < seconds);
        let (from, to) = (self.0.get(after.checked_sub(1)?)?, self.0.get(after)?);
        let part = (seconds - from.seconds) / (to.seconds - from.seconds);
        Some(from.turned.plus(&(to.turned.minus(&from.turned) * part)))
    }
}

/// A reading of the motion sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// When, by the clock of the sensor.
    pub seconds: f64,
    /// In rad/s and m/s².
    pub value: Imu<f64>,
}

/// A flight.
#[derive(Clone, Debug)]
pub struct Recording {
    /// Such as `flight-14a-trackRATM`.
    pub name: String,
    /// All of the motion sensor, in order.
    pub readings: Vec<Reading>,
    /// How far the reference can be trusted.
    pub quality: Quality,
    /// From when to when it flies, by the clock of the sensor: the first and the last time that it is faster than 1 m/s.
    pub flying: (f64, f64),
    track: Track,
    /// From the axes of the sensor to those that the cameras follow.
    mounted: Rotation<f64>,
    /// From the axes of the room to those of a map. Nobody knows where north is in there, so x is taken for east.
    level: Rotation<f64>,
}

/// Somewhere in Abu Dhabi, where the flights took place.
const PLACE: Geodetic = Geodetic {
    latitude: 0.4264,
    longitude: 0.9531,
    height: 10.0,
};

/// A table with a header.
fn table(path: &Path, columns: &[&str]) -> Result<Vec<Vec<f64>>, Error> {
    let name = path.display().to_string();
    let text = fs::read_to_string(path).map_err(|source| Error::File {
        path: name.clone(),
        source,
    })?;
    let wrong = |problem: String| Error::Content {
        path: name.clone(),
        problem,
    };
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap_or_default().split(',').collect();
    let places = columns.iter().map(|column| {
        let place = header.iter().position(|name| name.trim() == *column);
        place.ok_or_else(|| wrong(format!("there is no column {column}")))
    });
    let places = places.collect::<Result<Vec<_>, _>>()?;
    let row = |(number, line): (usize, &str)| {
        let cells: Vec<&str> = line.split(',').collect();
        let cell = |place: &usize| {
            let value = cells.get(*place).and_then(|cell| cell.trim().parse().ok());
            value.ok_or_else(|| wrong(format!("line {} is not complete", number + 2)))
        };
        places.iter().map(cell).collect()
    };
    lines.enumerate().map(row).collect()
}

/// The best turn from `from` to `to`, and what is left over, if both may have a constant offset.
fn best_turn(from: &[Vector3<f64>], to: &[Vector3<f64>]) -> (Matrix3<f64>, f64) {
    let count = from.len() as f64;
    let mean = |all: &[Vector3<f64>]| all.iter().sum::<Vector3<f64>>() / count;
    let (from_mean, to_mean) = (mean(from), mean(to));
    let pairs = || {
        from.iter()
            .zip(to)
            .map(|(a, b)| (a - from_mean, b - to_mean))
    };
    let both: Matrix3<f64> = pairs().map(|(a, b)| b * a.transpose()).sum();
    let parts = both.svd(true, true);
    let (u, v) = (parts.u.unwrap_or_default(), parts.v_t.unwrap_or_default());
    let mirror = Vector3::new(1.0, 1.0, (u * v).determinant().signum());
    let turn = u * Matrix3::from_diagonal(&mirror) * v;
    let left: f64 = pairs().map(|(a, b)| (b - turn * a).norm_squared()).sum();
    (turn, (left / (3.0 * count)).sqrt())
}

/// Two low-pass filters of first order, one after the other.
#[derive(Clone)]
struct LowPass<const N: usize> {
    keep: f64,
    state: Option<[SVector<f64, N>; 2]>,
}

impl<const N: usize> LowPass<N> {
    fn new(cutoff: f64, dt: f64) -> Self {
        Self {
            keep: (-std::f64::consts::TAU * cutoff * dt).exp(),
            state: None,
        }
    }

    fn step(&mut self, value: SVector<f64, N>) -> SVector<f64, N> {
        let state = self.state.get_or_insert([value; 2]);
        state[0] = value + (state[0] - value) * self.keep;
        state[1] = state[0] + (state[1] - state[0]) * self.keep;
        state[1]
    }
}

/// The clocks and the axes, found from the turns that both saw.
fn fit_clocks(readings: &[Reading], track: &Track) -> Result<(f64, Matrix3<f64>, f64), Error> {
    /// How many readings to add up. That is 40 ms.
    const TOGETHER: usize = 20;
    let felt: Vec<(f64, f64, Vector3<f64>)> = readings
        .windows(TOGETHER + 1)
        .step_by(TOGETHER / 2)
        .map(|part| {
            let mut sum = Integrator::new();
            for pair in part.windows(2) {
                sum.add(&pair[1].value, pair[1].seconds - pair[0].seconds);
            }
            let (from, to) = (part[0].seconds, part[TOGETHER].seconds);
            (from, to, sum.sum().turned.log() / (to - from))
        })
        .collect();
    let try_shift = |shift: f64| {
        let pairs = felt.iter().filter_map(|(from, to, felt)| {
            let (before, after) = (track.turned(from + shift)?, track.turned(to + shift)?);
            Some((after.minus(&before) / (to - from), *felt))
        });
        let (seen, felt): (Vec<_>, Vec<_>) = pairs.unzip();
        if seen.len() < 100 {
            return (Matrix3::identity(), f64::INFINITY);
        }
        best_turn(&seen, &felt)
    };
    let mut best = (0.0, Matrix3::identity(), f64::INFINITY);
    for (steps, size) in [(60_i32, 0.005), (6, 0.001), (6, 0.000_2)] {
        let center: f64 = best.0;
        for i in -steps..=steps {
            let shift = center + f64::from(i) * size;
            let (turn, left) = try_shift(shift);
            if left < best.2 {
                best = (shift, turn, left);
            }
        }
    }
    best.2.is_finite().then_some(best).ok_or(Error::NoFit)
}

/// Gravity along the axes of the room, the place of the sensor and the offsets of the accelerometer. Then what is left over.
fn fit_pushes(
    readings: &[Reading],
    track: &Track,
    shift: f64,
    mounted: &Matrix3<f64>,
    cutoff: f64,
) -> Option<(SVector<f64, 9>, f64)> {
    let dt = 0.004;
    let (first, last) = (readings.first()?.seconds, readings.last()?.seconds);
    let mut filters: [LowPass<3>; 7] = std::array::from_fn(|_| LowPass::new(cutoff, dt));
    let mut rows: Vec<(SMatrix<f64, 3, 9>, Vector3<f64>)> = vec![];
    let mut next = 0;
    for i in 0..((last - first) / dt) as usize {
        let now = first + i as f64 * dt;
        let Some(motion) = track.at(now + shift) else {
            continue;
        };
        // From the room to the axes of the sensor.
        let turn = mounted * motion.turned.matrix().transpose();
        let (rate, spin) = (mounted * motion.rate, mounted * motion.spin);
        let swing = spin.cross_matrix() + rate.cross_matrix() * rate.cross_matrix();
        let moved = filters[0].step(turn * motion.acceleration);
        let mut row = SMatrix::<f64, 3, 9>::zeros();
        for k in 0..3 {
            let by_gravity = filters[1 + k].step(turn.column(k).into_owned());
            row.set_column(k, &by_gravity);
            let by_arm = filters[4 + k].step(swing.column(k).into_owned());
            row.set_column(3 + k, &by_arm);
        }
        row.fixed_view_mut::<3, 3>(0, 6).fill_with_identity();
        if i % 5 != 0 {
            continue;
        }
        while readings
            .get(next)
            .is_some_and(|reading| reading.seconds < now)
        {
            next += 1;
        }
        // The average of 20 ms takes out the vibration.
        let Some(around) = readings.get(next.saturating_sub(5)..next + 5) else {
            break;
        };
        let push = around.iter().map(|r| r.value.accel).sum::<Vector3<f64>>() / 10.0;
        rows.push((row, push - moved));
    }
    // The filters need a while to begin, and hard landings do not count for much.
    let rows = rows.get(50..)?;
    let mut found = SVector::<f64, 9>::zeros();
    let mut left = vec![];
    for _ in 0..10 {
        let (mut both, mut pull) = (SMatrix::<f64, 9, 9>::zeros(), SVector::<f64, 9>::zeros());
        left.clear();
        for (row, push) in rows {
            let off = push - row * found;
            let weight = 1.0 / (1.0 + off.norm_squared() * 4.0);
            both += row.transpose() * row * weight;
            pull += row.transpose() * push * weight;
            left.push(off.norm() / 3_f64.sqrt());
        }
        found = both.cholesky()?.solve(&pull);
    }
    left.sort_unstable_by(f64::total_cmp);
    let half = left[left.len() / 2];
    Some((found, half))
}

impl Recording {
    /// Reads a flight from the two raw files of the data set: `imu_<name>.csv` and `mocap_<name>.csv` in this folder.
    ///
    /// # Errors
    ///
    /// If a file is missing or broken, or if both do not fit together.
    pub fn read(folder: &Path, name: &str) -> Result<Self, Error> {
        let columns = [
            "timestamp",
            "accel_x",
            "accel_y",
            "accel_z",
            "gyro_x",
            "gyro_y",
            "gyro_z",
        ];
        let rows = table(&folder.join(format!("imu_{name}.csv")), &columns)?;
        let start = rows.first().map_or(0.0, |row| row[0]);
        let mut readings: Vec<Reading> = rows
            .iter()
            .map(|row| Reading {
                seconds: (row[0] - start) * 1e-6,
                value: Imu {
                    accel: Vector3::new(row[1], row[2], row[3]),
                    gyro: Vector3::new(row[4], row[5], row[6]),
                },
            })
            .collect();
        readings.dedup_by(|b, a| b.seconds <= a.seconds);

        let numbers: Vec<String> = (0..9).map(|i| format!("drone_rot[{i}]")).collect();
        let mut columns = vec!["timestamp", "drone_x", "drone_y", "drone_z"];
        columns.extend(numbers.iter().map(String::as_str));
        let rows = table(&folder.join(format!("mocap_{name}.csv")), &columns)?;
        let track = rows
            .iter()
            .map(|row| {
                // Column by column.
                let turned = Matrix3::from_column_slice(&row[4..13]);
                Seen {
                    seconds: (row[0] - start) * 1e-6,
                    position: Vector3::new(row[1], row[2], row[3]),
                    turned: UnitQuaternion::from_matrix(&turned).into(),
                }
            })
            .collect();
        Self::new(name, readings, Track(track))
    }

    /// Fits the clocks and the axes together.
    fn new(name: &str, readings: Vec<Reading>, track: Track) -> Result<Self, Error> {
        let (shift, mounted, rate_left) = fit_clocks(&readings, &track)?;
        let tries = [4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 15.0, 20.0];
        let best = tries
            .into_iter()
            .filter_map(|cutoff| {
                let (found, left) = fit_pushes(&readings, &track, shift, &mounted, cutoff)?;
                Some((cutoff, found, left))
            })
            .min_by(|a, b| a.2.total_cmp(&b.2));
        let (filter, found, push_left) = best.ok_or(Error::NoFit)?;
        let gravity = found.fixed_rows::<3>(0).into_owned();
        let level = Rotation::between(&gravity, &Vector3::z()).ok_or(Error::NoFit)?;
        let mounted = Rotation::from(UnitQuaternion::from_matrix(&mounted.transpose()));
        let last = readings.last().map_or(0.0, |reading| reading.seconds);
        let is_fast = |i: &u32| {
            let motion = track.at(f64::from(*i) * 0.1 + shift);
            motion.is_some_and(|motion| motion.velocity.norm() > 1.0)
        };
        let mut fast = (0..(last * 10.0) as u32).filter(is_fast);
        let first = fast.next().ok_or(Error::NoFit)?;
        let flying = (
            f64::from(first) * 0.1,
            f64::from(fast.next_back().unwrap_or(first)) * 0.1,
        );
        Ok(Self {
            name: name.into(),
            readings,
            flying,
            quality: Quality {
                shift,
                mounting: mounted.log().norm(),
                slope: level.log().norm(),
                arm: found.fixed_rows::<3>(3).into_owned(),
                gravity: gravity.norm(),
                filter,
                rate_left,
                push_left,
            },
            track,
            mounted,
            level,
        })
    }

    /// Where the drone really was at a time of the sensor's clock. `None` before the cameras saw it, and afterwards.
    #[must_use]
    pub fn truth(&self, seconds: f64) -> Option<Moment> {
        let motion = self.track.at(seconds + self.quality.shift)?;
        let turned = motion.turned * self.mounted;
        let rate = self.mounted.inverse().act(&motion.rate);
        let arm = &self.quality.arm;
        let to_earth = PLACE.level::<f64>() * self.level;
        let position = motion.position + turned.act(arm);
        let velocity = motion.velocity + turned.act(&rate.cross(arm));
        Some(Moment {
            position: PLACE.to_ecef() + to_earth.act(&position),
            velocity: to_earth.act(&velocity),
            orientation: to_earth * turned,
            rate,
        })
    }
}

#[cfg(test)]
mod tests {
    use trimline::navigation::gravity;

    use super::*;
    use crate::Random;

    /// A room and a drone of which everything is known: the clocks, how the sensor is mounted, and how the floor slopes.
    #[test]
    fn it_finds_how_sensor_and_cameras_fit_together() {
        let (shift, cutoff) = (0.0374, 6.0);
        let mounted = Rotation::exp(&Vector3::new(0.02, -0.03, 0.015));
        let slope = Rotation::exp(&Vector3::new(0.008, -0.005, 0.0));
        let arm = Vector3::new(0.012, -0.018, 0.02);
        let pull = gravity(&PLACE.to_ecef()).norm();
        let place = |t: f64| {
            Vector3::new(
                6.0 * (0.9 * t).sin(),
                2.0 * (1.7 * t).cos(),
                1.0 + 0.5 * (1.3 * t).sin(),
            )
        };
        let turned = |t: f64| {
            Rotation::exp(&(Vector3::z() * (1.2 * (0.7 * t).sin())))
                * Rotation::exp(&Vector3::new(
                    0.5 * (2.1 * t).sin(),
                    0.6 * (1.6 * t).cos(),
                    0.0,
                ))
        };
        let seen = (0..275 * 40).map(|i| {
            let t = f64::from(i) / 275.0;
            Seen {
                seconds: t + shift,
                position: place(t),
                turned: turned(t),
            }
        });
        let track = Track(seen.collect());
        let mut random = Random::new(4);
        let mut filter = LowPass::<3>::new(cutoff, 0.002);
        let h = 1e-3;
        let readings = (0..500 * 40).map(|i| {
            let t = f64::from(i) * 0.002;
            // In the axes of the sensor. The place of the sensor itself, by differences.
            let axes = |t: f64| turned(t) * mounted;
            let there = |t: f64| place(t) + axes(t).act(&arm);
            let push = (there(t + h) + there(t - h) - there(t) * 2.0) / (h * h);
            let up = slope.inverse().act(&(Vector3::z() * pull));
            let accel = filter.step(axes(t).inverse().act(&(push + up)));
            Reading {
                seconds: t,
                value: Imu {
                    gyro: axes(t + h).minus(&axes(t - h)) / (2.0 * h) + random.vector() * 0.05,
                    accel: accel + Vector3::new(0.2, -0.1, 0.3) + random.vector() * 0.3,
                },
            }
        });
        let found = Recording::new("test", readings.collect(), track).unwrap();
        let quality = found.quality;
        assert!((quality.shift - shift).abs() < 0.001, "{quality:?}");
        assert!((quality.filter - cutoff).abs() < 1e-9, "{quality:?}");
        assert!((quality.arm - arm).norm() < 0.003, "{quality:?}");
        assert!((quality.gravity - pull).abs() < 0.05, "{quality:?}");
        assert!(found.mounted.minus(&mounted).norm() < 0.001);
        assert!(found.level.minus(&slope).xy().norm() < 0.001);

        // And so it knows the truth.
        let to_map = PLACE.level::<f64>() * slope;
        for i in 0..100 {
            let t = 5.0 + 0.3 * f64::from(i);
            let truth = found.truth(t).unwrap();
            let there = place(t) + (turned(t) * mounted).act(&arm);
            let off = truth.position - PLACE.to_ecef() - to_map.act(&there);
            assert!(off.norm() < 0.02, "{off}");
            let faster = (place(t + h) - place(t - h)) / (2.0 * h);
            assert!((truth.velocity - to_map.act(&faster)).norm() < 0.1);
            let turn: Vector3<f64> = (to_map * turned(t) * mounted).minus(&truth.orientation);
            assert!(turn.norm() < 0.003, "{turn}");
        }
        assert!(found.truth(-1.0).is_none() && found.truth(41.0).is_none());
        assert!(found.flying.0 < 0.2 && found.flying.1 > 39.0);
    }
}
