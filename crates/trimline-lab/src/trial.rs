//! Flies algorithms through recordings, all under the same conditions, and collects how far off they are.

use nalgebra::{Matrix3, SMatrix, Vector3};
use skeg::{Controller, Elapsed};
use trimline::{
    Rotation,
    imu::Imu,
    navigation::{
        Air, Aligner, BarometerErrors, Fix, Geodetic, LearningNavigator, NavigationState,
        Navigator, Noise, SensorErrors, Uncertainty, Whereabouts,
    },
};

use crate::{
    Random,
    barometer::Barometer,
    receiver::Receiver,
    recording::{Moment, Recording},
    score::Sample,
};

/// A navigation algorithm that can be judged. Implement this for your own.
pub trait Estimator {
    /// A reading of the motion sensor, which is the average over the last `seconds`.
    fn step(&mut self, reading: &Imu<f32>, seconds: f32);

    /// A fix of the receiver that was true `age` seconds before the last reading.
    fn receive(&mut self, fix: &Fix<f32>, age: f32);

    /// The pressure of the air in Pa, 50 times per second. Nothing happens if it has no use for that.
    fn press(&mut self, pascals: f32) {
        let _ = pascals;
    }

    /// Where the drone is at the last reading. `None` as long as it does not know.
    fn now(&self) -> Option<Whereabouts<f32>>;

    /// What it claims about its errors: three numbers each for the turn about the axes of the body, for the velocity and for the position along those of the Earth. `None` if it claims nothing.
    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        None
    }
}

impl<const N: usize> Estimator for Navigator<f32, N> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        let _ = Controller::step(self, reading, Elapsed::seconds(seconds));
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        let _ = Self::receive(self, fix, age);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        Some(Self::now(self))
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        let all = &self.estimate().covariance;
        Some(all.fixed_view::<9, 9>(0, 0).map(f64::from))
    }
}

impl<const N: usize, const S: usize> Estimator for LearningNavigator<f32, N, S> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        let _ = Controller::step(self, reading, Elapsed::seconds(seconds));
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        let _ = Self::receive(self, fix, age);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        Some(Self::now(self))
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        Some(Self::covariance(self).map(f64::from))
    }
}

/// Another algorithm with a receiver that claims to be so many times worse than it is. Below 1, it claims to be better.
#[derive(Clone, Debug)]
pub struct Misled<E>(pub E, pub f32);

impl<E: Estimator> Estimator for Misled<E> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        self.0.step(reading, seconds);
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        let fix = Fix {
            position_sigma: fix.position_sigma * self.1,
            velocity_sigma: fix.velocity_sigma * self.1,
            ..*fix
        };
        self.0.receive(&fix, age);
    }

    fn press(&mut self, pascals: f32) {
        self.0.press(pascals);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        self.0.now()
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        self.0.covariance()
    }
}

/// An algorithm that can use the resistance of the air.
pub trait FeelsAir: Estimator {
    /// Uses what it felt since the last call.
    fn feel_air(&mut self);
}

impl<const N: usize> FeelsAir for Navigator<f32, N> {
    fn feel_air(&mut self) {
        let _ = Self::feel_air(self);
    }
}

impl<const N: usize, const S: usize> FeelsAir for LearningNavigator<f32, N, S> {
    fn feel_air(&mut self) {
        let _ = Self::feel_air(self);
    }
}

/// Lets an algorithm feel the air five times per second.
#[derive(Clone, Debug)]
pub struct Airborne<E> {
    inner: E,
    /// Seconds since the last time.
    since: f32,
}

impl<E> Airborne<E> {
    /// From now on.
    pub const fn new(inner: E) -> Self {
        Self { inner, since: 0.0 }
    }
}

impl<E: FeelsAir> Estimator for Airborne<E> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        self.inner.step(reading, seconds);
        self.since += seconds;
        if self.since > 0.2 {
            self.since = 0.0;
            self.inner.feel_air();
        }
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        self.inner.receive(fix, age);
    }

    fn press(&mut self, pascals: f32) {
        self.inner.press(pascals);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        self.inner.now()
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        self.inner.covariance()
    }
}

/// An algorithm that can use a barometer.
pub trait FeelsPressure: Estimator {
    /// Uses a reading in Pa.
    fn feel_pressure(&mut self, pascals: f32);
}

impl<const N: usize> FeelsPressure for Navigator<f32, N> {
    fn feel_pressure(&mut self, pascals: f32) {
        let _ = Self::feel_pressure(self, pascals);
    }
}

impl<const N: usize, const S: usize> FeelsPressure for LearningNavigator<f32, N, S> {
    fn feel_pressure(&mut self, pascals: f32) {
        let _ = Self::feel_pressure(self, pascals);
    }
}

/// Lets an algorithm use the barometer. The others do not get to see it.
#[derive(Clone, Debug)]
pub struct Barometric<E>(pub E);

impl<E: FeelsPressure> Estimator for Barometric<E> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        self.0.step(reading, seconds);
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        self.0.receive(fix, age);
    }

    fn press(&mut self, pascals: f32) {
        self.0.feel_pressure(pascals);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        self.0.now()
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        self.0.covariance()
    }
}

impl<E: FeelsAir> FeelsAir for Barometric<E>
where
    E: FeelsPressure,
{
    fn feel_air(&mut self) {
        self.0.feel_air();
    }
}

/// Only believes the receiver, and goes straight on in between. Everything has to be better than this.
#[derive(Clone, Copy, Debug, Default)]
pub struct ReceiverOnly(Option<Whereabouts<f32>>);

impl Estimator for ReceiverOnly {
    fn step(&mut self, _: &Imu<f32>, seconds: f32) {
        if let Some(now) = &mut self.0 {
            now.position += now.velocity.map(f64::from) * f64::from(seconds);
        }
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        self.0 = Some(Whereabouts {
            position: fix.position + fix.velocity.map(f64::from) * f64::from(age),
            velocity: fix.velocity,
            orientation: Rotation::identity(),
            rate: Vector3::zeros(),
        });
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        self.0
    }
}

/// After how many seconds to begin to look anew. A drone that waits on the ground for long learns nothing in that time, and the offset of its gyroscope adds up.
const PATIENCE: f32 = 20.0;

/// A [`Navigator`] that begins without any idea how it is turned, and finds that out with an [`Aligner`].
#[derive(Clone, Debug)]
pub enum FromNothing<const N: usize> {
    /// Still looking, for so many seconds.
    Looking(Box<Aligner<f32>>, f32),
    /// On its way.
    Found(Box<Navigator<f32, N>>),
}

impl<const N: usize> Default for FromNothing<N> {
    fn default() -> Self {
        let aligner = Aligner::new(
            Noise::default(),
            SensorErrors::none(),
            Uncertainty::default(),
        );
        Self::Looking(Box::new(aligner), 0.0)
    }
}

impl<const N: usize> Estimator for FromNothing<N> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        match self {
            Self::Looking(aligner, since) => {
                aligner.add(reading, seconds);
                *since += seconds;
                if *since > PATIENCE {
                    *self = Self::default();
                }
            }
            Self::Found(navigator) => Estimator::step(&mut **navigator, reading, seconds),
        }
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        match self {
            Self::Looking(aligner, _) => {
                if let Some(start) = aligner.receive(fix, age) {
                    let navigator =
                        Navigator::new(Noise::default(), start.state, &start.uncertainty);
                    *self = Self::Found(Box::new(navigator));
                }
            }
            Self::Found(navigator) => Estimator::receive(&mut **navigator, fix, age),
        }
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        match self {
            Self::Looking(..) => None,
            Self::Found(navigator) => Some(Navigator::now(navigator)),
        }
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        match self {
            Self::Looking(..) => None,
            Self::Found(navigator) => navigator.covariance(),
        }
    }
}

/// What an algorithm is told at the beginning: where it is, give or take.
#[derive(Clone, Copy, Debug)]
pub struct Begin {
    /// Wrong by as much as `uncertainty` says. Nothing is known about the errors of the sensor.
    pub state: NavigationState<f32>,
    /// How wrong it usually is.
    pub uncertainty: Uncertainty<f32>,
}

/// An algorithm with its settings.
#[derive(Clone, Copy)]
pub struct Candidate {
    /// For the report.
    pub name: &'static str,
    /// Makes a new one for each flight.
    pub start: fn(&Begin) -> Box<dyn Estimator>,
}

impl std::fmt::Debug for Candidate {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Candidate").field(&self.name).finish()
    }
}

/// When there are no satellites: from `first` seconds on, for `length` seconds, and again `every` so many seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outages {
    /// In s after it has taken off.
    pub first: f64,
    /// In s.
    pub length: f64,
    /// In s, from the beginning of one to that of the next.
    pub every: f64,
}

/// Under which conditions to fly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scenario {
    /// For the report.
    pub name: &'static str,
    /// Which receiver the drone has.
    pub receiver: Receiver,
    /// With outages, only the last moment of each counts. Without, one moment every 0.1 s.
    pub outages: Option<Outages>,
    /// So many seconds after it has taken off do not count, because nothing shows the heading before it moves. What comes after it has landed does not count either.
    pub settle: f64,
}

/// How often errors are looked at, in s.
const EVERY: f64 = 0.1;

/// How far off the start is.
fn begin(truth: &Moment, random: &mut Random) -> Begin {
    let uncertainty = Uncertainty::<f32> {
        position: 3.0,
        velocity: 0.3,
        ..Uncertainty::default()
    };
    let mut any = |sigma: f32| random.vector() * f64::from(sigma);
    let up = truth.position.normalize();
    let tilt = any(uncertainty.tilt);
    let heading = any(uncertainty.heading).x;
    let turn = tilt - up * tilt.dot(&up) + up * heading;
    let orientation = Rotation::exp(&turn) * truth.orientation;
    Begin {
        state: NavigationState {
            position: truth.position + any(uncertainty.position),
            velocity: (truth.velocity + any(uncertainty.velocity)).map(|x| x as f32),
            orientation: Rotation::exp(&orientation.log().map(|x| x as f32)),
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        },
        uncertainty,
    }
}

/// How far it is from the truth.
fn compare(
    truth: &Moment,
    now: &Whereabouts<f32>,
    covariance: Option<&SMatrix<f64, 9, 9>>,
) -> Sample {
    let to_map = Geodetic::from_ecef(&truth.position)
        .level::<f64>()
        .inverse();
    let orientation = Rotation::exp(&now.orientation.log().map(f64::from));
    let position = now.position - truth.position;
    let velocity = now.velocity.map(f64::from) - truth.velocity;
    let turn = (orientation * truth.orientation.inverse()).log();
    let by_body: Vector3<f64> = (orientation.inverse() * truth.orientation).log();
    let claimed = covariance.map(|all| {
        let block = |i: usize| -> Matrix3<f64> { all.fixed_view::<3, 3>(i, i).into_owned() };
        Vector3::new(
            Sample::ratio(&by_body, &block(0)),
            Sample::ratio(&velocity, &block(3)),
            Sample::ratio(&position, &block(6)),
        )
    });
    Sample {
        position: to_map.act(&position),
        velocity: to_map.act(&velocity),
        turn: to_map.act(&turn),
        claimed,
    }
}

/// What came out of one flight.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    /// The errors.
    pub samples: Vec<Sample>,
    /// After how many seconds it knew where it is for the first time.
    pub ready: Option<f64>,
    /// How often it had nothing to say, or no number, after it was ready.
    pub lost: usize,
}

/// Flies one algorithm through one recording. The same `seed` gives the same start and the same errors of the receiver, for every algorithm.
#[must_use]
pub fn fly(
    recording: &Recording,
    scenario: &Scenario,
    candidate: &Candidate,
    seed: u64,
) -> Outcome {
    let mut random = Random::new(seed);
    let mut outcome = Outcome::default();
    // Where the cameras see it for the first time.
    let first = recording.readings.iter().find_map(|reading| {
        let truth = recording.truth(reading.seconds)?;
        Some((reading.seconds, truth))
    });
    let Some((first, truth)) = first else {
        return outcome;
    };
    let mut estimator = (candidate.start)(&begin(&truth, &mut random));
    let mut receiver = scenario.receiver.start(&mut random);
    // Its own dice, so that the receiver errs in the same way with and without a barometer.
    let mut other_random = Random::new(seed ^ 0xBA20);
    let mut barometer = Barometer::USUAL.start(&mut other_random);
    let mut next_pressure = first;
    let (mut last, mut next_fix, mut next_look) = (first, first, first);
    let (from, to) = recording.flying;
    let from = from.max(first);
    let is_out = |now: f64| {
        scenario.outages.is_some_and(|outages| {
            let since = now - from - outages.first;
            since >= 0.0 && since % outages.every < outages.length
        })
    };
    let mut was_out = false;
    for reading in recording.readings.iter().filter(|r| r.seconds > first) {
        let now = reading.seconds;
        let value = Imu {
            gyro: reading.value.gyro.map(|x| x as f32),
            accel: reading.value.accel.map(|x| x as f32),
        };
        // The end of an outage, before the next fix can help.
        let out = is_out(now);
        let is_end = was_out && !out;
        was_out = out;
        estimator.step(&value, (now - last) as f32);
        last = now;
        let look = if scenario.outages.is_some() {
            is_end
        } else {
            now >= next_look
        };
        if look && now >= from + scenario.settle && now <= to {
            next_look = now + EVERY;
            if let Some(truth) = recording.truth(now) {
                let here = estimator.now().filter(|here| {
                    here.position.iter().all(|x| x.is_finite())
                        && here.velocity.iter().all(|x| x.is_finite())
                });
                match here {
                    Some(here) => {
                        let sample = compare(&truth, &here, estimator.covariance().as_ref());
                        outcome.samples.push(sample);
                    }
                    None => outcome.lost += usize::from(outcome.ready.is_some()),
                }
            }
        }
        if now >= next_pressure {
            next_pressure += 1.0 / Barometer::USUAL.rate;
            if let Some(truth) = recording.truth(now) {
                let height = Geodetic::from_ecef(&truth.position).height;
                estimator.press(barometer.read(&truth, height, &mut other_random) as f32);
            }
        }
        if now >= next_fix + scenario.receiver.late {
            let age = now - next_fix;
            if let Some(truth) = recording.truth(next_fix) {
                let fix = receiver.fix(&truth, &mut random);
                // Neither fixes from an outage nor those that arrive in one.
                if !out && !is_out(next_fix) {
                    estimator.receive(&fix, age as f32);
                }
            }
            next_fix += 1.0 / scenario.receiver.rate;
        }
        if outcome.ready.is_none() && estimator.now().is_some() {
            outcome.ready = Some(now - first);
        }
    }
    outcome
}

/// The part of a chip that flight controllers put after their accelerometer, turned around: two low-pass filters of first order. Then the navigator gets what really pushed.
///
/// An algorithm on trial. It is not in Trimline yet.
#[derive(Clone, Debug)]
pub struct Unfiltered<E> {
    inner: E,
    /// In Hz.
    cutoff: f32,
    /// What each of the filters has said last.
    last: Option<[Vector3<f32>; 2]>,
}

impl<E> Unfiltered<E> {
    /// For an accelerometer that is filtered at `cutoff` Hz.
    pub const fn new(inner: E, cutoff: f32) -> Self {
        Self {
            inner,
            cutoff,
            last: None,
        }
    }
}

impl<E: Estimator> Estimator for Unfiltered<E> {
    fn step(&mut self, reading: &Imu<f32>, seconds: f32) {
        let kept = (-std::f32::consts::TAU * self.cutoff * seconds).exp();
        let mut accel = reading.accel;
        for last in self.last.get_or_insert([accel; 2]) {
            // The filter said `kept * last + (1 - kept) * input`.
            let input = (accel - *last * kept) / (1.0 - kept);
            *last = accel;
            accel = input;
        }
        self.inner.step(&Imu { accel, ..*reading }, seconds);
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        self.inner.receive(fix, age);
    }

    fn press(&mut self, pascals: f32) {
        self.inner.press(pascals);
    }

    fn now(&self) -> Option<Whereabouts<f32>> {
        self.inner.now()
    }

    fn covariance(&self) -> Option<SMatrix<f64, 9, 9>> {
        self.inner.covariance()
    }
}
