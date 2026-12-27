//! A navigator that finds out by itself how far each sensor can be trusted.

use nalgebra::{Matrix3, SMatrix, SVector, Vector3};
use skeg::{
    Controller, Elapsed,
    kalman::{Estimate, RootEstimate, Verdict},
    learn::{Learned, NoiseLearner},
    real::{Real, real},
};

use super::{
    Felt, Fix, Geodetic, NavigationState, Navigator, NavigatorState, Noise, Uncertainty,
    Whereabouts,
    state::{ACCEL_OFFSET, GYRO_OFFSET, POSITION, TURN, has_barometer},
};
use crate::{imu::Imu, series::cross_matrix};

/// Which kind of noise has which number in a [`LearningNavigator`].
pub mod source {
    /// How much the gyroscope scatters.
    pub const GYRO: usize = 0;
    /// How much the accelerometer scatters.
    pub const ACCEL: usize = 1;
    /// How fast the offset of the gyroscope wanders.
    pub const GYRO_DRIFT: usize = 2;
    /// How fast the offset of the accelerometer wanders.
    pub const ACCEL_DRIFT: usize = 3;
    /// The position of the receiver on the map.
    pub const POSITION_ACROSS: usize = 4;
    /// Its height.
    pub const POSITION_UPWARDS: usize = 5;
    /// Its velocity on the map.
    pub const VELOCITY_ACROSS: usize = 6;
    /// Its velocity upwards.
    pub const VELOCITY_UPWARDS: usize = 7;
    /// The first number for a sensor of your own, if the navigator has no barometer.
    pub const OWN: usize = 8;
    /// The barometer. Only for navigators that have one.
    pub const PRESSURE: usize = 8;
    /// How fast the offset of the barometer wanders.
    pub const PRESSURE_DRIFT: usize = 9;
    /// The first number for a sensor of your own, if there is a barometer.
    pub const OWN_AFTER_BAROMETER: usize = 10;
}
use source::{
    ACCEL, ACCEL_DRIFT, GYRO, GYRO_DRIFT, OWN, OWN_AFTER_BAROMETER, POSITION_ACROSS,
    POSITION_UPWARDS, PRESSURE, PRESSURE_DRIFT, VELOCITY_ACROSS, VELOCITY_UPWARDS,
};

/// How many errors move by themselves: those of the turn, the velocity and the position. The others are about the sensor.
const MOVING: usize = 9;
type Moving<T> = SMatrix<T, MOVING, MOVING>;

/// What happened to the errors since the last correction. The learner only needs to know the sum, because it would take a lot of work to follow each large step.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Since<T, const N: usize> {
    /// The first rows of the transition. The others change nothing.
    transition: SMatrix<T, MOVING, N>,
    /// What both sensors added.
    gyro: Moving<T>,
    accel: Moving<T>,
    /// How much the variances of both offsets grew.
    gyro_drift: T,
    accel_drift: T,
    /// The same for the barometer.
    pressure_drift: T,
}

impl<T: Real, const N: usize> Since<T, N> {
    fn nothing() -> Self {
        Self {
            transition: SMatrix::identity(),
            gyro: SMatrix::zeros(),
            accel: SMatrix::zeros(),
            gyro_drift: T::zero(),
            accel_drift: T::zero(),
            pressure_drift: T::zero(),
        }
    }

    /// Adds a large step.
    fn add(&mut self, transition: &SMatrix<T, N, N>, noise: &SMatrix<T, N, N>) {
        let moving: Moving<T> = transition.fixed_view::<MOVING, MOVING>(0, 0).into_owned();
        // The gyroscope only scatters the turn, and the accelerometer all else.
        let mut gyro = Moving::<T>::zeros();
        gyro.fixed_view_mut::<3, 3>(TURN, TURN)
            .copy_from(&noise.fixed_view::<3, 3>(TURN, TURN));
        let accel = noise.fixed_view::<MOVING, MOVING>(0, 0) - gyro;
        self.gyro = moving * self.gyro * moving.transpose() + gyro;
        self.accel = moving * self.accel * moving.transpose() + accel;
        let mut all = moving * self.transition;
        for column in MOVING..N {
            let new = all.column(column) + transition.fixed_view::<MOVING, 1>(0, column);
            all.set_column(column, &new);
        }
        self.transition = all;
        self.gyro_drift += noise[(GYRO_OFFSET, GYRO_OFFSET)];
        self.accel_drift += noise[(ACCEL_OFFSET, ACCEL_OFFSET)];
        if has_barometer(N) {
            self.pressure_drift += noise[(N - 1, N - 1)];
        }
    }

    /// Tells the learner about all of it.
    fn tell<const S: usize>(&self, learner: &mut NoiseLearner<T, N, S>) {
        let mut transition = SMatrix::<T, N, N>::identity();
        transition
            .fixed_view_mut::<MOVING, N>(0, 0)
            .copy_from(&self.transition);
        let scattered = |part: &Moving<T>| {
            let mut all = SMatrix::<T, N, N>::zeros();
            all.fixed_view_mut::<MOVING, MOVING>(0, 0).copy_from(part);
            all
        };
        let drifted = |from: usize, variance: T| {
            let mut all = SMatrix::<T, N, N>::zeros();
            all.fixed_view_mut::<3, 3>(from, from)
                .fill_diagonal(variance);
            all
        };
        let of_motion = [
            (GYRO, scattered(&self.gyro)),
            (ACCEL, scattered(&self.accel)),
            (GYRO_DRIFT, drifted(GYRO_OFFSET, self.gyro_drift)),
            (ACCEL_DRIFT, drifted(ACCEL_OFFSET, self.accel_drift)),
        ];
        if has_barometer(N) {
            let [gyro, accel, gyro_drift, accel_drift] = of_motion;
            let mut pressure = SMatrix::<T, N, N>::zeros();
            pressure[(N - 1, N - 1)] = self.pressure_drift;
            let pressure = (PRESSURE_DRIFT, pressure);
            learner.moved(
                &transition,
                &[gyro, accel, gyro_drift, accel_drift, pressure],
            );
        } else {
            learner.moved(&transition, &of_motion);
        }
    }
}

/// What a [`LearningNavigator`] knows.
#[derive(Clone, Debug, PartialEq)]
pub struct LearningState<T, const N: usize, const S: usize, const K: usize> {
    navigator: NavigatorState<T, N, K>,
    learner: NoiseLearner<T, N, S>,
    since: Since<T, N>,
    /// What the receiver claimed about its last position, to each side and upwards, in m.
    claimed: [T; 2],
}

/// A [`Navigator`] that learns how noisy each sensor is while it flies, so that nobody has to tune it.
///
/// It asks of each reading which noise would have explained it better, for the gyroscope, the accelerometer, their drifts, and the receiver, and shifts its trust
/// accordingly. See [`skeg::learn`] for how that works, and [`source`] for what it learns.
///
/// ```
/// use trimline::imu::{GRAVITY, Imu};
/// use trimline::nalgebra::Vector3;
/// use trimline::navigation::{Air, BarometerErrors, Fix, Geodetic, LearningNavigator, NavigationState, SensorErrors, Uncertainty, source};
/// use trimline::skeg::{Controller, Elapsed};
///
/// let place = Geodetic { latitude: 0.58, longitude: -1.95, height: 340.0 };
/// let start = NavigationState::<f32> {
///     position: place.to_ecef(),
///     velocity: Vector3::zeros(),
///     orientation: place.level(),
///     sensor: SensorErrors::none(),
///     air: Air::still(),
///     barometer: BarometerErrors::none(),
/// };
/// let mut navigator = LearningNavigator::<f32, 27>::new(start, &Uncertainty::default());
///
/// let reading = Imu { gyro: Vector3::zeros(), accel: Vector3::new(0.0, 0.0, GRAVITY as f32) };
/// for i in 0..5000 {
///     navigator.step(&reading, Elapsed::seconds(0.004)).ok_or("a reading that makes no sense")?;
///     if i % 50 == 49 {
///         // The receiver claims to be off by 1.5 m, but it always says the same.
///         navigator.receive(&Fix::new(place.to_ecef(), Vector3::zeros(), 1.5, 3.0, 0.1), 0.1);
///     }
/// }
/// assert!(navigator.scale(source::POSITION_ACROSS) < 0.2);
/// # Ok::<(), &str>(())
/// ```
///
/// # How to begin
///
/// It starts with [`Noise::cautious`], which is more than any usual sensor has, and with what the receiver claims. Both may be wrong by far. It gets most of it right within about 50 fixes, which are 10 s. If you
/// want to save that time, keep [`noise`](Self::noise) and begin with [about that](Self::with_noise) the next time. Rather too much than too little.
///
/// # What it cannot know
///
/// The errors of a cheap receiver last for minutes. All that shows is how much it scatters from fix to fix, so the position follows its lasting errors, as with every such filter. But the receiver claims both together.
/// So [`covariance`](Self::covariance) takes the rest of that claim for a lasting error and adds it. [`estimate`](Self::estimate) does not.
///
/// # What the air tells
///
/// From a barometer, it learns how much that scatters and drifts, but nothing about the other sensors, see [`feel_pressure`](Self::feel_pressure).
///
/// [`feel_air`](Self::feel_air) corrects the state, but nothing is learned from it. What a simple model of the air gets wrong lasts for as long as a curve does, and it would blame the sensors for that.
///
/// # What it costs
///
/// With 27 errors, it needs a chip with 256 KB of memory, and a fix takes about four times as long as without learning. With 15 to 19, it fits into 128 KB, and on recorded flights it is almost as good.
/// See `boards/emulated` for the figures.
///
/// `S` is the number of sources: [`source::OWN`], or [`source::OWN_AFTER_BAROMETER`] if there is one, and one more for each kind of noise of your own sensors. `N` and `K` are as for the [`Navigator`].
#[derive(Clone, Debug)]
#[doc(alias = "adaptive")]
pub struct LearningNavigator<T, const N: usize, const S: usize = 8, const K: usize = 16> {
    navigator: Navigator<T, N, K>,
    learner: NoiseLearner<T, N, S>,
    /// The first guess.
    guess: Noise<T>,
    since: Since<T, N>,
    claimed: [T; 2],
}

impl<T: Real, const N: usize, const S: usize, const K: usize> LearningNavigator<T, N, S, K> {
    /// Starts here, give or take `uncertainty`.
    #[must_use]
    pub fn new(start: NavigationState<T>, uncertainty: &Uncertainty<T>) -> Self {
        const {
            assert!(S >= OWN, "it learns at least 8 kinds of noise");
            assert!(
                !has_barometer(N) || S >= OWN_AFTER_BAROMETER,
                "with a barometer, it learns at least 10 kinds of noise"
            );
        }
        let guess = Noise::cautious();
        // Offsets wander slowly, so readings say little about how fast.
        let doubts = core::array::from_fn(|source| match source {
            GYRO_DRIFT | ACCEL_DRIFT => real(3.0),
            PRESSURE_DRIFT if has_barometer(N) => real(3.0),
            _ => real(10.0),
        });
        Self {
            navigator: Navigator::new(guess, start, uncertainty),
            learner: NoiseLearner::new(doubts),
            guess,
            since: Since::nothing(),
            claimed: [T::zero(); 2],
        }
    }

    /// Begins with another guess for the motion sensor than [`Noise::cautious`].
    #[must_use]
    pub const fn with_noise(mut self, guess: Noise<T>) -> Self {
        self.guess = guess;
        self.navigator.noise = guess;
        self
    }

    /// See [`Navigator::with_antenna`].
    #[must_use]
    pub const fn with_antenna(mut self, antenna: Vector3<T>) -> Self {
        self.navigator.antenna = antenna;
        self
    }

    /// See [`Navigator::with_interval`].
    ///
    /// # Panics
    ///
    /// If that is not above 0.
    #[must_use]
    pub fn with_interval(mut self, seconds: T) -> Self {
        self.navigator = self.navigator.with_interval(seconds);
        self
    }

    /// See [`Navigator::with_gate`]. It also learns from what it ignores, so that a sensor that is worse than expected is not locked out for good.
    #[must_use]
    pub const fn with_gate(mut self, sigmas: T) -> Self {
        self.navigator.gate = Some(sigmas);
        self
    }

    /// Learns from about the last so many corrections. It is 300 unless you change it, which is a minute with 5 fixes per second.
    ///
    /// # Panics
    ///
    /// If it is below 10.
    #[must_use]
    pub fn with_memory(mut self, corrections: T) -> Self {
        self.learner = self.learner.with_memory(corrections);
        self
    }

    /// The noise of the motion sensor, as far as it knows by now.
    #[must_use]
    pub const fn noise(&self) -> Noise<T> {
        self.navigator.noise
    }

    /// How many times larger the standard deviation of a [`source`] is than the first guess, or than what the receiver claims.
    ///
    /// # Panics
    ///
    /// If `source` is not below `S`.
    #[must_use]
    pub fn scale(&self, source: usize) -> T {
        self.learner.scale(source)
    }

    /// By which factor the [`scale`](Self::scale) may still be off, as one standard deviation.
    ///
    /// # Panics
    ///
    /// If `source` is not below `S`.
    #[must_use]
    pub fn doubt(&self, source: usize) -> T {
        self.learner.doubt(source)
    }

    /// See [`Navigator::estimate`].
    #[must_use]
    pub const fn estimate(&self) -> &Estimate<T, N, NavigationState<T>> {
        self.navigator.estimate()
    }

    /// See [`Navigator::now`].
    #[must_use]
    pub fn now(&self) -> Whereabouts<T> {
        self.navigator.now()
    }

    /// How far off it may be: the covariance of the turn about the axes of the body, and of the velocity and the position along those of the Earth, three numbers each.
    ///
    /// It includes what the receiver claims to be off and does not show from fix to fix. That lasts, so the filter cannot find it.
    #[must_use]
    pub fn covariance(&self) -> SMatrix<T, 9, 9> {
        let known = self.estimate();
        let mut all = known.covariance.fixed_view::<9, 9>(0, 0).into_owned();
        let lasting = |claimed: T, source: usize| {
            let scale = self.scale(source);
            if scale < T::one() {
                claimed * claimed * (T::one() - scale * scale)
            } else {
                T::zero()
            }
        };
        let across = lasting(self.claimed[0], POSITION_ACROSS);
        let upwards = lasting(self.claimed[1], POSITION_UPWARDS);
        let level = Geodetic::from_ecef(&known.mean.position)
            .level::<T>()
            .matrix();
        let lasting = Matrix3::from_diagonal(&Vector3::new(across, across, upwards));
        let mut position = all.fixed_view_mut::<3, 3>(POSITION, POSITION);
        position += level * lasting * level.transpose();
        all
    }

    /// See [`Navigator::receive`]. What the fix claims about itself is only the first guess.
    pub fn receive(&mut self, fix: &Fix<T>, age: T) -> Option<Verdict<T>> {
        let expected = self.navigator.expect(fix, age)?;
        let noise = |row: usize, sigma: Vector3<T>, source: usize| {
            let mut noise = SMatrix::<T, 6, 6>::zeros();
            noise
                .fixed_view_mut::<3, 3>(row, row)
                .copy_from(&expected.along(&(sigma * self.scale(source))));
            (source, noise)
        };
        let across = |sigma: &Vector3<T>| Vector3::new(sigma.x, sigma.y, T::zero());
        let upwards = |sigma: &Vector3<T>| Vector3::new(T::zero(), T::zero(), sigma.z);
        let (position, velocity) = (&fix.position_sigma, &fix.velocity_sigma);
        let noises = [
            noise(0, across(position), POSITION_ACROSS),
            noise(0, upwards(position), POSITION_UPWARDS),
            noise(3, across(velocity), VELOCITY_ACROSS),
            noise(3, upwards(velocity), VELOCITY_UPWARDS),
        ];
        let half = real::<T>(0.5);
        self.claimed = [(position.x + position.y) * half, position.z];
        Some(self.correct_scaled(expected.residual, expected.jacobian, &noises))
    }

    /// See [`Navigator::feel_air`]. It learns no noise from that, because the model of the air is not off at random, but in the same way for the same motion.
    pub fn feel_air(&mut self) -> Option<Verdict<T>> {
        let Felt {
            residual,
            slope,
            noise,
        } = self.navigator.breeze()?;
        self.follow();
        let Learned { known, verdict } = self.learner.correct_only(
            &self.navigator.state.known,
            self.navigator.gate,
            residual,
            slope,
            noise,
        );
        let adopted = self.navigator.adopt(known);
        Some(Verdict {
            accepted: adopted && verdict.accepted,
            ..verdict
        })
    }

    /// See [`Navigator::feel_pressure`]. It learns how much the barometer scatters and drifts, but nothing about the other sensors, because gusts and propellers make errors that last for seconds.
    pub fn feel_pressure(&mut self, pascals: T) -> Option<Verdict<T>> {
        let (higher, slope) = self.navigator.press(pascals)?;
        let sigma = self.navigator.noise.pressure;
        self.follow();
        let Learned { known, verdict } = self.learner.correct_about(
            &self.navigator.state.known,
            self.navigator.gate,
            SVector::from([higher]),
            slope,
            &[(PRESSURE, SMatrix::from([[sigma * sigma]]))],
            &[PRESSURE, PRESSURE_DRIFT],
        );
        Some(self.take(known, verdict))
    }

    /// Tells the learner what happened since the last correction.
    fn follow(&mut self) {
        self.since.tell(&mut self.learner);
        self.since = Since::nothing();
    }

    /// See [`Navigator::see`]. `source` is the number of that sensor, from [`source::OWN`] on, and `sigma` the first guess for it.
    ///
    /// # Panics
    ///
    /// If `source` is not below `S`.
    pub fn see(
        &mut self,
        seen: &Vector3<T>,
        known: &Vector3<T>,
        sigma: T,
        source: usize,
    ) -> Verdict<T> {
        let expected = self.estimate().mean.orientation.inverse().act(known);
        let mut jacobian = SMatrix::<T, 3, N>::zeros();
        jacobian
            .fixed_view_mut::<3, 3>(0, TURN)
            .copy_from(&cross_matrix(&expected));
        let noise = Matrix3::identity() * (sigma * sigma);
        self.correct(seen - expected, jacobian, &[(source, noise)])
    }

    /// See [`Navigator::correct`]. `noises` has the first guess for the covariance of the noise, one part for each source, from [`source::OWN`] on.
    ///
    /// # Panics
    ///
    /// If a source is not below `S`.
    pub fn correct<const M: usize, const P: usize>(
        &mut self,
        residual: SVector<T, M>,
        jacobian: SMatrix<T, M, N>,
        noises: &[(usize, SMatrix<T, M, M>); P],
    ) -> Verdict<T> {
        let scaled = noises.map(|(source, noise)| {
            let scale = self.scale(source);
            (source, noise * (scale * scale))
        });
        self.correct_scaled(residual, jacobian, &scaled)
    }

    /// The same with the noise as it is known by now.
    fn correct_scaled<const M: usize>(
        &mut self,
        residual: SVector<T, M>,
        jacobian: SMatrix<T, M, N>,
        noises: &[(usize, SMatrix<T, M, M>)],
    ) -> Verdict<T> {
        self.follow();
        let Learned { known, verdict } = self.learner.correct(
            &self.navigator.state.known,
            self.navigator.gate,
            residual,
            jacobian,
            noises,
        );
        self.take(known, verdict)
    }

    /// Goes on from what a correction gave, with the noise that it has learned.
    fn take(
        &mut self,
        known: RootEstimate<T, N, NavigationState<T>>,
        verdict: Verdict<T>,
    ) -> Verdict<T> {
        let adopted = self.navigator.adopt(known);
        self.navigator.noise = self.learned();
        Verdict {
            accepted: adopted && verdict.accepted,
            ..verdict
        }
    }

    fn learned(&self) -> Noise<T> {
        let of_barometer = |source: usize| {
            if has_barometer(N) {
                self.scale(source)
            } else {
                T::one()
            }
        };
        Noise {
            gyro: self.guess.gyro * self.scale(GYRO),
            accel: self.guess.accel * self.scale(ACCEL),
            gyro_drift: self.guess.gyro_drift * self.scale(GYRO_DRIFT),
            accel_drift: self.guess.accel_drift * self.scale(ACCEL_DRIFT),
            wind: self.guess.wind,
            pressure: self.guess.pressure * of_barometer(PRESSURE),
            pressure_drift: self.guess.pressure_drift * of_barometer(PRESSURE_DRIFT),
        }
    }
}

impl<T: Real, const N: usize, const S: usize, const K: usize> Controller
    for LearningNavigator<T, N, S, K>
{
    type Scalar = T;
    type Input = Imu<T>;
    type Output = Whereabouts<T>;
    type State = LearningState<T, N, S, K>;

    /// As for the [`Navigator`].
    fn step(&mut self, reading: &Imu<T>, time: Elapsed<T>) -> Option<Whereabouts<T>> {
        if self.navigator.feel(reading, time)? {
            let step = self.navigator.advance();
            self.since.add(&step.transition, &step.noise);
        }
        Some(self.now())
    }

    fn state(&self) -> Self::State {
        LearningState {
            navigator: self.navigator.state.clone(),
            learner: self.learner.clone(),
            since: self.since,
            claimed: self.claimed,
        }
    }

    fn restore(&mut self, state: Self::State) {
        self.navigator.state = state.navigator;
        self.learner = state.learner;
        self.since = state.since;
        self.claimed = state.claimed;
        self.navigator.noise = self.learned();
    }
}
