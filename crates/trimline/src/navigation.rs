//! Where something is on the Earth, how it moves and how it is turned: a motion sensor (IMU) together with a satellite receiver.
//!
//! The motion sensor says how the body moves hundreds of times per second, but its errors add up to meters within seconds. The receiver is right to a few meters, a few times
//! per second, and late. [`Navigator`] is an error-state Kalman filter that takes the best of both, and finds out what is wrong with the motion sensor on the way.
//!
//! ```
//! use trimline::imu::{GRAVITY, Imu};
//! use trimline::nalgebra::Vector3;
//! use trimline::navigation::{Air, BarometerErrors, Fix, Geodetic, NavigationState, Navigator, Noise, SensorErrors, Uncertainty};
//! use trimline::skeg::{Controller, Elapsed};
//!
//! let place = Geodetic { latitude: 0.58, longitude: -1.95, height: 340.0 };
//! // It stands level, and its x axis points to the east. A real one needs an `AttitudeFilter` and a compass for that.
//! let start = NavigationState::<f32> {
//!     position: place.to_ecef(),
//!     velocity: Vector3::zeros(),
//!     orientation: place.level(),
//!     sensor: SensorErrors::none(),
//!     air: Air::still(),
//!     barometer: BarometerErrors::none(),
//! };
//! let mut navigator = Navigator::<f32, 27>::new(Noise::default(), start, &Uncertainty::default());
//!
//! // On the ground, the table pushes against gravity.
//! let reading = Imu { gyro: Vector3::zeros(), accel: Vector3::new(0.0, 0.0, GRAVITY as f32) };
//! for i in 0..1000 {
//!     let now = navigator.step(&reading, Elapsed::seconds(0.004)).ok_or("a reading that makes no sense")?;
//!     assert!((now.position - start.position).norm() < 1.0);
//!     if i % 50 == 49 {
//!         // This is where the receiver was 0.1 s ago.
//!         let fix = Fix::new(place.to_ecef(), Vector3::zeros(), 1.5, 3.0, 0.1);
//!         navigator.receive(&fix, 0.1).ok_or("too late")?;
//!     }
//! }
//! # Ok::<(), &str>(())
//! ```
//!
//! # What it estimates
//!
//! 27 errors: those of the turn, the velocity, the position, and for both sensors those of the offsets, the scales and the angles between their axes. See
//! [`NavigationState`] for the order. The size is a parameter, so a chip that cannot afford them leaves out the skews (`Navigator<f32, 21>`), or the scales too (15). Give it more
//! [`Noise`] then, to make up for what it does not know.
//!
//! Positions, velocities and directions are along the axes of the Earth (ECEF). [`Geodetic`] converts from and to latitude, longitude and height, and
//! [`Geodetic::level`] from and to the axes of a map.
//!
//! For a drone, three more can come after them: the wind to the east and to the north, and how much the rotors hold it back. See [`Air`]. So with 18, 24 or 30 errors, it can [feel the air](Navigator::feel_air).
//!
//! # What it needs
//!
//! - **A start,** see [below](#how-to-begin).
//! - **All readings of the motion sensor,** as fast as it has them. They get added up with the corrections for [coning and sculling](Integrator), and only 50 times per second, the
//!   filter does its large calculations.
//! - **Movement.** What is wrong with the sensor only shows if it is pushed and turned. A drone that hovers learns nothing about its heading from satellites, nor about
//!   the scales of the gyroscope. [`Navigator::estimate`] tells what is known. One that flies bends and speeds up learns both.
//!
//! # How to begin
//!
//! Before it can navigate, it has to know how it is turned. That is called alignment. A good gyroscope could feel how the Earth turns, and find north from that. A cheap one is off by ten times
//! as much, so there are two other ways:
//!
//! - **On the ground, with a compass:** let it lie still for some seconds with an [`AttitudeFilter`](crate::attitude::AttitudeFilter). [`Aligned::on_ground`] puts that and the compass together.
//! - **In flight, without a compass:** [`Aligner`] needs no guess at all. It compares what the satellites see with what the motion sensor feels. A drone that flies around in a lively way is done after 1 to 2 s.
//!   One that hovers never is. This also helps if the program starts anew in the air.
//!
//! Both only have to be right to about 20°, and say how sure they are. The [`Navigator`] finds the rest while it flies: even if the heading is off by 40° at first, it is right to 0.3° half a minute later, if the drone moves.
//!
//! # How exact it is
//!
//! On 18 recorded flights of a racing drone with up to 21 m/s, with a motion sensor and a truth that are real, and a receiver that is made up:
//!
//! | | Half of all positions are within (CEP) | 95 % are within | RMS of the velocity | Tilt | Heading |
//! |---|---|---|---|---|---|
//! | cheap receiver | 1.5 m | 2.8 m | 0.33 m/s | 0.8° | 1.6° |
//! | receiver with corrections (RTK) | 0.02 m | 0.08 m | 0.27 m/s | 0.9° | 1.3° |
//! | the same, after 5 s without satellites | 1.7 m | 6.3 m | 1.7 m/s | 1.4° | 1.9° |
//!
//! With a cheap receiver, the position is hardly better than what the receiver says, because its errors last for longer than the flight. What the filter adds is the velocity, the orientation, and a position for every moment.
//! The crate `trimline-lab` in the repository has the method, all figures, and what you need to judge your own algorithm in the same way.
//!
//! In simulations, where the sensor scatters as little as its datasheet says and nothing filters it, all of that is better: a tilt and heading of 0.35°, and 7 m after 20 s without satellites. The angles and times
//! under [How to begin](#how-to-begin) are from there too.
//!
//! # Without tuning
//!
//! [`Navigator`] believes the [`Noise`] that you state. [`LearningNavigator`] finds out by itself how much each sensor scatters and drifts. On the flights above, half of its positions after 5 s without satellites are within 1.05 m instead
//! of 1.7 m, although it begins with ten times too much noise. It needs more memory and computing time.
//!
//! # Longer without satellites
//!
//! The rotors of a drone hold it back in proportion to its speed through the air, and its accelerometer feels that. With [`feel_air`](LearningNavigator::feel_air), this keeps the velocity from drifting away, without another sensor.
//! On the same 18 flights, `LearningNavigator<f32, 18>` with it against `LearningNavigator<f32, 27>` without:
//!
//! | After | Half of all positions are within | 95 % are within | RMS of the velocity |
//! |---|---|---|---|
//! | 5 s without satellites | 1.02 m instead of 1.05 m | 5.91 m instead of 7.46 m | 1.16 m/s instead of 1.40 m/s |
//! | 15 s | 5.41 m instead of 7.81 m | 20.61 m instead of 86.28 m | 2.39 m/s instead of 5.82 m/s |
//!
//! The height is not in there, because the air does not help with that. A cheap barometer does, with one more error for its offset: 16, 22 or 28, or 19, 25 or 31 together with the air. With [`feel_pressure`](LearningNavigator::feel_pressure),
//! the height after 15 s was off by 0.6 m instead of 10 m (RMS). The barometer in this trial was made up, after real ones.
//!
//! There is no wind in a hall. With wind, it is only tested in simulations: it finds out about the wind while satellites are there. Later on, it cannot tell a change of the wind from one of its own velocity.
//!
//! # What it costs
//!
//! With 27 errors, 7 KB of memory, and about 340 000 instructions for each of the 50 large steps per second. That is 2 to 4 ms on a chip with 168 MHz. So run it next to the loop that keeps a drone
//! level, and not in it. `boards/emulated` has the figures for the smaller ones.
//!
//! # What it does not do
//!
//! - It takes positions and velocities from a receiver, and not the distances to each satellite. So it needs at least four of them for any help.
//! - The errors of a receiver last for minutes, but the filter believes that each fix has a new one. After standing still for a while, it claims to know the position
//!   better than it does. Give it a larger `sigma` than the receiver claims, or fewer fixes.
//! - Compass and camera: [`Navigator::see`] takes a known direction, and [`Navigator::correct`] anything else, if you work out how it depends on the state.
//!
//! # Where it comes from
//!
//! The equations are those of Paul D. Groves, "Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems", 2nd edition, for the axes of the Earth. His own filter with
//! 15 states is a test for this one, on his data. The differences: errors of the turn are about the axes of the body, as for every [`Rotation`]. There are more of
//! them. And it carries the square root of the covariance, so that `f32` is enough.

mod alignment;
mod earth;
mod increment;
mod learning;
mod state;

pub use alignment::{Aligned, Aligner, Compass};
pub use earth::{EARTH_RATE, Geodetic, Site, gravity};
pub use increment::{Increment, Integrator};
pub use learning::{LearningNavigator, LearningState, source};
use nalgebra::{Matrix2, Matrix3, SMatrix, SVector, Vector2, Vector3, Vector6};
use skeg::{
    Controller, Elapsed,
    kalman::{Estimate, Offset, Prediction, RootEstimate, Step, Verdict},
    manifold::Manifold,
    real::{Real, all_finite, real},
};
use state::{
    ACCEL_OFFSET, ACCEL_SCALE, ACCEL_SKEW, GYRO_OFFSET, POSITION, TURN, VELOCITY, has_air,
    has_barometer, of_motion, sensitivity, wide,
};
pub use state::{Air, BarometerErrors, NavigationState, SensorErrors};

use crate::{Rotation, imu::Imu, series::cross_matrix, time::micros};

/// How far the motion sensor can be trusted.
///
/// The [default](Self::default) comes from recorded flights of a racing drone with an ordinary flight controller (Betaflight). It is ten to thirty times more than what datasheets say, because there is more than the noise of the chip: vibration,
/// clocks that do not quite fit, and filters of the flight controller, which hold back what really pushes. With the figures of a datasheet, the filter believes itself far too much, and gets worse. If your sensor is mounted softly and nobody filters it, try less.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Noise<T> {
    /// How much the gyroscope scatters, in rad/s/√Hz. After a second, the angle is off by about this many radians.
    pub gyro: T,
    /// How much the accelerometer scatters, in m/s²/√Hz. After a second, the velocity is off by about this many m/s.
    pub accel: T,
    /// How fast the gyroscope's offset wanders, in rad/s²/√Hz.
    pub gyro_drift: T,
    /// How fast the accelerometer's offset wanders, in m/s³/√Hz.
    pub accel_drift: T,
    /// How fast the wind changes, in m/s²/√Hz. After a second, it is different by about this many m/s. Only for [navigators that feel the air](Navigator::feel_air).
    pub wind: T,
    /// How far off a barometer is, in m, if its readings of 0.2 s are averaged. Only for [navigators that use one](Navigator::feel_pressure), and so is the next one.
    pub pressure: T,
    /// How fast the offset of a barometer wanders, in m/√s. After a second, it is off by about this many meters more. The weather changes slowly, but doors, gusts, and the warmth of the chip do not.
    pub pressure_drift: T,
}

impl<T: Real> Default for Noise<T> {
    /// 0.005 rad/s/√Hz, 0.3 m/s²/√Hz, 0.000 02 rad/s²/√Hz, 0.001 m/s³/√Hz, 0.3 m/s²/√Hz, 0.3 m and 0.1 m/√s.
    fn default() -> Self {
        Self {
            gyro: real(0.005),
            accel: real(0.3),
            gyro_drift: real(0.000_02),
            accel_drift: real(0.001),
            wind: real(0.3),
            pressure: real(0.3),
            pressure_drift: real(0.1),
        }
    }
}

impl<T: Real> Noise<T> {
    /// Ten times the [default](Self::default) for the motion sensor: 0.05 rad/s/√Hz and 3 m/s²/√Hz. Three times for a barometer. The drifts are the same.
    ///
    /// A first guess for a [`LearningNavigator`], which finds the right one. It is better to begin with too much.
    #[must_use]
    pub fn cautious() -> Self {
        let usual = Self::default();
        Self {
            gyro: usual.gyro * real(10.0),
            accel: usual.accel * real(10.0),
            pressure: usual.pressure * real(3.0),
            ..usual
        }
    }
}

/// How far off the start usually is: standard deviations on each axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Uncertainty<T> {
    /// In m.
    pub position: T,
    /// In m/s.
    pub velocity: T,
    /// How far up may be off, in rad.
    pub tilt: T,
    /// The same for the direction on the map, in rad.
    pub heading: T,
    /// In m/s².
    pub accel_offset: T,
    /// In rad/s.
    pub gyro_offset: T,
    /// As a part of 1, for both sensors.
    pub scale: T,
    /// How far the axes are from right angles, in rad, for both sensors.
    pub skew: T,
    /// In m/s, to the east and to the north.
    pub wind: T,
    /// The resistance of the air, in 1/s. See [`Air::drag`].
    pub drag: T,
    /// The offset of the barometer, in m.
    pub pressure_offset: T,
}

impl<T: Real> Default for Uncertainty<T> {
    /// 5 m, 0.5 m/s, 2°, 10°, 0.2 m/s², 0.01 rad/s, 1 %, 0.01 rad, 4 m/s, 0.1 per second and 300 m.
    fn default() -> Self {
        Self {
            position: real(5.0),
            velocity: real(0.5),
            tilt: real(0.035),
            heading: real(0.175),
            accel_offset: real(0.2),
            gyro_offset: real(0.01),
            scale: real(0.01),
            skew: real(0.01),
            wind: real(4.0),
            drag: real(0.1),
            pressure_offset: real(300.0),
        }
    }
}

/// What a satellite receiver says.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Fix<T> {
    /// Where its antenna is, in m from the center of the Earth. See [`Geodetic::to_ecef`].
    pub position: Vector3<f64>,
    /// How fast that moves over the ground, in m/s along the axes of the Earth.
    pub velocity: Vector3<T>,
    /// The standard deviations of the position to the east, to the north and upwards, in m.
    pub position_sigma: Vector3<T>,
    /// The same for the velocity, in m/s.
    pub velocity_sigma: Vector3<T>,
}

impl<T: Real> Fix<T> {
    /// A fix that is off by `across` m to each side and by `upwards` m in height, and whose velocity is off by `speed` m/s on each axis.
    #[must_use]
    pub const fn new(
        position: Vector3<f64>,
        velocity: Vector3<T>,
        across: T,
        upwards: T,
        speed: T,
    ) -> Self {
        Self {
            position,
            velocity,
            position_sigma: Vector3::new(across, across, upwards),
            velocity_sigma: Vector3::new(speed, speed, speed),
        }
    }
}

/// Whether all numbers of a fix make sense, and those of its age.
fn is_valid_fix<T: Real>(fix: &Fix<T>, age: T) -> bool {
    age >= T::zero()
        && all_finite(&fix.position)
        && all_finite(&fix.velocity)
        && [fix.position_sigma, fix.velocity_sigma]
            .iter()
            .all(|sigma| sigma.iter().all(|x| *x > T::zero()))
}

/// Where something is right now.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Whereabouts<T> {
    /// In m from the center of the Earth.
    pub position: Vector3<f64>,
    /// Over the ground, in m/s along the axes of the Earth.
    pub velocity: Vector3<T>,
    /// Turns directions as the body sees them into those of the Earth.
    pub orientation: Rotation<T>,
    /// How fast it turns about its own axes, in rad/s, corrected.
    pub rate: Vector3<T>,
}

/// Where it was, for fixes that come late.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
struct Past<T> {
    /// When, in µs since the start.
    micros: u64,
    position: Vector3<f64>,
    velocity: Vector3<T>,
    orientation: Rotation<T>,
    rate: Vector3<T>,
}

/// What a [`Navigator`] knows.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct NavigatorState<T, const N: usize, const K: usize> {
    /// At the end of the last large step.
    known: RootEstimate<T, N, NavigationState<T>>,
    /// When that was, in µs since the start.
    micros: u64,
    /// What has been felt since then, corrected, and the plain sum of the readings.
    recent: Integrator<T>,
    raw: Imu<T>,
    /// The last turning rate, corrected.
    rate: Vector3<T>,
    /// The ends of the last large steps, the newest one last.
    past: heapless::Vec<Past<T>, K>,
    /// What was felt of the air since that was last used.
    breeze: Breeze<T>,
    /// What the barometer said since that was last used.
    pressed: Pressed<T>,
}

/// What the accelerometer felt sideways, compared to what the air should do.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
struct Breeze<T> {
    /// Felt minus expected along x and y, added up over time, in m/s.
    difference: Vector2<T>,
    /// The sum of the readings, each times its seconds.
    raw: Vector3<T>,
    seconds: T,
}

impl<T: Real> Breeze<T> {
    fn nothing() -> Self {
        Self {
            difference: Vector2::zeros(),
            raw: Vector3::zeros(),
            seconds: T::zero(),
        }
    }
}

/// What a barometer said since that was last used.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct Pressed<T> {
    /// The sum of the heights that it told, each less the climb until then, in m. So they are all from the same moment, and a better estimate of the present height changes nothing about them.
    told: T,
    /// How many of them, as a number to calculate with.
    count: T,
    /// How much higher the body is at the end of the last large step than when they were last used, in m.
    climb: T,
    /// How fast it rises, in m/s.
    rising: T,
    /// When they were last used, in µs since the start.
    used: u64,
}

impl<T: Real> Pressed<T> {
    fn nothing() -> Self {
        Self {
            told: T::zero(),
            count: T::zero(),
            climb: T::zero(),
            rising: T::zero(),
            used: 0,
        }
    }
}

/// How high something is where the air has this pressure in Pa, in m above the sea on a day with standard weather.
///
/// This is the formula that all altimeters use (the lowest layer of the ISA). It needs no temperature, so on a hot or cold day, 100 m are up to about 10 m more or less in truth.
#[must_use]
pub fn pressure_height<T: Real>(pascals: T) -> T {
    let part = (pascals / real(101_325.0)).ln() * real(0.190_263);
    // exp(x) - 1 keeps all digits of small heights.
    part.exp_m1() * real(-44_330.8)
}

/// An error-state Kalman filter for a motion sensor and a satellite receiver. See the [module docs](self).
///
/// `N` is how many errors it estimates: 15, 21 or 27. Add 3 if it should [feel the air](Self::feel_air), and 1 for [a barometer](Self::feel_pressure). `K` is how many large steps it remembers for fixes that come late. With 50 of them per second, 16 are enough for
/// 0.3 s, which is more than usual receivers need.
#[derive(Clone, Debug)]
#[doc(alias = "INS")]
#[doc(alias = "GNSS")]
#[doc(alias = "GPS")]
#[doc(alias = "ESKF")]
pub struct Navigator<T, const N: usize, const K: usize = 16> {
    noise: Noise<T>,
    /// In seconds.
    interval: T,
    antenna: Vector3<T>,
    gate: Option<T>,
    state: NavigatorState<T, N, K>,
}

impl<T: Real, const N: usize, const K: usize> Navigator<T, N, K> {
    /// Starts here, give or take `uncertainty`.
    #[must_use]
    pub fn new(noise: Noise<T>, start: NavigationState<T>, uncertainty: &Uncertainty<T>) -> Self {
        const {
            assert!(
                of_motion(N) == 15 || of_motion(N) == 21 || of_motion(N) == 27,
                "a navigator has 15, 21 or 27 errors, and 3 more for the air, and 1 more for a barometer"
            );
            assert!(K >= 2, "it has to remember at least two steps");
        }
        let square = |x: T| x * x;
        // Up, as the body sees it. The ellipsoid makes less than 0.2° of difference.
        let up = start
            .orientation
            .inverse()
            .act(&start.position.normalize().map(real::<T>));
        let vertical = up * up.transpose();
        let level = Matrix3::identity() - vertical;
        let turn = level * square(uncertainty.tilt) + vertical * square(uncertainty.heading);
        let mut covariance = SMatrix::<T, N, N>::zeros();
        covariance
            .fixed_view_mut::<3, 3>(TURN, TURN)
            .copy_from(&turn);
        let others = [
            uncertainty.velocity,
            uncertainty.position,
            uncertainty.accel_offset,
            uncertainty.gyro_offset,
            uncertainty.scale,
            uncertainty.scale,
            uncertainty.skew,
            uncertainty.skew,
        ];
        for i in VELOCITY..of_motion(N) {
            covariance[(i, i)] = square(others[i / 3 - 1]);
        }
        if has_air(N) {
            let of_air = [uncertainty.wind, uncertainty.wind, uncertainty.drag];
            for (i, sigma) in of_air.into_iter().enumerate() {
                let i = of_motion(N) + i;
                covariance[(i, i)] = square(sigma);
            }
        }
        if has_barometer(N) {
            covariance[(N - 1, N - 1)] = square(uncertainty.pressure_offset);
        }
        Self {
            noise,
            interval: real(0.02),
            antenna: Vector3::zeros(),
            gate: None,
            state: NavigatorState {
                known: RootEstimate::new(Estimate::new(start, covariance)),
                micros: 0,
                recent: Integrator::new(),
                raw: Imu {
                    gyro: Vector3::zeros(),
                    accel: Vector3::zeros(),
                },
                rate: Vector3::zeros(),
                past: heapless::Vec::new(),
                breeze: Breeze::nothing(),
                pressed: Pressed::nothing(),
            },
        }
    }

    /// Where the antenna of the receiver is, seen from the motion sensor, in m along the axes of the body. It is at the same place unless you say so.
    ///
    /// Every turn of the body moves an antenna that is somewhere else.
    #[must_use]
    pub const fn with_antenna(mut self, antenna: Vector3<T>) -> Self {
        self.antenna = antenna;
        self
    }

    /// Does the large calculations every so many seconds. It is 0.02 unless you change it. More than 0.05 makes it less precise.
    ///
    /// # Panics
    ///
    /// If that is not above 0.
    #[must_use]
    pub fn with_interval(mut self, seconds: T) -> Self {
        assert!(seconds > T::zero(), "an interval must be above 0");
        self.interval = seconds;
        self
    }

    /// Ignores fixes that are further off than so many standard deviations, such as 5. It takes all of them unless you say so.
    ///
    /// If it is wrong and very sure about it, it ignores what is right. So watch the [verdicts](Self::receive), and start anew if many in a row are not accepted.
    #[must_use]
    pub const fn with_gate(mut self, sigmas: T) -> Self {
        self.gate = Some(sigmas);
        self
    }

    /// What it knows about all errors, and how sure it is. This is from the end of the last large step, up to an interval ago.
    #[must_use]
    pub const fn estimate(&self) -> &Estimate<T, N, NavigationState<T>> {
        self.state.known.estimate()
    }

    /// Where it is at the last reading.
    #[must_use]
    pub fn now(&self) -> Whereabouts<T> {
        let known = &self.estimate().mean;
        let recent = self.state.recent.sum();
        let here = if recent.seconds > T::zero() {
            known.moved(recent)
        } else {
            *known
        };
        Whereabouts {
            position: here.position,
            velocity: here.velocity,
            orientation: here.orientation,
            rate: self.state.rate,
        }
    }

    /// Adds a reading, and says whether it is time for a large step. `None` if it makes no sense.
    fn feel(&mut self, reading: &Imu<T>, time: Elapsed<T>) -> Option<bool> {
        if !(all_finite(&reading.gyro) && all_finite(&reading.accel) && time.is_valid()) {
            return None;
        }
        let seconds = time.since_last;
        let corrected = self.estimate().mean.sensor.correct(reading);
        let state = &mut self.state;
        state.rate = corrected.gyro;
        state.recent.add(&corrected, seconds);
        state.raw.gyro += reading.gyro * seconds;
        state.raw.accel += reading.accel * seconds;
        // Rounding must not make it wait for one more reading.
        Some(state.recent.sum().seconds > self.interval * real(0.999))
    }

    /// Brings the filter to the time of the last reading, and tells how it got there.
    fn advance(&mut self) -> Step<T, N, NavigationState<T>> {
        let state = &mut self.state;
        let zero = Vector3::zeros();
        let raw = Imu {
            gyro: zero,
            accel: zero,
        };
        let raw = core::mem::replace(&mut state.raw, raw);
        let increment = state.recent.take();
        let known = &state.known.estimate().mean;
        let step = known.step(&increment, &raw, &self.noise);
        if has_air(N) {
            // As it was in the middle of the step.
            let half = real::<T>(0.5);
            let middle = NavigationState {
                velocity: (known.velocity + step.state.velocity) * half,
                orientation: known.orientation * Rotation::exp(&(increment.turned.log() * half)),
                ..*known
            };
            let sensor = &known.sensor;
            let felt = sensor.accel_matrix * (raw.accel - sensor.accel_offset * increment.seconds);
            let expected = middle.through_air() * (-known.air.drag * increment.seconds);
            state.breeze.difference += (felt - expected).xy();
            state.breeze.raw += raw.accel;
            state.breeze.seconds += increment.seconds;
        }
        if has_barometer(N) {
            let up = step.state.position.normalize().map(real::<T>);
            let moved = (step.state.position - known.position).map(real::<T>);
            state.pressed.climb += up.dot(&moved);
            state.pressed.rising = up.dot(&step.state.velocity);
        }
        state.known = state.known.moved(&step);
        state.micros += micros(increment.seconds);
        if state.past.is_full() {
            state.past.remove(0);
        }
        let here = Self::remember(state);
        // There is room, because the oldest one is gone.
        let _ = state.past.push(here);
        step
    }

    /// What to remember of the present.
    fn remember(state: &NavigatorState<T, N, K>) -> Past<T> {
        let known = &state.known.estimate().mean;
        Past {
            micros: state.micros,
            position: known.position,
            velocity: known.velocity,
            orientation: known.orientation,
            rate: state.rate,
        }
    }

    /// Where it was `age` seconds before the last reading. `None` if that is too long ago.
    fn at(&self, age: T) -> Option<Past<T>> {
        let state = &self.state;
        let now = state.micros + micros(state.recent.sum().seconds);
        let when = now.checked_sub(micros(age))?;
        let after = state.past.iter().position(|past| past.micros > when);
        let (from, to) = if let Some(after) = after {
            // Between two of them.
            (state.past[after.checked_sub(1)?], state.past[after])
        } else {
            let here = Self::remember(state);
            if when == here.micros || state.recent.sum().seconds <= T::zero() {
                return Some(here);
            }
            // Since the last large step.
            let last = self.now();
            let to = Past {
                micros: now,
                position: last.position,
                velocity: last.velocity,
                orientation: last.orientation,
                rate: last.rate,
            };
            (here, to)
        };
        // Neither is longer than a few seconds, so that an `f32` has enough digits.
        let seconds = |micros: u64| real::<T>(micros as f64 * 1e-6);
        let (whole, some) = (
            seconds(to.micros - from.micros),
            seconds(when - from.micros),
        );
        let part = some / whole;
        let faster = to.velocity - from.velocity;
        let half = real::<T>(0.5);
        let turn = (from.orientation.inverse() * to.orientation).log();
        Some(Past {
            micros: when,
            position: from.position + wide(&((from.velocity + faster * (part * half)) * some)),
            velocity: from.velocity + faster * part,
            orientation: from.orientation * Rotation::exp(&(turn * part)),
            rate: from.rate + (to.rate - from.rate) * part,
        })
    }

    /// How errors of the filter's state show in a moment before it, or shortly after it: those of the position, the velocity, and the turn about the axes that the
    /// body had then.
    fn seen_from(&self, then: &Past<T>) -> SMatrix<T, 9, N> {
        let known = &self.estimate().mean;
        let micros = self.state.micros as f64 - then.micros as f64;
        let lag = real::<T>(micros * 1e-6);
        let half = real::<T>(0.5);
        let fall = gravity(&known.position.map(real::<T>)) * lag;
        // What the accelerometer added since then.
        let faster = known.velocity - then.velocity - fall;
        let moved = (known.position - then.position).map(real::<T>);
        let further = moved - (then.velocity + fall * half) * lag;
        let turned = known.orientation.matrix();
        // The body turned meanwhile, so what is wrong with the accelerometer pushed along the axes in the middle.
        let turn = (then.orientation.inverse() * known.orientation).log();
        let middle = then.orientation * Rotation::exp(&(turn * half));
        let mut accel = sensitivity(&known.sensor.accel_matrix, &middle.inverse().act(&faster));
        accel[0] *= lag;

        let mut seen = SMatrix::<T, 9, N>::zeros();
        let mut put = |row: usize, column: usize, block: Matrix3<T>| {
            if column + 3 <= of_motion(N) {
                seen.fixed_view_mut::<3, 3>(row, column).copy_from(&block);
            }
        };
        let one = Matrix3::identity();
        put(0, POSITION, one);
        put(0, VELOCITY, one * -lag);
        put(0, TURN, cross_matrix(&(further - faster * lag)) * turned);
        put(3, VELOCITY, one);
        put(3, TURN, cross_matrix(&faster) * turned);
        let columns = [ACCEL_OFFSET, ACCEL_SCALE, ACCEL_SKEW];
        for (by, column) in accel.into_iter().zip(columns) {
            let by = middle.matrix() * by;
            put(0, column, by * (half * lag));
            put(3, column, -by);
        }
        put(6, TURN, then.orientation.inverse().matrix() * turned);
        put(6, GYRO_OFFSET, known.sensor.gyro_matrix * lag);
        seen
    }

    /// Uses a fix of the satellite receiver that was true `age` seconds before the last reading of the motion sensor. Cheap receivers take 0.1 to 0.2 s. Find out what yours
    /// needs: 0.1 s at 10 m/s is 1 m.
    ///
    /// The verdict tells how well it fitted. `None` if it is older than what the filter remembers, or if a number makes no sense. Nothing changes then.
    pub fn receive(&mut self, fix: &Fix<T>, age: T) -> Option<Verdict<T>> {
        let expected = self.expect(fix, age)?;
        let mut noise = SMatrix::<T, 6, 6>::zeros();
        for (i, sigma) in [fix.position_sigma, fix.velocity_sigma].iter().enumerate() {
            noise
                .fixed_view_mut::<3, 3>(3 * i, 3 * i)
                .copy_from(&expected.along(sigma));
        }
        Some(self.correct(expected.residual, expected.jacobian, noise))
    }

    /// Compares a fix with what the filter knows. `None` if it is too old or makes no sense.
    fn expect(&self, fix: &Fix<T>, age: T) -> Option<Expected<T, N>> {
        if !is_valid_fix(fix, age) {
            return None;
        }
        let then = self.at(age)?;
        let turned = then.orientation.matrix();
        let swing = then.rate.cross(&self.antenna);
        let position = (fix.position - then.position).map(real::<T>);
        let position = position - turned * self.antenna;
        let velocity = fix.velocity - then.velocity - turned * swing;
        let residual = Vector6::from_fn(|i, _| if i < 3 { position[i] } else { velocity[i - 3] });

        let seen = self.seen_from(&then);
        let turn = seen.fixed_view::<3, N>(6, 0);
        let mut jacobian = seen.fixed_view::<6, N>(0, 0).into_owned();
        let levers = [
            turned * cross_matrix(&self.antenna),
            turned * cross_matrix(&swing),
        ];
        for (row, lever) in [0, 3].into_iter().zip(levers) {
            let mut rows = jacobian.fixed_view_mut::<3, N>(row, 0);
            rows -= lever * turn;
        }
        // The offset of the gyroscope also makes the antenna swing.
        let by_rate =
            turned * cross_matrix(&self.antenna) * self.estimate().mean.sensor.gyro_matrix;
        let mut rows = jacobian.fixed_view_mut::<3, 3>(3, GYRO_OFFSET);
        rows += by_rate;

        Some(Expected {
            residual,
            jacobian,
            level: Geodetic::from_ecef(&then.position).level::<T>().matrix(),
        })
    }

    /// Uses the resistance of the air: a drone that moves is held back by its rotors, and its accelerometer feels that along x and y. So it knows how fast it moves through the air,
    /// without any other sensor. While satellites are there, it finds out about the wind and about its own resistance, and without them, its velocity drifts no further than the wind changes.
    ///
    /// Call this about five times per second **while it flies** and nothing else touches it. On the ground or in a hand, something else pushes, and it would learn nonsense. It uses everything
    /// since the last call. If that is more than a second ago, it starts over and gives `None`, as it does after less than 0.05 s.
    ///
    /// # How far it can be trusted
    ///
    /// It only knows [resistance in proportion to the speed](crate::rotors::Drag). On 36 recorded flights of a racing drone, that was off by 0.1 to 0.35 m/s² up to about 10 m/s, and by 0.5 to 1.6 m/s² in most flights with
    /// 20 m/s. These errors last as long as a curve does, so it counts them as 0.3 m/s² and a tenth of the speed per second.
    /// It knows nothing about air that moves up or down. So for a body that leans, it ignores what such a draught could explain.
    ///
    /// This needs a navigator with 18, 24 or 30 errors, or with 19, 25 or 31. For others, it does not compile.
    pub fn feel_air(&mut self) -> Option<Verdict<T>> {
        let Felt {
            residual,
            slope,
            noise,
        } = self.breeze()?;
        Some(self.correct(residual, slope, noise))
    }

    /// The average difference between what was felt of the air and what was expected. Starts over.
    fn breeze(&mut self) -> Option<Felt<T, N>> {
        const { assert!(has_air(N), "this number of errors does not include the air") }
        let Breeze {
            difference,
            raw,
            seconds,
        } = core::mem::replace(&mut self.state.breeze, Breeze::nothing());
        if !(seconds >= real(0.05) && seconds <= real(1.0)) {
            return None;
        }
        let known = &self.estimate().mean;
        let speed = known.through_air().norm();
        let sigma = real::<T>(ROUGH) + real::<T>(ROUGHER) * speed;
        let up = known.position.normalize().map(real::<T>);
        let up = known.orientation.inverse().act(&up).xy();
        let draught = up * (known.air.drag * real(DRAUGHT));
        Some(Felt {
            residual: difference / seconds,
            slope: known.air_slope::<N>(&(raw / seconds)),
            noise: Matrix2::identity() * (sigma * sigma) + draught * draught.transpose(),
        })
    }

    /// Uses the pressure of the air in Pa, from a barometer. Call this with every reading, up to about 100 times per second.
    ///
    /// It adds up what it gets, and corrects itself five times per second, with the average. Then it gives a verdict, and `None` otherwise. It also gives `None` for a pressure that makes no sense.
    ///
    /// A barometer is good to some decimeters for a while, but nobody knows its offset. While satellites are there, it finds that out, and without them, its height drifts no further than the offset
    /// does. So a new barometer in a new place needs no setup.
    ///
    /// # How far it can be trusted
    ///
    /// - **Air that rushes past** changes the pressure in the case, with the square of the speed. That can be 0.5 m at 10 m/s and 2 m at 20 m/s, or a lot more if the case has a hole at the wrong place.
    /// - **Close to the ground,** the propellers push air under the drone. Then it seems to be lower than it is, by up to about a meter.
    /// - **On a hot or cold day,** see [`pressure_height`].
    /// - **Sunlight and wind** on the chip itself make jumps of meters. Put a piece of open foam on it.
    ///
    /// This needs a navigator with 16, 22 or 28 errors, or with 19, 25 or 31. For others, it does not compile.
    pub fn feel_pressure(&mut self, pascals: T) -> Option<Verdict<T>> {
        let (higher, slope) = self.press(pascals)?;
        let sigma = self.noise.pressure;
        Some(self.correct(
            SVector::from([higher]),
            slope,
            SMatrix::from([[sigma * sigma]]),
        ))
    }

    /// Adds a reading of a barometer. If it is time to use them, how much higher they were on average than expected, and how that changes with the state.
    fn press(&mut self, pascals: T) -> Option<(T, SMatrix<T, 1, N>)> {
        const {
            assert!(
                has_barometer(N),
                "this number of errors does not include a barometer"
            );
        }
        // From below the Dead Sea to where no propeller works.
        if !(pascals > real(10_000.0) && pascals < real(120_000.0)) {
            return None;
        }
        let known = &self.state.known.estimate().mean;
        let pressed = &mut self.state.pressed;
        let recent = self.state.recent.sum().seconds;
        let now = self.state.micros + micros(recent);
        let since = now.saturating_sub(pressed.used);
        if since > STALE {
            // The climb since the older ones is not certain any more.
            pressed.told = T::zero();
            pressed.count = T::zero();
        }
        pressed.told += pressure_height(pascals) - pressed.climb - pressed.rising * recent;
        pressed.count += T::one();
        if since < PRESSED {
            return None;
        }
        let height = real::<T>(Geodetic::from_ecef(&known.position).height);
        let higher = pressed.told / pressed.count + pressed.climb - height - known.barometer.offset;
        *pressed = Pressed {
            rising: pressed.rising,
            used: now,
            ..Pressed::nothing()
        };
        Some((higher, known.pressure_slope()))
    }

    /// Uses a direction that is known, such as that of the Earth's magnetic field from a compass. `seen` is along the axes of the body and `known` along those of the Earth. Both have the length
    /// 1, and `sigma` is how far `seen` is off, in rad.
    ///
    /// It takes it for the end of the last large step, which is up to an interval ago. [`Geodetic::level`] turns a direction on a map into one along the axes of the Earth.
    pub fn see(&mut self, seen: &Vector3<T>, known: &Vector3<T>, sigma: T) -> Verdict<T> {
        let expected = self.estimate().mean.orientation.inverse().act(known);
        let mut jacobian = SMatrix::<T, 3, N>::zeros();
        jacobian
            .fixed_view_mut::<3, 3>(0, TURN)
            .copy_from(&cross_matrix(&expected));
        self.correct(
            seen - expected,
            jacobian,
            Matrix3::identity() * (sigma * sigma),
        )
    }

    /// Uses anything else that depends on the state at the end of the last large step, see [`estimate`](Self::estimate): how far a reading is from what that state
    /// predicts, how it changes with each number of a [step](NavigationState#steps), and the covariance of its noise.
    pub fn correct<const M: usize>(
        &mut self,
        residual: SVector<T, M>,
        jacobian: SMatrix<T, M, N>,
        noise: SMatrix<T, M, M>,
    ) -> Verdict<T> {
        let correction = Prediction::from_root(&self.state.known)
            .with_gate(self.gate)
            .correct(residual, jacobian, noise, &mut Offset::default());
        let verdict = correction.fused().verdict;
        let accepted = verdict.accepted && self.adopt(correction.known());
        Verdict {
            accepted,
            ..verdict
        }
    }

    /// Goes on from a better estimate of the same moment. `false` if that makes no sense.
    fn adopt(&mut self, known: RootEstimate<T, N, NavigationState<T>>) -> bool {
        if !known.estimate().mean.is_finite() {
            return false;
        }
        let before = self.estimate().mean;
        // What it remembers was wrong in the same way.
        let step: SVector<T, N> = known.estimate().mean.minus(&before);
        for i in 0..self.state.past.len() {
            let change = self.seen_from(&self.state.past[i]) * step;
            let part = |row: usize| change.fixed_rows::<3>(row).into_owned();
            let past = &mut self.state.past[i];
            past.position += wide(&part(0));
            past.velocity += part(3);
            past.orientation = past.orientation * Rotation::exp(&part(6));
            past.rate -= before.sensor.gyro_matrix * step.fixed_rows::<3>(GYRO_OFFSET);
        }
        let breeze = &mut self.state.breeze;
        if breeze.seconds > T::zero() {
            let slope = before.air_slope::<N>(&(breeze.raw / breeze.seconds));
            breeze.difference -= slope * step * breeze.seconds;
        }
        self.state.known = known;
        true
    }
}

/// How far off the resistance of the air is, in m/s², and how much more for each m/s.
const ROUGH: f64 = 0.3;
const ROUGHER: f64 = 0.1;

/// How fast air may move up or down, in m/s. Much more than it does, so that whatever could come from that does not count.
const DRAUGHT: f64 = 20.0;

/// How many µs of readings of a barometer it uses at once. Each correction takes time, and they do not get better any faster.
const PRESSED: u64 = 199_000;

/// After how many µs it forgets readings that it has not used yet.
const STALE: u64 = 1_000_000;

/// What the accelerometer felt of the air.
struct Felt<T, const N: usize> {
    /// Along x and y of the body, in m/s², compared to what the filter predicts.
    residual: Vector2<T>,
    /// How that changes with the state.
    slope: SMatrix<T, 2, N>,
    noise: Matrix2<T>,
}

/// How far a fix is from what the filter predicts.
struct Expected<T, const N: usize> {
    /// Position and velocity along the axes of the Earth.
    residual: Vector6<T>,
    /// How that changes with the state.
    jacobian: SMatrix<T, 6, N>,
    /// From the axes of a map to those of the Earth.
    level: Matrix3<T>,
}

impl<T: Real, const N: usize> Expected<T, N> {
    /// The covariance along the axes of the Earth, from standard deviations along those of a map.
    fn along(&self, sigma: &Vector3<T>) -> Matrix3<T> {
        let squares = Matrix3::from_diagonal(&sigma.component_mul(sigma));
        self.level * squares * self.level.transpose()
    }
}

impl<T: Real, const N: usize, const K: usize> Controller for Navigator<T, N, K> {
    type Scalar = T;
    type Input = Imu<T>;
    type Output = Whereabouts<T>;
    type State = NavigatorState<T, N, K>;

    /// Uses a reading of the motion sensor that is the average since the last one, and says where it is now. [`Elapsed::give_or_take`] makes no difference.
    ///
    /// `None` if a number or the time makes no sense. Then nothing changes, and the time to the next reading counts from the last one that was used.
    fn step(&mut self, reading: &Imu<T>, time: Elapsed<T>) -> Option<Whereabouts<T>> {
        if self.feel(reading, time)? {
            self.advance();
        }
        Some(self.now())
    }

    fn state(&self) -> Self::State {
        self.state.clone()
    }

    fn restore(&mut self, state: Self::State) {
        self.state = state;
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    /// How an error at some moment shows later on, and the other way round, has to fit together.
    #[test]
    fn errors_of_the_past_follow_from_those_of_now() {
        let place = Geodetic {
            latitude: 0.6,
            longitude: -2.0,
            height: 500.0,
        };
        let start = NavigationState::<f64> {
            position: place.to_ecef(),
            velocity: Vector3::new(12.0, -7.0, 3.0),
            orientation: Rotation::exp(&Vector3::new(0.3, -0.2, 2.0)),
            sensor: SensorErrors::none(),
            air: Air::still(),
            barometer: BarometerErrors::none(),
        };
        let fly = |from: NavigationState<f64>| {
            let mut all =
                Navigator::<f64, 27, 16>::new(Noise::default(), from, &Uncertainty::default());
            for i in 0..200 {
                let t = f64::from(i) * 0.001;
                let reading = Imu {
                    gyro: Vector3::new(0.5, -0.4, 1.0),
                    accel: Vector3::new(3.0 + 10.0 * t, -4.0, 14.0 - 20.0 * t),
                };
                all.step(&reading, Elapsed::seconds(0.001)).unwrap();
            }
            all
        };
        let known = fly(start);
        for age in [0.0, 0.013, 0.1, 0.18] {
            let then = known.at(age).unwrap();
            let seen = known.seen_from(&then);
            for column in (0..12).chain(15..18).chain(21..24) {
                let small = 1e-3;
                let mut change = SVector::<f64, 27>::zeros();
                change[column] = small;
                let other = fly(start.plus(&change));
                let now: SVector<f64, 27> = other.estimate().mean.minus(&known.estimate().mean);
                let past = other.at(age).unwrap();
                let turn: Vector3<f64> = (then.orientation.inverse() * past.orientation).log();
                let claimed = seen * now;
                let position = past.position - then.position;
                let velocity = past.velocity - then.velocity;
                let off = [
                    (claimed.fixed_rows::<3>(0) - position).norm(),
                    (claimed.fixed_rows::<3>(3) - velocity).norm(),
                    (claimed.fixed_rows::<3>(6) - turn).norm(),
                ];
                // 2 % of an error of 0.001.
                assert!(off.iter().all(|off| *off < 2e-5), "{age} {column}: {off:?}");
            }
        }
        assert_eq!(known.at(0.5), None);
    }
}
