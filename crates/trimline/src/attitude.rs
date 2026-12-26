//! How something is turned, from a gyroscope and what shows directions.
//!
//! - [`AttitudeFilter`] says which way is up, from a gyroscope and an accelerometer. It is ready to use.
//! - [`Gyroscope`] and [`Direction`] are parts for a Kalman filter of your own, for instance with a compass, a sun sensor
//!   or a camera that sees stars.
//!
//! # Which way is up
//!
//! [`AttitudeFilter`] is a Kalman filter for orientation. The gyroscope says how the board
//! turns, and that is precise for seconds but drifts over minutes. The accelerometer feels
//! gravity, which never drifts, but every shake disturbs it. The filter takes the best of both,
//! and finds out how far off the gyroscope is on the way.
//!
//! ```
//! use trimline::{attitude::{AttitudeFilter, Noise}, imu::Imu};
//! use skeg::{Controller, Elapsed};
//!
//! let mut filter = AttitudeFilter::new(Noise::default());
//!
//! // Lying on its side: gravity is felt along y and not along z.
//! let reading = Imu::from_dps_and_g([0.0_f32, 0.0, 0.0], [0.0, 1.0, 0.0]);
//! let attitude = filter.step(&reading, Elapsed::START).expect("gravity can be felt");
//! assert!((attitude.roll().to_degrees() - 90.0).abs() < 0.01);
//! ```
//!
//! # What it cannot know
//!
//! - **North.** Gravity says nothing about it. [`Attitude::yaw`] starts at 0 and drifts, and
//!   [`Attitude::yaw_sigma`] says how far. Only a compass or a camera could help, see
//!   [`Direction`].
//! - **The gyroscope's error around the vertical axis while it moves.** Gravity says nothing about that either. It learns it
//!   when the board lies still, because then the gyroscope reads nothing but its error. See [`Noise::rest`].
//! - **Tilt while it speeds up steadily.** In a car that accelerates with 1 m/s², "up" is felt 6°
//!   off. The filter bridges that with the gyroscope. If it lay still for a minute before, it is off by 0.3° after 2
//!   seconds, by 2.5° after 10, and by all of it after 20. After 5 seconds of rest, it is off by all of it after 10. It
//!   ends when the push does. If the push is there from the first reading, nothing gives it away. The same goes for a long
//!   curve. [`Attitude::tilt_sigma`] does not know about that.
//! - **How a drone leans.** Propellers push along the axis of the drone, and so that is what the accelerometer feels, however
//!   it is tilted. Only the drag of the air gives it away. Without drag, such as in a simple simulation, the filter
//!   slowly comes to believe that the drone is level. A drone that leans for more than some seconds needs to know its
//!   velocity, for instance from a satellite receiver or a camera. That is navigation, and not in this library yet.
//!
//! # How exact it is
//!
//! In simulations of a hand that swings the board by about 15° around each axis, with a cheap
//! gyroscope that nobody calibrated, for two minutes:
//!
//! | Distance to the joint | Typical error of the tilt | In 95 % of all cases |
//! |---|---|---|
//! | 0 | 0.1° | 0.2° |
//! | 10 cm | 0.2° to 0.3° | 0.4° to 0.5° |
//! | 20 cm | 0.4° to 0.5° | 0.7° to 0.9° |
//! | 35 cm | 0.7° to 1.2° | 1.1° to 2.6° |
//!
//! The larger figure is for a board that is beside the joint, the smaller one for a board that hangs below it.
//! That is if it **lies still for 5 seconds first**, because the filter learns the gyroscope's
//! offset only then. After 1.5 seconds, 1° is typical at 20 cm, and 3.5° is possible. If it moves from the
//! start, 1° to 4° are typical until it lies still for the first time, and 10° are possible at 35 cm.
//! [`Attitude::tilt_sigma`] says so, and is careful: usually the error is less than half of it. With an offset that you
//! [know](AttitudeFilter::with_bias), it need not wait.
//!
//! Vibration of up to 5 m/s² at 100 Hz makes no difference if the sensor is read 500 times per second. With 10 m/s², 0.5° are
//! typical. If the sensor is read more slowly, let its own low-pass filter take out what is faster than half of that.
//!
//! # What it needs
//!
//! - Both sensors read at the same moment, 50 times per second or more. The turning rate between
//!   two readings is taken to change evenly.
//! - A gyroscope that does not hit its limit. The filter cannot tell. It is off by what
//!   was cut away, claims otherwise, and needs about 20 seconds of rest to find up again. If your sensor reports its
//!   limit, call [`AttitudeFilter::step_after_gap`] with the first reading after that.
//! - A sensor whose axes are right. An accelerometer that is off by 0.1 m/s² tilts everything by
//!   0.6°, and the filter cannot see that. Correct such errors before, see
//!   [calibration](crate::imu#calibration).
//!
//! # How it works
//!
//! It keeps the orientation as a [`Rotation`], and estimates the small error around that: three angles and
//! the gyroscope's three offsets. After each reading the error is moved into the rotation. (This is
//! known as a multiplicative extended Kalman filter.) It has no position in which it stops working, such
//! as straight up.
//!
//! The difficult part is that whatever turns is also pushed. Three rules deal with that, and they are why
//! this is not just a [`Kalman`](skeg::kalman::Kalman) with a [`Gyroscope`] and a [`Direction`]:
//!
//! - The faster it turns, the less the accelerometer counts, see [`Noise::arm`].
//! - The gyroscope's offset is only learned while the device is still. Otherwise the filter would
//!   explain a swing with an offset, and that error feeds itself. If rest contradicts what it has learned for a whole
//!   minute, it learns anew, because the offset follows the temperature.
//! - A push lasts a while, so the accelerometer is averaged over 0.1 s before it counts, turned along with
//!   the device. Vibration cancels out in that. It is also why the claimed uncertainty is honest and does not
//!   depend on the sample rate. Between two of these corrections, only the gyroscope is used.

mod parts;

pub use parts::{Direction, Drifting, Gyroscope};

use num_traits::float::FloatCore;
use skeg::{
    Controller, Elapsed,
    kalman::{Estimate, Motion, Offset, Prediction, RootEstimate, Step, Verdict},
    nalgebra::{ComplexField, Matrix2, Matrix2x6, Matrix3, Matrix3x6, Matrix6, Vector2, Vector3},
    real::{Real, all_finite, real},
};

use crate::{
    Pair, Rotation,
    imu::{GRAVITY, Imu, Rest},
    time::micros,
};

/// How far the sensors can be trusted.
///
/// The [default](Self::default) suits cheap sensors in a device that people hold and move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Noise<T> {
    /// How much the gyroscope scatters, in rad/s/√Hz. After a second, the angle is off by about
    /// this many radians. Datasheets call it noise density and use °/s/√Hz. Take a few times more
    /// than that, to make up for axes that are not perfectly aligned and scaled.
    pub gyro: T,
    /// How fast the gyroscope's offset wanders, in rad/s²/√Hz. After a second, the offset has
    /// changed by about this many rad/s. It mostly follows the temperature.
    pub drift: T,
    /// How strongly the device is usually pushed around while it moves, in m/s². A larger figure
    /// makes the filter calmer, and slower to correct itself. It does not depend on how often you
    /// read the sensor, because a movement lasts: readings within 0.1 s count as one.
    pub accel: T,
    /// How far the device usually is from the joint around which it turns, such as a wrist, in m.
    /// The faster it turns, the more it is pushed then. With 0, the filter believes that it turns
    /// around itself.
    pub arm: T,
    /// How fast a device may turn that seems to lie still, in rad/s. The smaller it is, the more the
    /// filter learns about the gyroscope's offset from lying still, also around the vertical axis.
    ///
    /// Something counts as still if for half a second, neither sensor changes by more than 0.05 rad/s and 0.35 m/s²
    /// on any axis, and the gyroscope reads what its offset can explain. **A ship or an aircraft that flies in circles
    /// looks like that, too.** Use infinity for them: then nothing counts as still, and the offset has to be
    /// [given](AttitudeFilter::with_bias).
    pub rest: T,
}

impl<T: Real> Default for Noise<T> {
    /// 0.001 rad/s/√Hz, 0.0001 rad/s²/√Hz, 0.5 m/s², 0.2 m and 0.02 rad/s.
    fn default() -> Self {
        Self {
            gyro: real(0.001),
            drift: real(0.000_1),
            accel: real(0.5),
            arm: real(0.2),
            rest: real(0.02),
        }
    }
}

/// An orientation, and how sure it is.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Attitude<T> {
    /// Turns directions as the sensor sees them into directions in the room, where z is up.
    pub orientation: Rotation<T>,
    /// How fast it turns around the sensor's axes, in rad/s, without the gyroscope's offset.
    pub rate: Vector3<T>,
    /// What the gyroscope reads when it does not turn, in rad/s.
    pub bias: Vector3<T>,
    /// How uncertain this is, and how the errors are related: first the angles around the
    /// sensor's axes in rad, then the bias in rad/s.
    pub covariance: Matrix6<T>,
    /// How well the accelerometer fitted. Not accepted means that its reading made no sense, such
    /// as NaN or exactly 0, and was not used. The surprise is that of the last correction, which
    /// comes every 0.1 s.
    pub verdict: Verdict<T>,
}

/// What most of a program needs of an [`Attitude`], in a quarter of the memory. See
/// [`Attitude::brief`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Brief<T> {
    /// Turns directions as the sensor sees them into directions in the room, where z is up.
    pub orientation: Rotation<T>,
    /// How fast it turns around the sensor's axes, in rad/s, without the gyroscope's offset.
    pub rate: Vector3<T>,
    /// The standard deviation of the tilt in rad. See [`Attitude::tilt_sigma`].
    pub tilt_sigma: T,
    /// The standard deviation of the yaw in rad. See [`Attitude::yaw_sigma`].
    pub yaw_sigma: T,
    /// Whether the accelerometer's reading made sense. See [`Attitude::verdict`].
    pub accepted: bool,
}

/// The directions of something with an `orientation`.
macro_rules! directions {
    ($name:ident) => {
        impl<T: Real> $name<T> {
            /// The direction that is up, as the sensor sees it. Its length is 1.
            ///
            /// Prefer this over angles in calculations. It has no jumps, and no drift.
            pub fn up(&self) -> Vector3<T> {
                self.orientation.inverse().act(&Vector3::z())
            }

            /// The angle around the sensor's x axis in rad, from -π to π. Positive lifts the y axis.
            pub fn roll(&self) -> T {
                let up = self.up();
                up.y.atan2(up.z)
            }

            /// The angle of the sensor's x axis below the horizon in rad, from -π/2 to π/2.
            ///
            /// Positive **lowers** the x axis, because that is a counterclockwise turn around y. If x
            /// points forward and you want the nose's height, change the sign.
            pub fn pitch(&self) -> T {
                let up = self.up();
                (-up.x).atan2(ComplexField::sqrt(up.y * up.y + up.z * up.z))
            }

            /// The direction of the sensor's x axis seen from above in rad, from -π to π, compared to the
            /// start. Positive is counterclockwise. It drifts, and means nothing if x points straight up
            /// or down.
            pub fn yaw(&self) -> T {
                let forward = self.orientation.act(&Vector3::x());
                forward.y.atan2(forward.x)
            }
        }
    };
}

directions!(Attitude);
directions!(Brief);

impl<T: Real> Attitude<T> {
    /// The same without the covariance and the bias, in a quarter of the memory.
    pub fn brief(&self) -> Brief<T> {
        Brief {
            orientation: self.orientation,
            rate: self.rate,
            tilt_sigma: self.tilt_sigma(),
            yaw_sigma: self.yaw_sigma(),
            accepted: self.verdict.accepted,
        }
    }

    /// The standard deviation of the tilt in rad, around each horizontal axis.
    ///
    /// It covers noise, movement as described by [`Noise`], and the gyroscope's offset. It does not
    /// cover what nobody can see from inside: a push that lasts for many seconds, or an accelerometer
    /// that is off, see [calibration](crate::imu#calibration).
    pub fn tilt_sigma(&self) -> T {
        let all = self.angles().trace();
        root((all - self.vertical_variance()) * real::<T>(0.5))
    }

    /// The standard deviation of the angle around the vertical axis in rad, compared to the start.
    /// It stops growing at 104°, which means that it could be any direction.
    pub fn yaw_sigma(&self) -> T {
        root(self.vertical_variance())
    }

    fn vertical_variance(&self) -> T {
        let up = self.up();
        up.dot(&(self.angles() * up))
    }

    fn angles(&self) -> Matrix3<T> {
        self.covariance.fixed_view::<3, 3>(0, 0).into_owned()
    }
}

/// The square root of something that only rounding can make negative.
fn root<T: Real>(value: T) -> T {
    ComplexField::sqrt(FloatCore::max(value, T::zero()))
}

/// The verdict on something that there was nothing to compare with.
fn as_expected<T: Real>() -> Verdict<T> {
    Verdict {
        sensor: 0,
        accepted: true,
        surprise: T::zero(),
        lean: T::zero(),
        values: 0,
    }
}

/// How long a push lasts, in seconds. Readings that are closer together are pushed in the same
/// way, so they do not count as independent. The filter averages them.
const PUSH: f64 = 0.1;

/// Over how many seconds to smooth the change of the turning rate, because the gyroscope's noise
/// would look like very fast changes.
const SMOOTH: f64 = 0.02;

/// How long the device must be still before the filter believes it, in µs.
const CALM: u64 = 500_000;

/// How strongly a device is pushed that is still, in m/s²: a table that shakes, and the sensor's own
/// noise.
const STILL: f64 = 0.1;

/// How long the device must seem to be still before the filter gives up what it knew about the offset, if that
/// contradicts it, in µs.
const CONTRADICTED: u64 = 60_000_000;

/// How long a person or a machine that keeps still does not change its rate, in seconds. For [`Noise::rest`].
const HELD: f64 = 1.0;

/// From how many seconds between two readings on the turn in between is a guess, and how strongly it may have changed
/// meanwhile, in rad/s².
const GAP: f64 = 0.05;
const JERKED: f64 = 10.0;

/// The variance of an angle if any direction is as likely as any other.
fn anywhere<T: Real>() -> T {
    T::pi() * T::pi() * real::<T>(1.0 / 3.0)
}

/// What an [`AttitudeFilter`] knows after a reading.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct AttitudeState<T> {
    /// The [orientation](Attitude::orientation) and the [bias](Attitude::bias), and how uncertain they are.
    pub known: RootEstimate<T, 6, Drifting<T>>,
    /// The last reading of the gyroscope.
    pub gyro: Vector3<T>,
    /// How fast that changes, in rad/s², smoothed.
    pub spin: Vector3<T>,
    /// What has been read since the last correction.
    pub recent: Recent<T>,
    /// The averages since the device last moved.
    pub rest: Rest<T>,
    /// How well the last correction fitted.
    pub verdict: Verdict<T>,
}

/// The sum of the readings since the last correction, each times the seconds that it stands for.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Recent<T> {
    /// How many seconds all of them stand for.
    pub seconds: T,
    /// How many of these seconds have an acceleration that makes sense.
    pub felt: T,
    /// Both sensors, seen from how the device is turned now.
    pub sum: Imu<T>,
    /// The variance of what pushes besides gravity because of the turn.
    pub lever: T,
}

impl<T: Real> Recent<T> {
    fn new() -> Self {
        Self {
            seconds: T::zero(),
            felt: T::zero(),
            sum: Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::zeros(),
            },
            lever: T::zero(),
        }
    }
}

/// A Kalman filter for orientation. See the [module docs](self).
///
/// Gives an [`Attitude`] for every reading, starting with the first one that makes sense. The
/// first one also decides where up is, so it settles faster if the device is held still then.
#[derive(Clone, Copy, Debug)]
pub struct AttitudeFilter<T> {
    noise: Noise<T>,
    bias: Vector3<T>,
    bias_sigma: T,
    /// In µs.
    longest_gap: u64,
    known: Option<AttitudeState<T>>,
}

impl<T: Real> AttitudeFilter<T> {
    /// A filter that knows nothing yet, for a gyroscope that may be off by about 5 °/s.
    pub fn new(noise: Noise<T>) -> Self {
        Self {
            noise,
            bias: Vector3::zeros(),
            bias_sigma: real(0.1),
            longest_gap: 1_000_000,
            known: None,
        }
    }

    /// Says what the gyroscope reads when it does not turn, give or take `sigma`, in rad/s.
    ///
    /// With a good value, the filter is precise from the start, and the yaw drifts less. Do not claim
    /// too much: an offset that is more than about 3 `sigma` away looks like a slow turn, and is
    /// never learned.
    #[must_use]
    pub const fn with_bias(mut self, bias: Vector3<T>, sigma: T) -> Self {
        self.bias = bias;
        self.bias_sigma = sigma;
        self
    }

    /// Finds up anew if no reading comes for more than so many seconds. It is 1 unless you change
    /// it. Shorter gaps are bridged, with more uncertainty.
    ///
    /// Nobody knows how the board turned in that time. The yaw is kept as a guess, and
    /// [`Attitude::yaw_sigma`] jumps to over 100°. What is known about the bias stays.
    #[must_use]
    pub fn with_longest_gap(mut self, seconds: T) -> Self {
        self.longest_gap = micros(seconds);
        self
    }

    /// Like [`step`](Self::step), if nobody knows how much time has passed.
    pub fn step_after_gap(&mut self, reading: &Imu<T>) -> Option<Attitude<T>> {
        if !all_finite(&reading.gyro) {
            return None;
        }
        let known = match &self.known {
            Some(last) => self.level(reading, last, anywhere())?,
            None => self.level(reading, &self.nothing(reading), T::zero())?,
        };
        Some(self.finish(known))
    }

    /// Forgets everything. Do this if the readings change, for instance with a new
    /// [calibration](crate::imu::Calibration), because what it has learned about the gyroscope is wrong
    /// then. The yaw starts with 0 again.
    pub const fn reset(&mut self) {
        self.known = None;
    }

    /// What is known before the first reading.
    fn nothing(&self, first: &Imu<T>) -> AttitudeState<T> {
        let mut covariance = Matrix6::zeros();
        for i in 3..6 {
            covariance[(i, i)] = self.bias_sigma * self.bias_sigma;
        }
        AttitudeState {
            known: RootEstimate::new(Estimate::new(
                Pair(Rotation::identity(), self.bias),
                covariance,
            )),
            gyro: Vector3::zeros(),
            spin: Vector3::zeros(),
            recent: Recent::new(),
            rest: Rest::new(*first),
            verdict: as_expected(),
        }
    }

    /// Finds up from a single reading. `yaw` is the variance to assume for the yaw, in rad².
    ///
    /// `None` if gravity cannot be felt.
    fn level(&self, reading: &Imu<T>, last: &AttitudeState<T>, yaw: T) -> Option<AttitudeState<T>> {
        let Estimate { mean, covariance } = last.known.estimate();
        let Pair(orientation, bias) = *mean;
        let felt = orientation.act(&reading.accel);
        if felt.norm() < real(GRAVITY / 10.0) || !FloatCore::is_finite(felt.norm()) {
            return None;
        }
        let correction = Rotation::between(&felt, &Vector3::z())?;
        let orientation = correction * orientation;

        let up = orientation.inverse().act(&Vector3::z());
        let vertical = up * up.transpose();
        // No angle can be more uncertain than one that is anywhere.
        let push = self.noise.accel * self.noise.accel;
        let tilt = FloatCore::min(gravity_variance(&reading.accel, push), anywhere());
        let angles = (Matrix3::identity() - vertical) * tilt + vertical * yaw;
        let mut all = Matrix6::zeros();
        all.fixed_view_mut::<3, 3>(0, 0).copy_from(&angles);
        all.fixed_view_mut::<3, 3>(3, 3)
            .copy_from(&covariance.fixed_view::<3, 3>(3, 3));
        Some(AttitudeState {
            known: RootEstimate::new(Estimate::new(Pair(orientation, bias), all)),
            gyro: reading.gyro,
            spin: Vector3::zeros(),
            recent: Recent::new(),
            rest: Rest::new(*reading),
            verdict: as_expected(),
        })
    }

    /// Turns by what the gyroscope measured on average since the last reading.
    fn turn(&self, last: &AttitudeState<T>, reading: &Imu<T>, dt: T) -> AttitudeState<T> {
        let gyro = reading.gyro;
        let mean = &last.known.estimate().mean;
        let mut step = Gyroscope {
            rate: (last.gyro + gyro) * real::<T>(0.5),
            noise: self.noise.gyro,
            drift: self.noise.drift,
        }
        .step(mean, dt);
        if dt > real(GAP) {
            // The average of both ends misses what happened in between.
            let missed = dt * dt * real(JERKED / 12.0);
            for i in 0..3 {
                step.noise[(i, i)] += missed * missed;
            }
        }
        limit_yaw(&last.known, &mut step.transition);
        // Two readings at the same time say nothing about a change.
        let spin = if dt > T::zero() {
            let part = FloatCore::min(dt / real(SMOOTH), T::one());
            last.spin + ((gyro - last.gyro) / dt - last.spin) * part
        } else {
            last.spin
        };

        // Everything so far is seen from how the device is turned now.
        let mut recent = last.recent;
        let back = step.state.0.inverse() * mean.0;
        recent.sum.accel = back.act(&recent.sum.accel);
        // After a gap, a reading does not stand for all of it.
        let part = FloatCore::min(dt, real(PUSH));
        recent.seconds += part;
        recent.sum.gyro += gyro * part;
        let turning = (gyro - mean.1).norm_squared();
        let lever = self.noise.arm * (spin.norm() + turning);
        recent.lever += lever * lever * part;
        if all_finite(&reading.accel) {
            recent.felt += part;
            recent.sum.accel += reading.accel * part;
        }
        let mut rest = last.rest;
        if dt > real(2.0 * PUSH) {
            // Who knows what happened.
            rest.micros = 0;
        }
        AttitudeState {
            known: last.known.moved(&step),
            gyro,
            spin,
            recent,
            rest,
            verdict: last.verdict,
        }
    }

    /// Whether the device lies still, so that the accelerometer feels gravity and nothing else, and the gyroscope
    /// only its offset.
    ///
    /// Three things can look like that and are not. If it turns steadily, the gyroscope says more
    /// than its offset can explain. If it is pushed steadily, up seems to jump, although nothing
    /// turned. `off` is that angle in rad. Only a push that was there from the start goes unnoticed.
    fn is_still(&self, now: &AttitudeState<T>, off: T) -> bool {
        let Estimate { mean, covariance } = now.known.estimate();
        let sigma = |i: usize| root(covariance[(i + 3, i + 3)]);
        let up = mean.0.inverse().act(&Vector3::z());
        let angles = covariance.fixed_view::<3, 3>(0, 0);
        let tilt = (angles.trace() - up.dot(&(angles * up))) * real(0.5);
        let noise = real::<T>(STILL / GRAVITY);
        // 4 sigma.
        let jumps = off * off > (tilt + noise * noise) * real(16.0);
        FloatCore::is_finite(self.noise.rest)
            && now.rest.micros >= CALM
            && !turns(&(now.rest.mean.gyro - mean.1), sigma)
            && !jumps
    }

    /// If the device has seemed to lie still for a minute, but the gyroscope contradicts what is known about its offset,
    /// then the offset has changed, for instance because it got warm. Returns whether that is so.
    fn is_contradicted(&self, now: &AttitudeState<T>) -> bool {
        let Estimate { mean, covariance } = now.known.estimate();
        let turning = now.rest.mean.gyro - mean.1;
        FloatCore::is_finite(self.noise.rest)
            && now.rest.micros >= CONTRADICTED
            && turns(&turning, |i| root(covariance[(i + 3, i + 3)]))
            && !turns(&turning, |_| self.bias_sigma)
    }

    /// Remembers what is known now, and puts it into words.
    fn finish(&mut self, now: AttitudeState<T>) -> Attitude<T> {
        self.known = Some(now);
        let Estimate { mean, covariance } = *now.known.estimate();
        let Pair(orientation, bias) = mean;
        Attitude {
            orientation,
            rate: now.gyro - bias,
            bias,
            covariance,
            verdict: now.verdict,
        }
    }

    /// Corrects the tilt with the direction in which gravity was felt since the last time, on average.
    ///
    /// The gyroscope's offset is only learned while the device is still. When it swings around a
    /// joint, the push belongs to the turn, and a wrong offset would explain it well. That error
    /// feeds itself: without this rule, the offset runs away to hundreds of degrees per second.
    fn correct(&self, now: &mut AttitudeState<T>) {
        let recent = core::mem::replace(&mut now.recent, Recent::new());
        let mean = Imu {
            gyro: recent.sum.gyro / recent.seconds,
            // NaN if there was none.
            accel: recent.sum.accel / recent.felt,
        };
        now.rest.add(mean, micros(recent.seconds));

        let up = now.known.estimate().mean.0.inverse().act(&Vector3::z());
        // Two directions that are level. Only errors along them can be seen.
        let mut other = Vector3::zeros();
        other[up.iamin()] = T::one();
        let first = up.cross(&other).normalize();
        let level = [first, up.cross(&first)];

        let felt = mean.accel / mean.accel.norm();
        let aside = Vector2::new(level[0].dot(&felt), level[1].dot(&felt));
        // The angle, and not its sine, so that being upside down is noticed.
        let (sine, cosine) = (aside.norm(), up.dot(&felt));
        let residual = if sine > real(1e-6) {
            aside * (sine.atan2(cosine) / sine)
        } else if cosine < T::zero() {
            Vector2::new(T::pi(), T::zero())
        } else {
            aside
        };
        let mut jacobian = Matrix2x6::zeros();
        for (i, direction) in level.iter().enumerate() {
            let row = direction.cross(&up).transpose();
            jacobian.fixed_view_mut::<1, 3>(i, 0).copy_from(&row);
        }
        let still = self.is_still(now, residual.norm());
        let push = if still {
            real(STILL * STILL)
        } else {
            self.noise.accel * self.noise.accel + recent.lever / recent.seconds
        };
        let noise = Matrix2::identity() * gravity_variance(&mean.accel, push);

        // Both sensors share their timestamp, so if that is off, they still fit together.
        let correction = Prediction::from_root(&now.known)
            .only(if still { 6 } else { 3 })
            .correct(residual, jacobian, noise, &mut Offset::default());
        // It is the same as before if the readings made no sense.
        now.known = correction.known();
        if still {
            self.learn_offset(now, &mean.gyro, recent.seconds);
        } else if self.is_contradicted(now) {
            let mut noise = Matrix6::zeros();
            for i in 3..6 {
                noise[(i, i)] = self.bias_sigma * self.bias_sigma;
            }
            now.known = now.known.moved(&Step {
                state: now.known.estimate().mean,
                transition: Matrix6::identity(),
                noise,
            });
        }
        now.verdict = correction.fused().verdict;
    }

    /// Something that lies still does not turn, so the gyroscope reads its offset.
    fn learn_offset(&self, now: &mut AttitudeState<T>, gyro: &Vector3<T>, seconds: T) {
        let residual = gyro - now.known.estimate().mean.1;
        let mut jacobian = Matrix3x6::zeros();
        for i in 0..3 {
            jacobian[(i, i + 3)] = T::one();
        }
        // Whoever holds it turns a little, and goes on like that for a while.
        let Noise {
            rest,
            gyro: scatter,
            ..
        } = self.noise;
        let variance = (rest * rest * real(HELD) + scatter * scatter) / seconds;
        let noise = Matrix3::identity() * variance;
        now.known = Prediction::from_root(&now.known)
            .correct(residual, jacobian, noise, &mut Offset::default())
            .known();
    }
}

/// Whether a gyroscope reads more than its offset can explain. `sigma` is how uncertain that is on each axis, in rad/s.
fn turns<T: Real>(turning: &Vector3<T>, sigma: impl Fn(usize) -> T) -> bool {
    (0..3).any(|i| FloatCore::abs(turning[i]) > real::<T>(0.05) + sigma(i) * real(3.0))
}

/// Keeps the yaw from becoming more uncertain than any direction.
///
/// Nothing ever corrects it, so its variance grows for as long as the filter runs. This shrinks the yaw's error in the next
/// step, without changing how it is related to the others.
fn limit_yaw<T: Real>(known: &RootEstimate<T, 6, Drifting<T>>, transition: &mut Matrix6<T>) {
    let Estimate { mean, covariance } = known.estimate();
    let up = mean.0.inverse().act(&Vector3::z());
    let yaw = up.dot(&(covariance.fixed_view::<3, 3>(0, 0) * up));
    if yaw <= anywhere() {
        return;
    }
    let less = T::one() - root(anywhere::<T>() / yaw);
    let mut change = Matrix6::identity();
    let shrink = Matrix3::identity() - up * up.transpose() * less;
    change.fixed_view_mut::<3, 3>(0, 0).copy_from(&shrink);
    *transition *= change;
}

impl<T: Real> Controller for AttitudeFilter<T> {
    type Scalar = T;
    type Input = Imu<T>;
    type Output = Attitude<T>;
    /// `None` before the first reading that says where up is.
    type State = Option<AttitudeState<T>>;

    /// Uses a reading, and says which way is up at its time. [`Elapsed::give_or_take`] makes no
    /// difference, because both sensors share their timestamp.
    ///
    /// `None` if the turning rate or the time makes no sense, such as NaN, or if gravity cannot be felt
    /// when it has to find up. Then nothing changes, and the time to the next reading counts from the
    /// last one that was used.
    fn step(&mut self, reading: &Imu<T>, time: Elapsed<T>) -> Option<Attitude<T>> {
        if !(all_finite(&reading.gyro) && time.is_valid()) {
            return None;
        }
        let since_last = micros(time.since_last);
        let Some(last) = &self.known else {
            // The yaw is 0 by definition.
            let known = self.level(reading, &self.nothing(reading), T::zero())?;
            return Some(self.finish(known));
        };
        if since_last > self.longest_gap {
            return self.step_after_gap(reading);
        }
        let mut now = self.turn(last, reading, time.since_last);
        // Rounding must not make it wait for one more reading.
        if now.recent.seconds > real(PUSH * 0.999) {
            self.correct(&mut now);
        }
        let mut attitude = self.finish(now);
        attitude.verdict.accepted &=
            all_finite(&reading.accel) && reading.accel != Vector3::zeros();
        Some(attitude)
    }

    fn state(&self) -> Self::State {
        self.known
    }

    fn restore(&mut self, state: Self::State) {
        self.known = state;
    }
}

/// How uncertain the direction of a reading is, in rad². `push` is the variance of what pushes besides
/// gravity, in m²/s⁴.
///
/// If the strength is not that of gravity, something else pushes. How much of that points sideways
/// is unknown, so take it to be as much again, unless it is expected anyway.
fn gravity_variance<T: Real>(accel: &Vector3<T>, push: T) -> T {
    let strength = accel.norm();
    let excess = strength - real(GRAVITY);
    FloatCore::max(push, excess * excess) / (strength * strength)
}
#[cfg(feature = "postcard-schema")]
impl<T: postcard_schema::Schema> postcard_schema::Schema for Attitude<T> {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        use crate::schema::Numbers;

        &NamedType {
            name: "Attitude",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "orientation",
                    ty: Rotation::<T>::SCHEMA,
                },
                &NamedValue {
                    name: "rate",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "bias",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "covariance",
                    ty: &NamedType {
                        name: "Matrix",
                        ty: &DataModelType::Tuple(&[Numbers::<T, 6>::SCHEMA; 6]),
                    },
                },
                &NamedValue {
                    name: "verdict",
                    ty: Verdict::<T>::SCHEMA,
                },
            ]),
        }
    };
}
#[cfg(feature = "postcard-schema")]
impl<T: postcard_schema::Schema> postcard_schema::Schema for Brief<T> {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        use crate::schema::Numbers;

        &NamedType {
            name: "Brief",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "orientation",
                    ty: Rotation::<T>::SCHEMA,
                },
                &NamedValue {
                    name: "rate",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "tilt_sigma",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "yaw_sigma",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "accepted",
                    ty: bool::SCHEMA,
                },
            ]),
        }
    };
}
