//! Control of how a body is turned: drones, gimbals, spacecraft, antennas.
//!
//! [`Pointing`] gives the torque that turns a body to a [`Target`] and keeps it there. The target can be a full rotation, or come from
//! [`aim`] if only one axis of the body matters. For a large turn, let a [`Slew`] move the target.
//!
//! ```
//! use trimline::{Pose, Rotation, nalgebra::{Matrix3, Vector3}};
//! use trimline::body::{Body, BodyState, Wrench};
//! use trimline::pointing::{Pointing, Slew, Target, Tracking, aim};
//!
//! // A satellite of 10 kg with a camera that looks along its x axis.
//! let inertia = Matrix3::from_diagonal(&Vector3::new(0.1_f32, 0.12, 0.08));
//! let satellite = Body::new(10.0, inertia);
//! let mut motion = BodyState::at_rest(Pose::identity());
//!
//! // It should look at something straight up. The way there takes 0.5 rad/s and 0.2 rad/s² at most.
//! let there = aim(&motion.pose.rotation, &Vector3::x(), &Vector3::z()).expect("two directions");
//! let slew = Slew::new(&motion.pose.rotation, &there, 0.5, 0.2).expect("two rotations");
//!
//! let control = Pointing::new(inertia, 2.0, 1.0).with_limits(Vector3::repeat(0.05));
//! let dt = 0.01;
//! for i in 0..800 {
//!     let torque = control.command(&Tracking {
//!         target: slew.at(dt * i as f32),
//!         rotation: motion.pose.rotation,
//!         rate: motion.rate,
//!     }).expect("numbers that make sense");
//!     motion = satellite.step(&motion, dt, |_| Wrench { torque, ..Wrench::none() });
//! }
//! let camera = motion.pose.rotation.act(&Vector3::x());
//! assert!((camera - Vector3::z()).norm() < 1e-3);
//! ```
//!
//! # What does not work
//!
//! - **A constant torque from outside** leaves an error, because nothing here learns it: `torque / (inertia * bandwidth²)`, in rad.
//! - **A slow loop.** Run it at least 10 times in the time of `1 / bandwidth`, and let sensors and motors together be late by a tenth of that time at most.
//! - **Large turns at the torque limit.** If the target is far away and does not move there by itself, the body gets faster than it can brake,
//!   and overshoots. Use a [`Slew`] whose acceleration leaves some torque to spare.
//! - **A drone that has to know how it leans.** [`AttitudeFilter`](crate::attitude::AttitudeFilter) alone cannot tell that for long, see
//!   [there](crate::attitude#what-it-cannot-know).
//! - **Almost half a turn away,** both ways are equally short, and noise decides. A [`Slew`] decides only once.

use nalgebra::{Matrix3, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    Controller, Elapsed,
    manifold::Manifold,
    real::{Real, all_finite, real},
};

use crate::{Rotation, Scalar, body::inverse_inertia};

/// How something should be turned, and how that changes.
///
/// Rate and acceleration are about the axes of the **target**. These are the axes that the body has once it is there. They let a body follow a
/// moving target without lagging behind.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Target<T> {
    /// How it should be turned.
    pub rotation: Rotation<T>,
    /// How fast the target turns, in rad/s.
    pub rate: Vector3<T>,
    /// How fast that rate changes, in rad/s².
    pub acceleration: Vector3<T>,
}

impl<T: Scalar> Target<T> {
    /// It stays like this.
    #[must_use]
    pub fn at_rest(rotation: Rotation<T>) -> Self {
        Self {
            rotation,
            rate: Vector3::from_element(T::zero()),
            acceleration: Vector3::from_element(T::zero()),
        }
    }
}

/// How something should be turned, and how it is turned now.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Tracking<T> {
    /// How it should be turned.
    pub target: Target<T>,
    /// How it is turned.
    pub rotation: Rotation<T>,
    /// How fast it turns, about the axes of the **body**, in rad/s. This is what a gyroscope measures.
    pub rate: Vector3<T>,
}

/// Turns a body to a [`Target`] the short way, and keeps it there. See the [module docs](self).
///
/// The torque comes from the error of the rotation and from that of the turning rate. It also makes up for the gyroscopic torque,
/// which would push a turning body off its way. So with the right inertia, a body that starts at rest turns about one fixed axis, and its angle to a
/// target at rest behaves like a spring with a damper, however far away that is. The same goes for a moving target and a body that starts with its
/// rate. All of that ends where the [limits](Self::with_limits) begin.
///
/// The target comes with each input and is not a setting, so a recording of the inputs is enough to repeat everything.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pointing<T> {
    inertia: Matrix3<T>,
    /// The acceleration for each rad of error, in 1/s².
    stiffness: T,
    /// The acceleration for each rad/s of error, in 1/s.
    damping: T,
    limits: Vector3<T>,
}

impl<T: Real> Pointing<T> {
    /// `inertia` is that of the body, along its own axes, in kg m², as for a [`Body`](crate::body::Body::new).
    ///
    /// `bandwidth` is how quickly it reacts, in rad/s: after `5 / bandwidth` seconds, 4 % of an error are left, with a damping of 1. (It is the
    /// natural frequency of the spring.) `damping` is 1 for the fastest way without an overshoot. With 0.7, it gets there sooner and overshoots by 5 %.
    ///
    /// # Panics
    ///
    /// If `bandwidth` or `damping` is not above 0, or if the inertia is not symmetric and positive definite.
    #[must_use]
    pub fn new(inertia: Matrix3<T>, bandwidth: T, damping: T) -> Self {
        assert!(
            is_above_zero(bandwidth) && is_above_zero(damping),
            "bandwidth and damping must be finite and above 0"
        );
        // Only to check it.
        let _ = inverse_inertia(inertia);
        Self {
            inertia,
            stiffness: bandwidth * bandwidth,
            damping: real::<T>(2.0) * damping * bandwidth,
            limits: Vector3::repeat(<T as FloatCore>::max_value()),
        }
    }

    /// The most torque about each axis of the body, in either direction, in N m.
    ///
    /// Each axis is limited by itself, so a weak one does not take strength away from the others. The turn leaves its fixed axis then.
    ///
    /// # Panics
    ///
    /// If one of them is not above 0.
    #[must_use]
    pub fn with_limits(mut self, limits: Vector3<T>) -> Self {
        assert!(
            limits.iter().all(|limit| *limit > T::zero()),
            "a limit must be above 0"
        );
        self.limits = limits;
        self
    }

    /// The torque about the axes of the body, in N m. `None` if the input makes no sense, such as NaN.
    #[must_use]
    pub fn command(&self, input: &Tracking<T>) -> Option<Vector3<T>> {
        let Tracking {
            target,
            rotation,
            rate,
        } = input;
        // From the axes of the target to those of the body.
        let ahead = rotation.inverse() * target.rotation;
        let wanted_rate = ahead.act(&target.rate);
        // The body turns below the target, so that rate changes for the body even if it does not for the target.
        let wanted_change = ahead.act(&target.acceleration) - rate.cross(&wanted_rate);

        let acceleration =
            ahead.log() * self.stiffness + (wanted_rate - rate) * self.damping + wanted_change;
        let gyroscopic = rate.cross(&(self.inertia * rate));
        let torque = self.inertia * acceleration + gyroscopic;
        all_finite(&torque).then(|| {
            torque.zip_map(&self.limits, |torque, limit| {
                FloatCore::max(FloatCore::min(torque, limit), -limit)
            })
        })
    }
}

/// It remembers nothing and does not need the time.
impl<T: Real> Controller for Pointing<T> {
    type Scalar = T;
    type Input = Tracking<T>;
    type Output = Vector3<T>;
    type State = ();

    fn step(&mut self, input: &Tracking<T>, _: Elapsed<T>) -> Option<Vector3<T>> {
        self.command(input)
    }

    fn state(&self) {}

    fn restore(&mut self, (): ()) {}
}

fn is_above_zero<T: Real>(x: T) -> bool {
    FloatCore::is_finite(x) && x > T::zero()
}

/// The closest rotation to `now` at which `axis` points to `direction`. It does not turn around that axis.
///
/// `axis` is along the axes of the body, such as that of a camera. `direction` is along those of the world. Their lengths do not matter.
/// `None` if one of them has no direction or if `now` is not finite.
///
/// Call it again for each command, with the present rotation, and take the result as [`Target::rotation`]. A turn around the axis is no error
/// then. The [rate](Target::rate) of the target still counts there: with 0, the body stops to spin, and with `axis * spin`, it spins.
///
/// If the direction moves and turns by `w` (along the axes of the world, in rad/s), set the rate to `rotation.inverse().act(&w)`, with the
/// rotation from here. Otherwise the body lags behind.
///
/// ```
/// use trimline::{Rotation, nalgebra::Vector3, pointing::aim};
///
/// // An antenna that looks forward, and somehow leans to its side.
/// let now = Rotation::exp(&Vector3::new(0.3_f32, 0.0, 0.0));
/// let there = aim(&now, &Vector3::x(), &Vector3::y()).expect("two directions");
/// assert!((there.act(&Vector3::x()) - Vector3::y()).norm() < 1e-6);
/// ```
#[must_use]
pub fn aim<T: Real>(
    now: &Rotation<T>,
    axis: &Vector3<T>,
    direction: &Vector3<T>,
) -> Option<Rotation<T>> {
    Some(Rotation::between(&now.act(axis), direction)? * *now)
}

/// A turn from rest to rest, the short way about a fixed axis, with a limited rate and acceleration.
///
/// It speeds up, keeps its rate, and slows down again. If the way is short, it slows down before it reaches the full rate. It is a
/// [`Target`] that moves, which [`Pointing`] can follow. The acceleration jumps, and so does the torque.
///
/// (The short way is the smallest angle. It is not always the fastest, because another way might make better use of strong motors.)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slew<T> {
    from: Rotation<T>,
    to: Rotation<T>,
    /// Of length 1, or 0 if there is nothing to do. It is the same for the body at the start, at the end, and on the way.
    axis: Vector3<T>,
    /// In rad.
    angle: T,
    acceleration: T,
    /// How long it speeds up, and how long it slows down, in s.
    ramp: T,
    duration: T,
}

impl<T: Real> Slew<T> {
    /// `rate` is the highest turning rate in rad/s, and `acceleration` the highest change of it in rad/s².
    ///
    /// The torque for that is about `inertia * acceleration`, plus a gyroscopic one of up to `inertia * rate²`. Leave some for the control.
    ///
    /// `None` if a rotation is not finite.
    ///
    /// # Panics
    ///
    /// If `rate` or `acceleration` is not above 0.
    #[must_use]
    pub fn new(from: &Rotation<T>, to: &Rotation<T>, rate: T, acceleration: T) -> Option<Self> {
        assert!(
            is_above_zero(rate) && is_above_zero(acceleration),
            "rate and acceleration must be finite and above 0"
        );
        let turn = to.minus(from);
        if !all_finite(&turn) {
            return None;
        }
        let angle = turn.norm();
        let mut slew = Self {
            from: *from,
            to: *to,
            axis: Vector3::zeros(),
            angle,
            acceleration,
            ramp: T::zero(),
            duration: T::zero(),
        };
        if angle > T::zero() {
            slew.axis = turn / angle;
            let halfway = nalgebra::ComplexField::sqrt(angle / acceleration);
            slew.ramp = FloatCore::min(rate / acceleration, halfway);
            slew.duration = angle / (acceleration * slew.ramp) + slew.ramp;
        }
        Some(slew)
    }

    /// How long it takes, in s.
    #[must_use]
    pub const fn duration(&self) -> T {
        self.duration
    }

    /// Where it is `seconds` after the start. Before that, it rests at the start, and after the end, it rests there.
    #[must_use]
    pub fn at(&self, seconds: T) -> Target<T> {
        if seconds <= T::zero() {
            return Target::at_rest(self.from);
        }
        if seconds >= self.duration {
            return Target::at_rest(self.to);
        }
        let half = real::<T>(0.5);
        let left = self.duration - seconds;
        let (angle, rate, acceleration) = if seconds < self.ramp {
            let rate = self.acceleration * seconds;
            (rate * seconds * half, rate, self.acceleration)
        } else if left > self.ramp {
            let rate = self.acceleration * self.ramp;
            (rate * (seconds - self.ramp * half), rate, T::zero())
        } else {
            let rate = self.acceleration * left;
            (self.angle - rate * left * half, rate, -self.acceleration)
        };
        Target {
            rotation: self.from.plus(&(self.axis * angle)),
            rate: self.axis * rate,
            acceleration: self.axis * acceleration,
        }
    }
}
