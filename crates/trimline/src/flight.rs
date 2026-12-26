//! Control of where something flies that pushes along one axis: drones with rotors, and rockets that hover.
//!
//! Such a body can only push upwards along its own z axis. To go somewhere, it leans. So [`Flight`] takes where it should be, and finds how much
//! it has to push and how it should be turned. [`Pointing`](crate::pointing::Pointing) turns it there, and a [`Mixer`](crate::rotors::Mixer) tells the
//! motors.
//!
//! ```
//! use trimline::{
//!     Pose, body::{Body, BodyState}, flight::{Flight, Flying, Goal}, imu::GRAVITY,
//!     nalgebra::{Matrix3, Vector3}, pointing::{Pointing, Tracking}, rotors::{Mixer, Rotors},
//!     skeg::{Controller, Elapsed}, trajectory::{Moment, Quintic, Trajectory},
//! };
//!
//! // A drone of 1 kg with four rotors.
//! let (mass, inertia) = (1.0, Matrix3::from_diagonal(&Vector3::new(0.006, 0.006, 0.01)));
//! let rotors = Rotors::<f64, 4>::ring(0.12, 0.785, 0.015, [0.1, 6.0]);
//! let drone = Body::new(mass, inertia).with_gravity(Vector3::new(0.0, 0.0, -GRAVITY));
//!
//! let mut flight = Flight::new(mass, 3.0, 1.0).with_limits([1.0, 20.0], 0.8);
//! let pointing = Pointing::new(inertia, 20.0, 1.0);
//! let mixer = Mixer::new(&rotors);
//!
//! // 5 m forward and 2 m up, within 2.5 s.
//! let start = Moment::at_rest(Vector3::zeros());
//! let end = Moment::at_rest(Vector3::new(5.0, 0.0, 2.0));
//! let way = Quintic::new(&start, &end, 2.5).ok_or("no way")?;
//!
//! let mut motion = BodyState::at_rest(Pose::identity());
//! let dt = 0.002;
//! for i in 0..1500 {
//!     let time = dt * f64::from(i);
//!     let goal = Goal::along(&way, time, 0.0).ok_or("not a time")?;
//!     let push = flight.step(&Flying { goal, motion }, Elapsed::seconds(dt)).ok_or("no numbers")?;
//!     let torque = pointing.command(&Tracking {
//!         target: push.target,
//!         rotation: motion.pose.rotation,
//!         rate: motion.rate,
//!     }).ok_or("no numbers")?;
//!     let thrusts = mixer.mix(push.thrust, &torque).ok_or("no numbers")?.thrusts;
//!     motion = drone.step(&motion, dt, |_| rotors.wrench(&thrusts));
//!     // It is never far from where it should be.
//!     assert!((motion.pose.position - goal.position.ok_or("a place")?).norm() < 0.1);
//! }
//! assert!((motion.pose.position - Vector3::new(5.0, 0.0, 2.0)).norm() < 0.01);
//! # Ok::<(), &str>(())
//! ```
//!
//! # Axes
//!
//! The world has z up, and is so small that it is flat. [`Site`](crate::navigation::Site) makes one of a place on the Earth. The body has x forward, y to the left and z
//! up, where it pushes to.
//!
//! # How it works
//!
//! The error of the position pulls like a spring, and that of the velocity like a damper. Together with what the trajectory needs anyway, with gravity and
//! with the resistance of the air, that is the force that the body should feel. Its direction is where z has to point, and the [heading](Goal::heading) decides about the rest. The
//! trajectory also tells how fast that direction will turn, so the body turns along with it and not behind it.
//! (This is known as geometric control, as by T. Lee and others in 2010, with the drag of M. Faessler et al.)
//!
//! # What does not work
//!
//! - **An attitude that is slower than this.** [`Pointing`](crate::pointing::Pointing) needs at least four times the bandwidth, and the motors have to follow that.
//! - **A goal that is far away and does not move.** It hurries there as fast as it may lean, and overshoots. Give it a [trajectory](crate::trajectory), or a velocity, such as that of
//!   a [`LegFollower`](crate::guidance::LegFollower).
//! - **Flying upside down.** It never leans further than its limit.
//! - **A trajectory with jumps in its acceleration.** The body cannot turn at once.
//! - **Wind.** It is only seen by the error that it makes. The [integral](Flight::with_integral) takes that away after a while, but gusts still move it.

use nalgebra::{ComplexField, Matrix3, Rotation3, UnitQuaternion, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    Controller, Elapsed,
    real::{Real, all_finite, real},
};

use crate::{
    Rotation, body::BodyState, imu::GRAVITY, pointing::Target, rotors::Drag, trajectory::Trajectory,
};

/// Where something should be, and how that changes. All vectors are along the axes of the world.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Goal<T> {
    /// In m. If there is none, only the velocity counts.
    pub position: Option<Vector3<T>>,
    /// In m/s.
    pub velocity: Vector3<T>,
    /// In m/s².
    pub acceleration: Vector3<T>,
    /// How fast the acceleration changes, in m/s³.
    pub jerk: Vector3<T>,
    /// Where the x axis of the body points on a map, in rad from the x axis of the world to its y axis.
    pub heading: T,
    /// How fast the heading changes, in rad/s.
    pub turning: T,
}

impl<T: Real> Goal<T> {
    /// Stay there.
    #[must_use]
    pub fn hold(position: Vector3<T>, heading: T) -> Self {
        Self {
            position: Some(position),
            ..Self::fly(Vector3::zeros(), heading)
        }
    }

    /// Fly with this velocity, wherever that leads.
    #[must_use]
    pub fn fly(velocity: Vector3<T>, heading: T) -> Self {
        Self {
            position: None,
            velocity,
            acceleration: Vector3::zeros(),
            jerk: Vector3::zeros(),
            heading,
            turning: T::zero(),
        }
    }

    /// Be where a trajectory is `time` seconds after its start. `None` if that is not a time, or if the trajectory is empty.
    #[must_use]
    pub fn along(way: &impl Trajectory<T, 3>, time: T, heading: T) -> Option<Self> {
        let moment = way.sample(time)?;
        Some(Self {
            position: Some(moment.position),
            velocity: moment.velocity,
            acceleration: moment.acceleration,
            jerk: way.jerk(time)?,
            heading,
            turning: T::zero(),
        })
    }

    fn is_finite(&self) -> bool {
        self.position.as_ref().is_none_or(all_finite)
            && [&self.velocity, &self.acceleration, &self.jerk]
                .into_iter()
                .all(all_finite)
            && FloatCore::is_finite(self.heading)
            && FloatCore::is_finite(self.turning)
    }
}

/// Where something should be, and what it does now.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Flying<T> {
    /// Where it should be.
    pub goal: Goal<T>,
    /// Where it is, how it is turned, and how fast it moves. The turning rate does not matter here.
    pub motion: BodyState<T>,
}

/// What a body has to do to get where it should be.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Push<T> {
    /// How much to push along the z axis of the body, in N.
    pub thrust: T,
    /// How to be turned, for [`Pointing`](crate::pointing::Pointing).
    pub target: Target<T>,
}

/// Finds how much a body has to push and how it has to lean. See the [module docs](self).
///
/// It remembers its integral, and nothing else.
#[derive(Clone, Copy, Debug, PartialEq)]
#[doc(alias = "geometric control")]
pub struct Flight<T> {
    mass: T,
    /// The acceleration for each m of error, in 1/s².
    stiffness: T,
    /// The acceleration for each m/s of error, in 1/s.
    damping: T,
    /// How fast the integral grows, in 1/s, and up to which acceleration.
    integral: [T; 2],
    thrust: [T; 2],
    /// The tangent of how far it may lean.
    lean: T,
    drag: Drag<T>,
    gravity: T,
    sum: Vector3<T>,
}

impl<T: Real> Flight<T> {
    /// `mass` is in kg. `bandwidth` is how quickly it reacts, in rad/s: after `5 / bandwidth` seconds, 4 % of an error are left, with a damping of 1. For drones, that is
    /// about 1 to 5. `damping` is as for [`Pointing::new`](crate::pointing::Pointing::new).
    ///
    /// It leans up to 45° unless you change the [limits](Self::with_limits), and has no integral.
    ///
    /// # Panics
    ///
    /// If one of them is not finite and above 0.
    #[must_use]
    pub fn new(mass: T, bandwidth: T, damping: T) -> Self {
        assert!(
            [mass, bandwidth, damping].into_iter().all(is_above_zero),
            "mass, bandwidth and damping must be finite and above 0"
        );
        Self {
            mass,
            stiffness: bandwidth * bandwidth,
            damping: real::<T>(2.0) * damping * bandwidth,
            integral: [T::zero(); 2],
            thrust: [T::zero(), <T as FloatCore>::max_value()],
            lean: T::one(),
            drag: Drag {
                across: T::zero(),
                along: T::zero(),
            },
            gravity: real(GRAVITY),
            sum: Vector3::zeros(),
        }
    }

    /// The least and the most thrust in N, and how far it may lean in rad.
    ///
    /// If it cannot do everything, it first keeps its height, and goes sideways with what is left. So leave something above the weight, and keep the least above 0:
    /// a drone that does not push cannot turn either.
    ///
    /// # Panics
    ///
    /// If the least thrust is not above 0 and below the most, or if the angle is not between 0 and 1.5 rad.
    #[must_use]
    pub fn with_limits(mut self, thrust: [T; 2], lean: T) -> Self {
        assert!(
            is_above_zero(thrust[0]) && thrust[1] > thrust[0],
            "the least thrust must be above 0 and below the most"
        );
        assert!(
            lean > T::zero() && lean <= real(1.5),
            "it may lean by 0 to 1.5 rad"
        );
        self.thrust = thrust;
        self.lean = ComplexField::tan(lean);
        self
    }

    /// Takes away errors that stay, such as from steady wind or a wrong mass. `rate` is how quickly, in 1/s: about a fifth of the bandwidth is a good start. `most` is
    /// the acceleration that it adds at most to each side, in m/s².
    ///
    /// It waits while the limits hold it back, so that it does not have to unlearn afterwards.
    ///
    /// # Panics
    ///
    /// If one is not finite and above 0.
    #[must_use]
    pub fn with_integral(mut self, rate: T, most: T) -> Self {
        assert!(
            is_above_zero(rate) && is_above_zero(most),
            "rate and limit of the integral must be finite and above 0"
        );
        self.integral = [rate, most];
        self
    }

    /// Allows for the resistance of the air at the speed that it should have. Without wind, it then follows fast curves without an error.
    #[must_use]
    pub const fn with_drag(mut self, drag: Drag<T>) -> Self {
        self.drag = drag;
        self
    }

    /// How strong gravity is, in m/s². It is 9.80665 unless you change it.
    ///
    /// # Panics
    ///
    /// If that is not finite and above 0.
    #[must_use]
    pub fn with_gravity(mut self, gravity: T) -> Self {
        assert!(is_above_zero(gravity), "gravity must be finite and above 0");
        self.gravity = gravity;
        self
    }

    /// The force along the axes of the world that is possible and comes closest to `force`, and whether that is the same.
    fn limited(&self, force: Vector3<T>) -> (Vector3<T>, bool) {
        let [least, most] = self.thrust;
        let up = FloatCore::max(FloatCore::min(force.z, most), least);
        let sideways = ComplexField::hypot(force.x, force.y);
        let left = (most - up) * (most + up);
        let mut room = up * self.lean;
        // The square of the largest number is infinite, which is no limit either.
        if left < room * room {
            room = ComplexField::sqrt(FloatCore::max(left, T::zero()));
        }
        if sideways <= room {
            let is_same = force.z >= least && force.z <= most;
            return (Vector3::new(force.x, force.y, up), is_same);
        }
        let part = room / sideways;
        (Vector3::new(force.x * part, force.y * part, up), false)
    }
}

impl<T: Real> Controller for Flight<T> {
    type Scalar = T;
    type Input = Flying<T>;
    type Output = Push<T>;
    /// The acceleration that the integral adds, in m/s² along the axes of the world.
    type State = Vector3<T>;

    fn step(&mut self, input: &Flying<T>, time: Elapsed<T>) -> Option<Push<T>> {
        let Flying { goal, motion } = input;
        let is_finite = goal.is_finite()
            && all_finite(&motion.pose.position)
            && all_finite(&motion.velocity)
            && all_finite(&motion.pose.rotation.log());
        if !(is_finite && time.is_valid()) {
            return None;
        }
        let away = goal
            .position
            .map_or_else(Vector3::zeros, |goal| goal - motion.pose.position);
        let back = away * self.stiffness + (goal.velocity - motion.velocity) * self.damping;
        let [rate, most] = self.integral;
        let sum = (self.sum + back * (rate * time.since_last))
            .map(|x| FloatCore::max(FloatCore::min(x, most), -most));

        let acceleration = goal.acceleration + back + sum + Vector3::z() * self.gravity;
        // The air holds it back by the same along x and y of the body, so that part does not depend on how it is turned.
        let wanted = acceleration * self.mass + goal.velocity * self.drag.across;
        let (force, is_possible) = self.limited(wanted);
        let strength = force.norm();
        let z = force / strength;

        // To the left, on the map.
        let (sin, cos) = ComplexField::sin_cos(goal.heading);
        let left = Vector3::new(-sin, cos, T::zero());
        let ahead = left.cross(&z);
        let flat = ahead.norm();
        let x = ahead / flat;
        let y = z.cross(&x);
        let matrix = Matrix3::from_columns(&[x, y, z]);
        let turned =
            UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(matrix));

        // How fast that turns. At a limit, it stays where it is.
        let change = if is_possible {
            goal.jerk * self.mass + goal.acceleration * self.drag.across
        } else {
            Vector3::zeros()
        };
        let tipping = (change - z * z.dot(&change)) / strength;
        let left_turns = Vector3::new(-cos, -sin, T::zero()) * goal.turning;
        let ahead_turns = left_turns.cross(&z) + left.cross(&tipping);
        let turning = Vector3::new(
            -y.dot(&tipping),
            x.dot(&tipping),
            y.dot(&ahead_turns) / flat,
        );

        // What it does until it is turned like that: only what helps.
        let up = motion.pose.rotation.act(&Vector3::z());
        let slip = (self.drag.across - self.drag.along) * up.dot(&goal.velocity);
        let thrust = force.dot(&up) - slip;
        let push = Push {
            thrust: FloatCore::max(FloatCore::min(thrust, self.thrust[1]), self.thrust[0]),
            target: Target {
                rotation: Rotation::from(turned),
                rate: turning,
                acceleration: Vector3::zeros(),
            },
        };
        if !(FloatCore::is_finite(push.thrust) && all_finite(&turning) && all_finite(&matrix)) {
            return None;
        }
        // Not while something holds it back.
        if is_possible {
            self.sum = sum;
        }
        Some(push)
    }

    fn state(&self) -> Vector3<T> {
        self.sum
    }

    fn restore(&mut self, state: Vector3<T>) {
        self.sum = state;
    }
}

fn is_above_zero<T: Real>(x: T) -> bool {
    FloatCore::is_finite(x) && x > T::zero()
}
