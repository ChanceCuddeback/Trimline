//! A rigid body: how forces and torques move something that does not bend.
//!
//! ```
//! use trimline::{Pose, body::{Body, BodyState, Wrench}, nalgebra::{Matrix3, Vector3}};
//!
//! // A drone of 1.2 kg in gravity. z points up.
//! let inertia = Matrix3::from_diagonal(&Vector3::new(0.012, 0.013, 0.021));
//! let drone = Body::new(1.2, inertia).with_gravity(Vector3::new(0.0, 0.0, -9.81));
//!
//! // Its propellers push a bit more than it weighs, for a second.
//! let push = Wrench { force: Vector3::new(0.0, 0.0, 1.2 * 10.81), torque: Vector3::zeros() };
//! let mut motion = BodyState::at_rest(Pose::identity());
//! for _ in 0..100 {
//!     motion = drone.step(&motion, 0.01, |_| push);
//! }
//! assert!((motion.velocity[2] - 1.0_f64).abs() < 1e-12); // 1 m/s
//! assert!((motion.pose.position[2] - 0.5).abs() < 1e-12); // 0.5 m
//! ```
//!
//! # Which axes
//!
//! | Quantity | Along the axes of | Unit |
//! |---|---|---|
//! | [position](Pose::position), [velocity](BodyState::velocity), [gravity](Body::with_gravity) | the world | m, m/s, m/s² |
//! | [turning rate](BodyState::rate), [force, torque](Wrench), [inertia](Body::new) | the body | rad/s, N, N m, kg m² |
//!
//! The position is that of the center of mass. Inertia and torque are about it as well. A force that acts at another point `r`, along the
//! axes of the body, also makes a torque: `r.cross(&force)`.
//!
//! # In a planner or a filter
//!
//! [`Body::step`] works with any [`Number`], so solvers of Skeg can take slopes through it. A state that has to be a vector can hold a position, a
//! turn vector, a velocity and a turning rate: make the rotation with [`Rotation::exp`], and go back with [`Rotation::log`]. That works up to
//! half a turn away from where the turn vector is 0.
//!
//! # What does not work
//!
//! There are no contacts and no joints, and nothing bends. That is for a simulator. Forces of the air, springs and motors are
//! up to you: work them out from the [`BodyState`].

use nalgebra::{Matrix3, SMatrix, SVector, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    manifold::{Manifold, Pair},
    optimize::Number,
    real::{Real, all_finite, real},
    sim::rk4,
};

use crate::{Pose, Rotation, Scalar, series::cross};

/// Where a body is, how it is turned, and how both change.
///
/// # Steps
///
/// A step has 12 numbers, 3 each: the change of the position along the axes of the **world** in m, a turn about those of the **body** in rad, the change of the
/// velocity along those of the world, and that of the turning rate about those of the body.
///
/// So the position does not depend on the turn, unlike in a step of a [`Pose`]. That is what a filter needs which only sees positions at first, see
/// [there](Pose#in-a-filter).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct BodyState<T> {
    /// Where the center of mass is, and how the body is turned.
    pub pose: Pose<T>,
    /// How fast the center of mass moves, along the axes of the **world**, in m/s.
    pub velocity: Vector3<T>,
    /// How fast it turns, about the axes of the **body**, in rad/s. This is what a gyroscope on it measures.
    pub rate: Vector3<T>,
}

impl<T: Scalar> BodyState<T> {
    /// It neither moves nor turns.
    #[must_use]
    pub fn at_rest(pose: Pose<T>) -> Self {
        Self {
            pose,
            velocity: Vector3::from_element(T::zero()),
            rate: Vector3::from_element(T::zero()),
        }
    }
}

/// The same as pairs, which know how to be a [`Manifold`].
type Pairs<T> = Pair<Pair<Pair<Vector3<T>, 3, Rotation<T>, 3>, 6, Vector3<T>, 3>, 9, Vector3<T>, 3>;

impl<T: Copy> BodyState<T> {
    const fn pairs(&self) -> Pairs<T> {
        let place = Pair(self.pose.position, self.pose.rotation);
        Pair(Pair(place, self.velocity), self.rate)
    }
}

impl<T: Real> Manifold<T, 12> for BodyState<T> {
    fn plus(&self, step: &SVector<T, 12>) -> Self {
        let Pair(Pair(Pair(position, rotation), velocity), rate) = self.pairs().plus(step);
        Self {
            pose: Pose::new(position, rotation),
            velocity,
            rate,
        }
    }

    fn minus(&self, from: &Self) -> SVector<T, 12> {
        self.pairs().minus(&from.pairs())
    }

    fn transport(&self, step: &SVector<T, 12>) -> SMatrix<T, 12, 12> {
        self.pairs().transport(step)
    }
}

/// What pushes and turns a body: a force at its center of mass and a torque, both along the axes of the **body**.
///
/// For a force `f` along the axes of the world, take `motion.pose.rotation.inverse().act(&f)`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Wrench<T> {
    /// In N.
    pub force: Vector3<T>,
    /// In N m.
    pub torque: Vector3<T>,
}

impl<T: Scalar> Wrench<T> {
    /// No force and no torque.
    #[must_use]
    pub fn none() -> Self {
        Self {
            force: Vector3::from_element(T::zero()),
            torque: Vector3::from_element(T::zero()),
        }
    }
}

/// A rigid body with a mass and an inertia. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body<S> {
    /// `1 / mass`
    lightness: S,
    inertia: Matrix3<S>,
    inverse: Matrix3<S>,
    gravity: Vector3<S>,
}

impl<S: Real> Body<S> {
    /// `mass` is in kg. `inertia` is in kg m², about the center of mass and along the axes of the body.
    ///
    /// Outside of the diagonal, the inertia has the **negative** products: `-∫ x y dm`. Some CAD programs leave out the sign.
    ///
    /// # Panics
    ///
    /// If the mass is not above 0, or if the inertia is not symmetric and positive definite.
    #[must_use]
    pub fn new(mass: S, inertia: Matrix3<S>) -> Self {
        assert!(
            FloatCore::is_finite(mass) && mass > S::zero(),
            "a mass must be finite and above 0"
        );
        Self {
            lightness: S::one() / mass,
            inertia,
            inverse: inverse_inertia(inertia),
            gravity: Vector3::zeros(),
        }
    }

    /// Lets it fall with this acceleration, along the axes of the world, in m/s². Without it, there is no gravity.
    #[must_use]
    pub const fn with_gravity(mut self, gravity: Vector3<S>) -> Self {
        self.gravity = gravity;
        self
    }

    /// The motion after `seconds`.
    ///
    /// `wrench` tells what pushes the body in a given motion. It is called four times, for moments within the step, and must not have
    /// jumps. For a command that stays the same during the step, it is `|_| command`.
    ///
    /// # Precision
    ///
    /// The rotation stays one, however many steps you take. Half the step makes the error about 16 times smaller. What counts is how far
    /// the body turns in one step. After ten turns of a tumbling body, the rotation was off by 2e-4 rad with steps of 0.16 rad, and by 4e-3 rad with
    /// steps of 0.3 rad. With 1 rad, the result is wrong.
    ///
    /// (This is the Runge-Kutta method of fourth order, in the turn vector from the start of the step. That is known as Runge-Kutta-Munthe-Kaas.)
    #[must_use]
    pub fn step<T: Number<S>>(
        &self,
        motion: &BodyState<T>,
        seconds: S,
        wrench: impl Fn(&BodyState<T>) -> Wrench<T>,
    ) -> BodyState<T> {
        // The changes since the start: position, turn, velocity, turning rate.
        let there = |change: &SVector<T, 12>| {
            let [moved, turn, faster, spun] = parts(change);
            BodyState {
                pose: Pose::new(
                    motion.pose.position + moved,
                    motion.pose.rotation * Rotation::exp(&turn),
                ),
                velocity: motion.velocity + faster,
                rate: motion.rate + spun,
            }
        };
        let rates = |change: &SVector<T, 12>| {
            let now = there(change);
            let Wrench { force, torque } = wrench(&now);

            let push = now.pose.rotation.act(&force);
            let acceleration = Vector3::from_fn(|i, _| push[i] * self.lightness + self.gravity[i]);
            let gyroscopic = cross(&now.rate, &times(&self.inertia, &now.rate));
            let spin = times(&self.inverse, &(torque - gyroscopic));

            // How the turn vector grows: the inverse right Jacobian, as far as fourth order needs it.
            let turn = parts(change)[1];
            let once = cross(&turn, &now.rate);
            let twice = cross(&turn, &once);
            let turning = Vector3::from_fn(|i, _| {
                now.rate[i] + once[i] * T::constant(0.5) + twice[i] * T::constant(1.0 / 12.0)
            });
            join(&[now.velocity, turning, acceleration, spin])
        };
        there(&rk4(rates, &SVector::from_element(T::zero()), seconds))
    }
}

/// The inverse of an inertia.
///
/// # Panics
///
/// If it is not symmetric and positive definite.
pub(crate) fn inverse_inertia<S: Real>(inertia: Matrix3<S>) -> Matrix3<S> {
    let rounding = inertia.amax() * real::<S>(16.0) * <S as FloatCore>::epsilon();
    let is_symmetric = all_finite(&inertia) && (inertia - inertia.transpose()).amax() <= rounding;
    assert!(is_symmetric, "an inertia must be finite and symmetric");
    inertia
        .cholesky()
        .expect("an inertia must be positive definite")
        .inverse()
}

fn parts<T: nalgebra::Scalar + Copy>(all: &SVector<T, 12>) -> [Vector3<T>; 4] {
    core::array::from_fn(|part| Vector3::from_fn(|i, _| all[3 * part + i]))
}

fn join<T: nalgebra::Scalar + Copy>(parts: &[Vector3<T>; 4]) -> SVector<T, 12> {
    SVector::from_fn(|i, _| parts[i / 3][i % 3])
}

/// A matrix of plain numbers times a vector that may carry slopes.
fn times<S: Real, T: Number<S>>(matrix: &Matrix3<S>, v: &Vector3<T>) -> Vector3<T> {
    Vector3::from_fn(|row, _| {
        v[0] * matrix[(row, 0)] + v[1] * matrix[(row, 1)] + v[2] * matrix[(row, 2)]
    })
}
