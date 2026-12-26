use core::ops::Mul;

use nalgebra::{Matrix3, Vector1, Vector2, Vector3};
use skeg::{manifold::Manifold, optimize::Number, real::Real};

use crate::{Scalar, series::Angle};

/// A direction on flat ground.
///
/// It leads from the axes of a body to those of the world. Angles count counterclockwise, seen from above.
///
/// ```
/// use trimline::{Heading, Manifold};
///
/// let degrees = |angle: f32| Heading::exp(angle.to_radians());
/// // From 350° to 10° it turns by 20° to the left, and not by 340° to the right.
/// let step = degrees(10.0).minus(&degrees(350.0));
/// assert!((step[0].to_degrees() - 20.0).abs() < 1e-4);
/// ```
///
/// It is a point on a circle, the cosine and the sine of the angle. So nothing jumps after a full turn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(
        try_from = "Saved<T>",
        bound(deserialize = "T: Real + serde::Deserialize<'de>")
    )
)]
#[doc(alias = "SO2")]
pub struct Heading<T> {
    cos: T,
    sin: T,
}

/// What is saved of a [`Heading`], before anyone has checked it.
#[cfg(feature = "serde")]
#[derive(serde::Deserialize)]
#[serde(rename = "Heading")]
struct Saved<T> {
    cos: T,
    sin: T,
}

#[cfg(feature = "serde")]
impl<T: Real> TryFrom<Saved<T>> for Heading<T> {
    type Error = &'static str;

    fn try_from(Saved { cos, sin }: Saved<T>) -> Result<Self, Self::Error> {
        if crate::rotation::is_unit(cos * cos + sin * sin) {
            Ok(Self { cos, sin })
        } else {
            Err("not a direction, because its length is not 1")
        }
    }
}

impl<T: Scalar> Heading<T> {
    /// Along the x axis of the world.
    #[must_use]
    pub fn identity() -> Self {
        Self {
            cos: T::one(),
            sin: T::zero(),
        }
    }

    /// The opposite turn, which leads from the world to the body.
    #[must_use]
    pub fn inverse(&self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    /// Turns a vector from the axes of the body to those of the world.
    #[must_use]
    pub fn act(&self, vector: &Vector2<T>) -> Vector2<T> {
        let (x, y) = (vector[0], vector[1]);
        Vector2::new(self.cos * x - self.sin * y, self.sin * x + self.cos * y)
    }

    /// The direction itself, as a vector of length 1.
    #[must_use]
    pub const fn direction(&self) -> Vector2<T> {
        Vector2::new(self.cos, self.sin)
    }
}

impl<T: Copy> Heading<T> {
    /// A direction from its angle to the x axis, in rad. Full turns make no difference.
    #[must_use]
    pub fn exp<S: Real>(angle: T) -> Self
    where
        T: Number<S>,
    {
        let (sin, cos) = angle.sin_cos();
        Self { cos, sin }
    }

    /// The angle to the x axis, from -π to π, in rad.
    #[must_use]
    pub fn log<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        self.sin.atan2(self.cos)
    }
}

impl<T: Scalar> Mul for Heading<T> {
    type Output = Self;

    fn mul(self, other: Self) -> Self {
        let cos = self.cos * other.cos - self.sin * other.sin;
        let sin = self.sin * other.cos + self.cos * other.sin;
        // Keeps the length at 1, as for a `Rotation`.
        let one = T::one();
        let two = one + one;
        let k = (two + one - (cos * cos + sin * sin)) / two;
        Self {
            cos: cos * k,
            sin: sin * k,
        }
    }
}

impl<T: Real> Manifold<T, 1> for Heading<T> {
    fn plus(&self, step: &Vector1<T>) -> Self {
        *self * Self::exp(step[0])
    }

    fn minus(&self, from: &Self) -> Vector1<T> {
        Vector1::new((from.inverse() * *self).log())
    }
}

/// Where something is on flat ground, and where it looks.
///
/// The same as a [`Pose`](crate::Pose) in 2D, for robots that drive.
///
/// ```
/// use core::f32::consts::{FRAC_PI_2, PI};
/// use trimline::{Manifold, PlanarPose, nalgebra::Vector3};
///
/// // A quarter of a circle to the left with a radius of 1 m: it drives π/2 m ahead while it turns by 90°.
/// let start = PlanarPose::identity();
/// let end = start.plus(&Vector3::new(FRAC_PI_2, 0.0, FRAC_PI_2));
/// assert!((end.position[0] - 1.0).abs() < 1e-6 && (end.position[1] - 1.0).abs() < 1e-6);
/// ```
///
/// A step has 3 numbers: movements ahead and to the left in m, and a turn to the left in rad. All happen at the same time, so it is an
/// arc. For a robot with wheels, that is exactly what its wheel sensors measure.
///
/// **In a filter with a sensor that measures the position alone,** such as a satellite receiver, use a [`Pair`](skeg::manifold::Pair) of a vector and a [`Heading`]
/// as the state, and not this. [`Pose`](crate::Pose#in-a-filter) tells why.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
#[doc(alias = "SE2")]
pub struct PlanarPose<T> {
    /// Where it is, seen from the world, in m.
    pub position: Vector2<T>,
    /// Where it looks.
    pub heading: Heading<T>,
}

impl<T: Scalar> PlanarPose<T> {
    /// At this place, looking there.
    #[must_use]
    pub const fn new(position: Vector2<T>, heading: Heading<T>) -> Self {
        Self { position, heading }
    }

    /// In the middle of the world, looking along its x axis.
    #[must_use]
    pub fn identity() -> Self {
        Self::new(Vector2::from_element(T::zero()), Heading::identity())
    }

    /// The other way round: where the world is, seen from here.
    #[must_use]
    pub fn inverse(&self) -> Self {
        let heading = self.heading.inverse();
        Self::new(heading.act(&self.position.map(|x| -x)), heading)
    }

    /// Where a point is in the world, if this is where the body sees it.
    #[must_use]
    pub fn act(&self, point: &Vector2<T>) -> Vector2<T> {
        let turned = self.heading.act(point);
        Vector2::new(turned[0] + self.position[0], turned[1] + self.position[1])
    }

    /// Turns a step along the axes of the body into the same step along those of the world.
    ///
    /// `pose * PlanarPose::exp(step)` is `PlanarPose::exp(pose.adjoint() * step) * pose`.
    #[must_use]
    pub fn adjoint(&self) -> Matrix3<T> {
        let ahead = self.heading.act(&Vector2::new(T::one(), T::zero()));
        let (cos, sin, o) = (ahead[0], ahead[1], T::zero());
        Matrix3::new(
            cos,
            -sin,
            self.position[1], //
            sin,
            cos,
            -self.position[0], //
            o,
            o,
            T::one(),
        )
    }
}

impl<T: Copy> PlanarPose<T> {
    /// Where an arc leads from the [identity](Self::identity).
    #[must_use]
    pub fn exp<S: Real>(step: &Vector3<T>) -> Self
    where
        T: Number<S>,
    {
        let (x, y, turn) = (step[0], step[1], step[2]);
        let angle = Angle::from_square(turn * turn);
        let (along, across) = (angle.sinc(), angle.versine() * turn);
        Self {
            position: Vector2::new(along * x - across * y, across * x + along * y),
            heading: Heading::exp(turn),
        }
    }

    /// The step that leads here from the [identity](Self::identity). It takes the short way for the turn.
    #[must_use]
    pub fn log<S: Real>(&self) -> Vector3<T>
    where
        T: Number<S>,
    {
        let turn = self.heading.log();
        let half = turn * T::constant(0.5);
        let along = T::one() - Angle::from_square(turn * turn).bend() * turn * turn;
        let (x, y) = (self.position[0], self.position[1]);
        Vector3::new(along * x + half * y, along * y - half * x, turn)
    }

    /// How [`exp`](Self::exp) responds to a small change of the step, as for a [`Rotation`](crate::Rotation::right_jacobian).
    #[must_use]
    pub fn right_jacobian<S: Real>(step: &Vector3<T>) -> Matrix3<T>
    where
        T: Number<S>,
    {
        let (x, y, turn) = (step[0], step[1], step[2]);
        let angle = Angle::from_square(turn * turn);
        let (along, across) = (angle.sinc(), angle.versine() * turn);
        // How these two change with the turn.
        let along_slope = (angle.lag() - angle.versine()) * turn;
        let across_slope = along - angle.versine();
        let moved = Vector2::new(
            along_slope * x - across_slope * y,
            across_slope * x + along_slope * y,
        );
        let aside = Heading::exp(-turn).act(&moved);
        let o = T::zero();
        Matrix3::new(
            along,
            across,
            aside[0], //
            -across,
            along,
            aside[1], //
            o,
            o,
            T::one(),
        )
    }
}

impl<T: Scalar> Mul for PlanarPose<T> {
    type Output = Self;

    fn mul(self, other: Self) -> Self {
        Self::new(self.act(&other.position), self.heading * other.heading)
    }
}

impl<T: Real> Manifold<T, 3> for PlanarPose<T> {
    fn plus(&self, step: &Vector3<T>) -> Self {
        *self * Self::exp(step)
    }

    fn minus(&self, from: &Self) -> Vector3<T> {
        let back = from.heading.inverse();
        let position = back.act(&(self.position - from.position));
        Self::new(position, back * self.heading).log()
    }

    fn transport(&self, step: &Vector3<T>) -> Matrix3<T> {
        Self::exp(step).inverse().adjoint()
    }
}
