use core::ops::Mul;

use nalgebra::{Isometry3, Matrix3, Matrix6, Translation3, Vector3, Vector6};
use skeg::{manifold::Manifold, optimize::Number, real::Real};

use crate::{
    Rotation, Scalar,
    series::{Angle, cross, cross_matrices, cross_matrix, dot},
};

/// Where something is in 3D, and how it is turned.
///
/// It leads from the axes of a body to those of the world. `a * b` is the pose of something that is at `b` as seen from `a`, such as a
/// camera on a robot.
///
/// ```
/// use core::f32::consts::FRAC_PI_2;
/// use trimline::{Pose, Rotation, nalgebra::Vector3};
///
/// // A robot 2 m ahead that looks to the left, with a camera 0.1 m in front of its middle.
/// let left = Rotation::exp(&Vector3::new(0.0, 0.0, FRAC_PI_2));
/// let robot = Pose::new(Vector3::new(2.0, 0.0, 0.0), left);
/// let camera = robot * Pose::new(Vector3::new(0.1, 0.0, 0.0), Rotation::identity());
/// assert!((camera.position - Vector3::new(2.0, 0.1, 0.0)).norm() < 1e-6);
/// ```
///
/// # Steps
///
/// A step has 6 numbers: a movement in m and a turn in rad, both along the axes of the **body**, in this order. Both happen at the same time,
/// so a step is an arc: this is where a body gets that keeps its speed and its turning rate for a second. (The C++ library `manif`
/// does the same.)
///
/// # In a filter
///
/// Use a pose as the state of a [Kalman filter](skeg::kalman::Kalman) if what moves it and what measures it are along the axes of the body: wheels, or a camera that sees
/// a marker.
///
/// **If a sensor measures the position alone, such as a satellite receiver, do not.** Take a [`Pair`](skeg::manifold::Pair) of a vector and a [`Rotation`] instead, or
/// a [`BodyState`](crate::body::BodyState). In a step of a pose, where it is depends on how it is turned. While the filter does not know that well, each position
/// seems to tell it something about the turn. That is wrong, and it becomes sure of it. In a simulation of a rover that did not know its heading by 30°, the filter was off by
/// 15° to 35° in the end and claimed 11°. With a pair, it was off by what it claimed.
///
/// A sensor that measures a whole pose fits into any [`SensorModel`](skeg::kalman::SensorModel) with this residual and this Jacobian:
///
/// ```
/// # use trimline::{Manifold, Pose, Rotation, nalgebra::{Vector3, Vector6}};
/// # let state = Pose::new(Vector3::new(1.0, 2.0, 0.0), Rotation::exp(&Vector3::new(0.1, 0.0, 0.5_f64)));
/// # let measured = state.plus(&Vector6::new(0.3, 0.1, 0.0, 0.0, 0.4, -0.2));
/// let residual = measured.minus(&state);
/// let jacobian = Pose::right_jacobian_inverse(&-residual);
/// # let step = Vector6::new(2.0, -1.0, 1.0, 1.0, -3.0, 2.0) * 1e-6;
/// # let seen = residual - measured.minus(&state.plus(&step));
/// # assert!((seen - jacobian * step).norm() < 1e-11);
/// ```
///
/// `==` compares the numbers and not where they lead. The same rotation can be stored in two ways with opposite signs, and rounding makes a difference too.
/// To see whether two poses are close, use the length of `a.minus(&b)`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
#[doc(alias = "SE3")]
#[doc(alias = "transform")]
#[doc(alias = "isometry")]
pub struct Pose<T> {
    /// Where it is, seen from the world, in m.
    pub position: Vector3<T>,
    /// How it is turned, from its own axes to those of the world.
    pub rotation: Rotation<T>,
}

impl<T: Scalar> Pose<T> {
    /// At this place, turned like this.
    #[must_use]
    pub const fn new(position: Vector3<T>, rotation: Rotation<T>) -> Self {
        Self { position, rotation }
    }

    /// In the middle of the world, and not turned.
    #[must_use]
    pub fn identity() -> Self {
        Self::new(Vector3::from_element(T::zero()), Rotation::identity())
    }

    /// The other way round: where the world is, seen from here.
    #[must_use]
    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self {
            position: rotation.act(&self.position.map(|x| -x)),
            rotation,
        }
    }

    /// Where a point is in the world, if this is where the body sees it.
    #[must_use]
    pub fn act(&self, point: &Vector3<T>) -> Vector3<T> {
        let turned = self.rotation.act(point);
        Vector3::from_fn(|i, _| turned[i] + self.position[i])
    }

    /// Turns a step along the axes of the body into the same step along those of the world.
    ///
    /// `pose * Pose::exp(step)` is `Pose::exp(pose.adjoint() * step) * pose`.
    #[must_use]
    pub fn adjoint(&self) -> Matrix6<T> {
        let turn = self.rotation.matrix();
        blocks(&turn, &product(&cross_matrix(&self.position), &turn))
    }
}

/// The movement and the turn of a step.
fn split<T: nalgebra::Scalar + Copy>(step: &Vector6<T>) -> (Vector3<T>, Vector3<T>) {
    (
        Vector3::new(step[0], step[1], step[2]),
        Vector3::new(step[3], step[4], step[5]),
    )
}

fn join<T: nalgebra::Scalar + Copy>(movement: &Vector3<T>, turn: &Vector3<T>) -> Vector6<T> {
    Vector6::from_fn(|i, _| if i < 3 { movement[i] } else { turn[i - 3] })
}

impl<T: Copy> Pose<T> {
    /// Where an arc leads from the [identity](Self::identity), for a [step](Self#steps).
    #[must_use]
    pub fn exp<S: Real>(step: &Vector6<T>) -> Self
    where
        T: Number<S>,
    {
        let (movement, turn) = split(step);
        let angle = Angle::from_square(dot(&turn, &turn));
        Self {
            position: bent(&movement, &turn, angle.versine(), angle.lag()),
            rotation: Rotation::exp(&turn),
        }
    }

    /// The [step](Self#steps) that leads here from the [identity](Self::identity). It takes the short way for the turn.
    #[must_use]
    pub fn log<S: Real>(&self) -> Vector6<T>
    where
        T: Number<S>,
    {
        let turn = self.rotation.log();
        let angle = Angle::from_square(dot(&turn, &turn));
        let movement = bent(&self.position, &turn, T::constant(-0.5), angle.bend());
        join(&movement, &turn)
    }

    /// How [`exp`](Self::exp) responds to a small change of the step, as for a [`Rotation`](Rotation::right_jacobian).
    #[must_use]
    pub fn right_jacobian<S: Real>(step: &Vector6<T>) -> Matrix6<T>
    where
        T: Number<S>,
    {
        let turn = Rotation::right_jacobian(&split(step).1);
        blocks(&turn, &aside(step))
    }

    /// The inverse of the [right Jacobian](Self::right_jacobian). It does not exist for a full turn.
    #[must_use]
    pub fn right_jacobian_inverse<S: Real>(step: &Vector6<T>) -> Matrix6<T>
    where
        T: Number<S>,
    {
        let turn = Rotation::right_jacobian_inverse(&split(step).1);
        let aside = product(&product(&turn, &aside(step)), &turn);
        blocks(&turn, &aside.map(|x| -x))
    }
}

/// `v + a (turn × v) + b (turn × (turn × v))`
fn bent<S: Real, T: Number<S>>(v: &Vector3<T>, turn: &Vector3<T>, a: T, b: T) -> Vector3<T> {
    let once = cross(turn, v);
    let twice = cross(turn, &once);
    Vector3::from_fn(|i, _| v[i] + once[i] * a + twice[i] * b)
}

/// How the end of an arc moves with a small change of the turn, along the axes that the body has there.
fn aside<S: Real, T: Number<S>>(step: &Vector6<T>) -> Matrix3<T> {
    let (movement, turn) = split(step);
    let angle = Angle::from_square(dot(&turn, &turn));
    let (a, b) = (angle.versine(), angle.lag());
    let (a_slope, b_slope) = angle.slopes();
    let once = cross(&turn, &movement);
    let twice = cross(&turn, &once);
    // The position is `movement + a once + b twice`. This is its derivative.
    let (of_once, of_twice) = (
        cross_matrix(&movement),
        (cross_matrix(&once), cross_matrices(&turn, &movement)),
    );
    let along = Vector3::from_fn(|i, _| once[i] * a_slope + twice[i] * b_slope);
    let there = Matrix3::from_fn(|r, c| {
        along[r] * turn[c] - of_once[(r, c)] * a - (of_twice.0[(r, c)] + of_twice.1[(r, c)]) * b
    });
    let back = Rotation::exp(&turn.map(|x| -x)).matrix();
    product(&back, &there)
}

/// `[turn, aside; 0, turn]`
fn blocks<T: Scalar>(turn: &Matrix3<T>, aside: &Matrix3<T>) -> Matrix6<T> {
    Matrix6::from_fn(|row, column| match (row < 3, column < 3) {
        (true, true) => turn[(row, column)],
        (true, false) => aside[(row, column - 3)],
        (false, true) => T::zero(),
        (false, false) => turn[(row - 3, column - 3)],
    })
}

/// The product of two matrices, for numbers that carry slopes too.
fn product<T: Scalar>(a: &Matrix3<T>, b: &Matrix3<T>) -> Matrix3<T> {
    Matrix3::from_fn(|r, c| a[(r, 0)] * b[(0, c)] + a[(r, 1)] * b[(1, c)] + a[(r, 2)] * b[(2, c)])
}

impl<T: Scalar> Mul for Pose<T> {
    type Output = Self;

    fn mul(self, other: Self) -> Self {
        Self::new(self.act(&other.position), self.rotation * other.rotation)
    }
}

impl<T: Real> Manifold<T, 6> for Pose<T> {
    fn plus(&self, step: &Vector6<T>) -> Self {
        *self * Self::exp(step)
    }

    fn minus(&self, from: &Self) -> Vector6<T> {
        // The difference first, so that nothing is lost far away from the middle of the world.
        let back = from.rotation.inverse();
        Self {
            position: back.act(&(self.position - from.position)),
            rotation: back * self.rotation,
        }
        .log()
    }

    fn transport(&self, step: &Vector6<T>) -> Matrix6<T> {
        Self::exp(step).inverse().adjoint()
    }
}

impl<T: Real> From<Isometry3<T>> for Pose<T> {
    fn from(isometry: Isometry3<T>) -> Self {
        Self::new(isometry.translation.vector, isometry.rotation.into())
    }
}

impl<T: Real> From<Pose<T>> for Isometry3<T> {
    fn from(pose: Pose<T>) -> Self {
        Self::from_parts(Translation3::from(pose.position), pose.rotation.into())
    }
}
