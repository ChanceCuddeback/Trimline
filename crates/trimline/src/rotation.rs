use core::ops::Mul;

use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    manifold::Manifold,
    optimize::Number,
    real::{Real, all_finite, real},
};

use crate::{
    Scalar,
    series::{Angle, angle_over_sine, cross, cross_matrices, cross_matrix, dot},
};

/// How something is turned in 3D.
///
/// It leads from the axes of a body to those of the world: [`act`](Self::act) takes a direction as the body sees it, and
/// gives the same direction as the world sees it. `a * b` first turns by `b` and then by `a`.
///
/// ```
/// use core::f32::consts::FRAC_PI_2;
/// use trimline::{Manifold, Rotation, nalgebra::Vector3};
///
/// // A quarter turn to the left, about the axis that points up.
/// let left = Rotation::exp(&Vector3::new(0.0, 0.0, FRAC_PI_2));
/// let forward = left.act(&Vector3::x());
/// assert!((forward - Vector3::y()).norm() < 1e-6);
///
/// // The step between two of them, seen from the first one.
/// let step = left.minus(&Rotation::identity());
/// assert!((step[2] - FRAC_PI_2).abs() < 1e-6);
/// ```
///
/// # Steps
///
/// A step is a turn vector: its direction is the axis, and its length the angle in rad. Steps are about the axes of
/// the **body**, as a gyroscope measures them: `x.plus(step)` is `x * Rotation::exp(step)`. (The papers call this the right
/// perturbation. The C++ library `manif` does the same.)
///
/// The step between two rotations takes the short way, so it is never longer than half a turn. Close to that, a tiny change
/// can flip its direction, because both ways are equally short.
///
/// # Precision
///
/// It is a unit quaternion, and each product corrects its length. So rounding does not add up to something that is no
/// rotation. In `f32`, results are off by about 2e-7 rad.
///
/// `==` compares the four numbers, and not where they lead. A rotation can be stored in two ways, with opposite signs, and rounding makes a difference too.
/// To see whether two are close, use the length of `a.minus(&b)`, which is the angle between them.
///
/// With the feature `serde`, reading one fails if it is none, such as four zeros.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(
        try_from = "Saved<T>",
        bound(
            serialize = "T: nalgebra::Scalar + serde::Serialize",
            deserialize = "T: Real + serde::Deserialize<'de>"
        )
    )
)]
#[doc(alias = "SO3")]
#[doc(alias = "attitude")]
#[doc(alias = "orientation")]
pub struct Rotation<T> {
    // In this order, because that is how it is saved and sent: x, y, z, w.
    /// The axis times the sine of half the angle.
    v: Vector3<T>,
    /// The real part of the quaternion, the cosine of half the angle.
    w: T,
}

/// What is saved of a [`Rotation`], before anyone has checked it.
#[cfg(feature = "serde")]
#[derive(serde::Deserialize)]
#[serde(
    rename = "Rotation",
    bound(deserialize = "T: Real + serde::Deserialize<'de>")
)]
struct Saved<T> {
    v: Vector3<T>,
    w: T,
}

#[cfg(feature = "serde")]
impl<T: Real> TryFrom<Saved<T>> for Rotation<T> {
    type Error = &'static str;

    fn try_from(Saved { v, w }: Saved<T>) -> Result<Self, Self::Error> {
        // Not corrected, so that what is read is exactly what was saved.
        if is_unit(w * w + v.norm_squared()) {
            Ok(Self { v, w })
        } else {
            Err("not a rotation, because its length is not 1")
        }
    }
}

/// Whether this squared length is 1, apart from rounding. Not for a NaN.
#[cfg(feature = "serde")]
pub(crate) fn is_unit<T: Real>(squared: T) -> bool {
    FloatCore::abs(squared - T::one()) < real(1e-3)
}

impl<T: Scalar> Rotation<T> {
    /// Not turned at all.
    #[must_use]
    pub fn identity() -> Self {
        Self {
            w: T::one(),
            v: Vector3::from_element(T::zero()),
        }
    }

    /// The opposite turn, which leads from the world to the body.
    #[must_use]
    pub fn inverse(&self) -> Self {
        Self {
            w: self.w,
            v: self.v.map(|x| -x),
        }
    }

    /// The parts of the unit quaternion: `w`, and `x`, `y`, `z`. It has the same meaning with all signs changed.
    #[must_use]
    pub const fn quaternion(&self) -> (T, Vector3<T>) {
        (self.w, self.v)
    }

    /// Turns a vector from the axes of the body to those of the world.
    #[must_use]
    pub fn act(&self, vector: &Vector3<T>) -> Vector3<T> {
        let twice = cross(&self.v, vector).map(|x| x + x);
        let bent = cross(&self.v, &twice);
        Vector3::from_fn(|i, _| vector[i] + twice[i] * self.w + bent[i])
    }

    /// The matrix that does the same as [`act`](Self::act).
    #[must_use]
    pub fn matrix(&self) -> Matrix3<T> {
        let two = T::one() + T::one();
        let (turn, bend) = (cross_matrix(&self.v), cross_matrices(&self.v, &self.v));
        Matrix3::from_fn(|row, column| {
            let one = if row == column { T::one() } else { T::zero() };
            one + (turn[(row, column)] * self.w + bend[(row, column)]) * two
        })
    }
}

impl<T: Copy> Rotation<T> {
    /// A turn by the angle `turn.norm()`, in rad, around the axis `turn`.
    ///
    /// (This is the exponential map.)
    #[must_use]
    pub fn exp<S: Real>(turn: &Vector3<T>) -> Self
    where
        T: Number<S>,
    {
        let (w, k) = Angle::from_square(dot(turn, turn)).half();
        Self {
            w,
            v: turn.map(|x| x * k),
        }
    }

    /// The shortest turn that leads here from the [identity](Self::identity), as axis times angle in rad.
    ///
    /// (This is the logarithm.)
    #[must_use]
    pub fn log<S: Real>(&self) -> Vector3<T>
    where
        T: Number<S>,
    {
        // Both signs mean the same rotation. This one is the short way.
        let sign = if self.w.value() < S::zero() {
            -1.0
        } else {
            1.0
        };
        let sign = T::constant(sign);
        let k = angle_over_sine(dot(&self.v, &self.v), self.w * sign) * sign * T::constant(2.0);
        self.v.map(|x| x * k)
    }

    /// How `exp(turn)` responds to a small change of `turn`: `exp(turn + change)` is about
    /// `exp(turn) * exp(J * change)`.
    ///
    /// The one for changes in front, the left Jacobian, is that of `-turn`.
    #[must_use]
    pub fn right_jacobian<S: Real>(turn: &Vector3<T>) -> Matrix3<T>
    where
        T: Number<S>,
    {
        let angle = Angle::from_square(dot(turn, turn));
        combine(turn, -angle.versine(), angle.lag())
    }

    /// The inverse of the [right Jacobian](Self::right_jacobian): how [`log`](Self::log) responds to a small turn. It does not exist for
    /// a full turn.
    #[must_use]
    pub fn right_jacobian_inverse<S: Real>(turn: &Vector3<T>) -> Matrix3<T>
    where
        T: Number<S>,
    {
        let angle = Angle::from_square(dot(turn, turn));
        combine(turn, T::constant(0.5), angle.bend())
    }
}

/// `1 + a [v] + b [v]²`, where `[v]` is the cross product with `v`.
fn combine<S: Real, T: Number<S>>(v: &Vector3<T>, a: T, b: T) -> Matrix3<T> {
    let (once, twice) = (cross_matrix(v), cross_matrices(v, v));
    Matrix3::from_fn(|row, column| {
        let one = if row == column { T::one() } else { T::zero() };
        one + once[(row, column)] * a + twice[(row, column)] * b
    })
}

impl<T: Scalar> Mul for Rotation<T> {
    type Output = Self;

    /// Turns by `other` first, about the axes of the body.
    fn mul(self, other: Self) -> Self {
        let (a, b) = (&self.v, &other.v);
        let (p, q) = (self.w, other.w);
        let w = p * q - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
        let x = p * b[0] + a[0] * q + a[1] * b[2] - a[2] * b[1];
        let y = p * b[1] + a[1] * q + a[2] * b[0] - a[0] * b[2];
        let z = p * b[2] + a[2] * q + a[0] * b[1] - a[1] * b[0];
        // One step of Newton's method for the length. That is enough, because it is almost 1.
        let one = T::one();
        let two = one + one;
        let k = (two + one - (w * w + x * x + y * y + z * z)) / two;
        Self {
            w: w * k,
            v: Vector3::new(x * k, y * k, z * k),
        }
    }
}

impl<T: Real> Manifold<T, 3> for Rotation<T> {
    fn plus(&self, step: &Vector3<T>) -> Self {
        *self * Self::exp(step)
    }

    fn minus(&self, from: &Self) -> Vector3<T> {
        (from.inverse() * *self).log()
    }

    fn transport(&self, step: &Vector3<T>) -> Matrix3<T> {
        Self::exp(step).inverse().matrix()
    }
}

impl<T: Real> Rotation<T> {
    /// The shortest turn that makes `from` point where `to` does. Their lengths do not matter.
    ///
    /// `None` if one of them has no direction, because it is 0 or not finite. If they are opposite, all ways are equally short, and it
    /// takes one of them.
    #[must_use]
    pub fn between(from: &Vector3<T>, to: &Vector3<T>) -> Option<Self> {
        let normal = |v: &Vector3<T>| {
            // So that large and small ones do not overflow.
            let size = v.amax();
            let v = v / size;
            // The largest number of a vector may hide a NaN.
            let is_valid = all_finite(&v) && FloatCore::is_finite(size) && size > T::zero();
            is_valid.then(|| v.normalize())
        };
        let (from, to) = (normal(from)?, normal(to)?);
        // Halfway between two directions, and across. Their lengths are twice the cosine and the sine of half the angle.
        let (middle, across) = (from + to, to - from);
        if from.dot(&to) > T::zero() {
            let middle = middle.normalize();
            return Some(Self {
                w: from.dot(&middle),
                v: from.cross(&middle),
            });
        }
        // If they are exactly opposite, any axis at a right angle will do.
        let axis = from.cross(&to);
        let axis = axis
            .try_normalize(real::<T>(8.0) * T::epsilon())
            .unwrap_or_else(|| from.cross(&Vector3::ith(from.iamin(), T::one())));
        // Rounding must not tilt it, because then it would miss.
        let axis = (axis - from * axis.dot(&from)).normalize();
        let half = real::<T>(0.5);
        Some(Self {
            w: middle.norm() * half,
            v: axis * (across.norm() * half),
        })
    }
}

impl<T: Real> From<UnitQuaternion<T>> for Rotation<T> {
    fn from(q: UnitQuaternion<T>) -> Self {
        Self {
            w: q.w,
            v: q.imag(),
        }
    }
}

impl<T: Real> From<Rotation<T>> for UnitQuaternion<T> {
    fn from(rotation: Rotation<T>) -> Self {
        Self::new_unchecked(Quaternion::from_parts(rotation.w, rotation.v))
    }
}
