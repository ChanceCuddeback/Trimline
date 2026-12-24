use core::ops::Mul;

use nalgebra::{Matrix3, Vector3};
use skeg::{optimize::Number, real::Real};

use crate::series::Angle;

/// How something is turned in space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotation<T> {
    w: T,
    v: Vector3<T>,
}

fn cross<S: Real, T: Number<S>>(a: &Vector3<T>, b: &Vector3<T>) -> Vector3<T> {
    Vector3::new(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
}

/// The matrix that does what the cross product with `v` does.
pub(crate) fn skew<S: Real, T: Number<S>>(v: &Vector3<T>) -> Matrix3<T> {
    let o = T::zero();
    Matrix3::new(o, -v[2], v[1], v[2], o, -v[0], -v[1], v[0], o)
}

impl<T: Copy> Rotation<T> {
    /// A turn by `turn.norm()` around `turn`, in rad.
    pub fn exp<S: Real>(turn: &Vector3<T>) -> Self
    where
        T: Number<S>,
    {
        let (w, k) = Angle::of(turn).half();
        Self { w, v: turn * k }
    }

    /// The shortest turn that leads here.
    pub fn log<S: Real>(&self) -> Vector3<T>
    where
        T: Number<S>,
    {
        let (w, v) = if self.w.value() < S::zero() {
            (-self.w, -self.v)
        } else {
            (self.w, self.v)
        };
        let square = v.dot(&v);
        let small: S = skeg::real::real(0.01);
        if square.value() < small {
            // atan(x) / x in x², where x is the tangent of half the angle.
            let x = square / (w * w);
            let c = T::constant;
            let mut sum = T::zero();
            for n in (0..9).rev() {
                let sign = if n % 2 == 0 { 1.0 } else { -1.0 };
                sum = sum * x + c(sign / f64::from(2 * n + 1));
            }
            return v * (sum * c(2.0) / w);
        }
        let sin = square.sqrt();
        v * (sin.atan2(w) * T::constant(2.0) / sin)
    }

    /// The right Jacobian.
    pub fn right_jacobian<S: Real>(turn: &Vector3<T>) -> Matrix3<T>
    where
        T: Number<S>,
    {
        let angle = Angle::of(turn);
        let k = skew(turn);
        Matrix3::identity() - k * angle.versine() + k * k * angle.lag()
    }

    /// Its inverse.
    pub fn right_jacobian_inverse<S: Real>(turn: &Vector3<T>) -> Matrix3<T>
    where
        T: Number<S>,
    {
        let k = skew(turn);
        Matrix3::identity() + k * T::constant(0.5) + k * k * Angle::of(turn).bend()
    }

    /// Turns a vector.
    pub fn act<S: Real>(&self, x: &Vector3<T>) -> Vector3<T>
    where
        T: Number<S>,
    {
        let t = cross(&self.v, x) * T::constant(2.0);
        x + t * self.w + cross(&self.v, &t)
    }

    /// The quaternion.
    pub const fn quaternion(&self) -> (&T, &Vector3<T>) {
        (&self.w, &self.v)
    }
}

impl Mul for Rotation<f32> {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        Self {
            w: self.w * b.w - self.v.dot(&b.v),
            v: b.v * self.w + self.v * b.w + self.v.cross(&b.v),
        }
    }
}
