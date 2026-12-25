//! Smooth functions of an angle that divide by it. Close to 0, they need another formula.

use nalgebra::{Matrix3, Vector3};
use skeg::{
    optimize::Number,
    real::{Real, real},
};

use crate::Scalar;

/// Up to this angle squared, in rad², the sums below are as exact as an `f64`.
const SMALL: f64 = 0.25;

/// How many terms a sum has, enough for an `f64`.
const TERMS: usize = 8;

/// `1 / n!`
const fn inverse_factorial(n: usize) -> f64 {
    let (mut product, mut i) = (1.0, 2);
    while i <= n {
        product *= i as f64;
        i += 1;
    }
    1.0 / product
}

/// The terms of `cos a` (0), `sin a / a` (1), `(1 - cos a) / a²` (2) or `(a - sin a) / a³` (3), in powers of `a²`.
const fn terms(kind: usize) -> [f64; TERMS + 1] {
    let (mut all, mut n) = ([0.0; TERMS + 1], 0);
    while n <= TERMS {
        let size = inverse_factorial(2 * n + kind);
        all[n] = if n % 2 == 0 { size } else { -size };
        n += 1;
    }
    all
}

/// `(terms(kind) - times * terms(kind + 1)) / a²`, for two kinds that start with the same number then.
const fn difference(kind: usize, times: f64) -> [f64; TERMS] {
    let (first, second) = (terms(kind), terms(kind + 1));
    let (mut all, mut n) = ([0.0; TERMS], 0);
    while n < TERMS {
        all[n] = first[n + 1] - times * second[n + 1];
        n += 1;
    }
    all
}

/// `c[0] + c[1] x + c[2] x² + …`
fn sum<S: Real, T: Number<S>, const N: usize>(x: T, c: &[f64; N]) -> T {
    // Four are as exact as an `f32`.
    let count = if S::epsilon() > real(1e-10) { 4 } else { N };
    c.iter()
        .take(count)
        .rev()
        .fold(T::zero(), |sum, c| sum * x + T::constant(*c))
}

/// An angle `a`, from its square.
#[derive(Clone, Copy)]
pub(crate) struct Angle<T> {
    square: T,
    /// `a`, `sin(a / 2)` and `cos(a / 2)`, if it is not small.
    large: Option<(T, T, T)>,
}

impl<T: Copy> Angle<T> {
    pub(crate) fn from_square<S: Real>(square: T) -> Self
    where
        T: Number<S>,
    {
        let is_small = square.value() < real(SMALL);
        // NaN goes this way too, and stays one.
        let large = (!is_small).then(|| {
            let angle = square.sqrt();
            let (sin, cos) = (angle * T::constant(0.5)).sin_cos();
            (angle, sin, cos)
        });
        Self { square, large }
    }

    /// `cos(a / 2)` and `sin(a / 2) / a`
    pub(crate) fn half<S: Real>(&self) -> (T, T)
    where
        T: Number<S>,
    {
        const COS: [f64; TERMS + 1] = terms(0);
        const SIN: [f64; TERMS + 1] = terms(1);
        if let Some((angle, sin, cos)) = self.large {
            return (cos, sin / angle);
        }
        let x = self.square * T::constant(0.25);
        (sum(x, &COS), sum(x, &SIN) * T::constant(0.5))
    }

    /// `sin a / a`
    pub(crate) fn sinc<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        const SIN: [f64; TERMS + 1] = terms(1);
        self.large.map_or_else(
            || sum(self.square, &SIN),
            |(angle, sin, cos)| sin * cos * T::constant(2.0) / angle,
        )
    }

    /// `(1 - cos a) / a²`
    pub(crate) fn versine<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        const VERSINE: [f64; TERMS + 1] = terms(2);
        self.large.map_or_else(
            || sum(self.square, &VERSINE),
            |(_, sin, _)| sin * sin * T::constant(2.0) / self.square,
        )
    }

    /// `(a - sin a) / a³`
    pub(crate) fn lag<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        const LAG: [f64; TERMS + 1] = terms(3);
        self.large.map_or_else(
            || sum(self.square, &LAG),
            |(angle, sin, cos)| (angle - sin * cos * T::constant(2.0)) / (self.square * angle),
        )
    }

    /// `(1 - a / 2 · cot(a / 2)) / a²`
    pub(crate) fn bend<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        /// From the Bernoulli numbers.
        const BEND: [f64; 7] = [
            1.0 / 12.0,
            1.0 / 720.0,
            1.0 / 30_240.0,
            1.0 / 1_209_600.0,
            1.0 / 47_900_160.0,
            691.0 / 1_307_674_368_000.0,
            1.0 / 74_724_249_600.0,
        ];
        self.large.map_or_else(
            || sum(self.square, &BEND),
            |(angle, sin, cos)| (T::one() - angle * T::constant(0.5) * cos / sin) / self.square,
        )
    }

    /// How fast [`versine`](Self::versine) and [`lag`](Self::lag) change with `a`, divided by `a`.
    pub(crate) fn slopes<S: Real>(&self) -> (T, T)
    where
        T: Number<S>,
    {
        const VERSINE: [f64; TERMS] = difference(1, 2.0);
        const LAG: [f64; TERMS] = difference(2, 3.0);
        if self.large.is_none() {
            return (sum(self.square, &VERSINE), sum(self.square, &LAG));
        }
        let (versine, lag) = (self.versine(), self.lag());
        (
            (self.sinc() - versine * T::constant(2.0)) / self.square,
            (versine - lag * T::constant(3.0)) / self.square,
        )
    }
}

/// `atan2(sin, cos) / sin`, where `cos` is positive and `sin` is given by its square.
pub(crate) fn angle_over_sine<S: Real, T: Number<S>>(sin_square: T, cos: T) -> T {
    const ATAN: [f64; 9] = [
        1.0,
        -1.0 / 3.0,
        1.0 / 5.0,
        -1.0 / 7.0,
        1.0 / 9.0,
        -1.0 / 11.0,
        1.0 / 13.0,
        -1.0 / 15.0,
        1.0 / 17.0,
    ];
    if sin_square.value() < real(0.01) {
        return sum(sin_square / (cos * cos), &ATAN) / cos;
    }
    let sin = sin_square.sqrt();
    sin.atan2(cos) / sin
}

/// The matrix that does the same as a cross product with `v`.
pub(crate) fn cross_matrix<T: Scalar>(v: &Vector3<T>) -> Matrix3<T> {
    let o = T::zero();
    Matrix3::new(o, -v[2], v[1], v[2], o, -v[0], -v[1], v[0], o)
}

/// `cross_matrix(a) * cross_matrix(b)`, with less work.
pub(crate) fn cross_matrices<T: Scalar>(a: &Vector3<T>, b: &Vector3<T>) -> Matrix3<T> {
    let dot = dot(a, b);
    Matrix3::from_fn(|row, column| {
        let outer = b[row] * a[column];
        if row == column { outer - dot } else { outer }
    })
}

pub(crate) fn cross<T: Scalar>(a: &Vector3<T>, b: &Vector3<T>) -> Vector3<T> {
    Vector3::new(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
}

pub(crate) fn dot<T: Scalar>(a: &Vector3<T>, b: &Vector3<T>) -> T {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
