//! Smooth functions of an angle that divide by it, so they need another formula close to 0.

use nalgebra::Vector3;
use skeg::{optimize::Number, real::Real};

/// Up to this angle squared, in rad², the sums below are exact to the last digits of an `f64`.
const SMALL: f64 = 0.25;

/// `c[0] + c[1] x + c[2] x² + …`
fn sum<S: Real, T: Number<S>>(x: T, c: [f64; 7]) -> T {
    c.iter()
        .rev()
        .fold(T::zero(), |sum, c| sum * x + T::constant(*c))
}

/// What the formulas for rotations need of an angle `a`, from its square.
pub(crate) struct Angle<T> {
    square: T,
    /// `a`, `sin(a / 2)` and `cos(a / 2)`, if it is not small.
    large: Option<(T, T, T)>,
}

impl<T: Copy> Angle<T> {
    pub(crate) fn of<S: Real>(turn: &Vector3<T>) -> Self
    where
        T: Number<S>,
    {
        let square = turn.dot(turn);
        let is_small = square.value() < skeg::real::real(SMALL);
        let large = (!is_small).then(|| {
            let angle = square.sqrt();
            let (sin, cos) = (angle * T::constant(0.5)).sin_cos();
            (angle, sin, cos)
        });
        Self { square, large }
    }

    /// `cos(a / 2)` and `sin(a / 2) / a`.
    pub(crate) fn half<S: Real>(&self) -> (T, T)
    where
        T: Number<S>,
    {
        if let Some((angle, sin, cos)) = self.large {
            return (cos, sin / angle);
        }
        let x = self.square * T::constant(0.25);
        (sum(x, COS), sum(x, SIN) * T::constant(0.5))
    }

    /// `(1 - cos a) / a²`
    pub(crate) fn versine<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        self.large.map_or_else(
            || {
                let half = sum(self.square * T::constant(0.25), SIN);
                half * half * T::constant(0.5)
            },
            |(_, sin, _)| sin * sin * T::constant(2.0) / self.square,
        )
    }

    /// `(a - sin a) / a³`
    pub(crate) fn lag<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        self.large.map_or_else(
            || sum(self.square, LAG),
            |(angle, sin, cos)| {
                (angle - sin * cos * T::constant(2.0)) / (self.square * angle)
            },
        )
    }

    /// `(1 - a / 2 · cot(a / 2)) / a²`
    pub(crate) fn bend<S: Real>(&self) -> T
    where
        T: Number<S>,
    {
        self.large.map_or_else(
            || sum(self.square, BEND),
            |(angle, sin, cos)| (T::one() - angle * T::constant(0.5) * cos / sin) / self.square,
        )
    }
}

/// `sin(a) / a` in `a²`.
const SIN: [f64; 7] = [
    1.0,
    -1.0 / 6.0,
    1.0 / 120.0,
    -1.0 / 5_040.0,
    1.0 / 362_880.0,
    -1.0 / 39_916_800.0,
    1.0 / 6_227_020_800.0,
];

/// `cos(a)` in `a²`.
const COS: [f64; 7] = [
    1.0,
    -1.0 / 2.0,
    1.0 / 24.0,
    -1.0 / 720.0,
    1.0 / 40_320.0,
    -1.0 / 3_628_800.0,
    1.0 / 479_001_600.0,
];

const LAG: [f64; 7] = [
    1.0 / 6.0,
    -1.0 / 120.0,
    1.0 / 5_040.0,
    -1.0 / 362_880.0,
    1.0 / 39_916_800.0,
    -1.0 / 6_227_020_800.0,
    1.0 / 1_307_674_368_000.0,
];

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
