use core::ops::{Add, Div, Mul, Neg, Sub};

use num_traits::{One, Zero};

/// Any kind of number that rotations and poses can be made of: `f32`, `f64`, and those that carry
/// [slopes](skeg::optimize::Slope) along, so that a planner can use them in its models.
///
/// Every type that can do all of this has it.
pub trait Scalar:
    nalgebra::Scalar
    + Copy
    + Zero
    + One
    + Neg<Output = Self>
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
{
}

impl<T> Scalar for T where
    T: nalgebra::Scalar
        + Copy
        + Zero
        + One
        + Neg<Output = Self>
        + Add<Output = Self>
        + Sub<Output = Self>
        + Mul<Output = Self>
        + Div<Output = Self>
{
}
