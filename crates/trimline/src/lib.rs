#![doc = include_str!("../README.md")]
#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod guidance;
mod planar;
#[cfg(feature = "alloc")]
pub mod planning;
mod pose;
mod rotation;
mod scalar;
mod series;
pub mod trajectory;

pub use nalgebra;
pub use planar::{Heading, PlanarPose};
pub use pose::Pose;
pub use rotation::Rotation;
pub use scalar::Scalar;
pub use skeg;
pub use skeg::manifold::{Manifold, Pair};
