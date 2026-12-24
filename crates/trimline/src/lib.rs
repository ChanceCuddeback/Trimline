#![doc = include_str!("../README.md")]
#![no_std]

pub mod body;
mod planar;
pub mod pointing;
mod pose;
mod rotation;
mod scalar;
mod series;

pub use nalgebra;
pub use planar::{Heading, PlanarPose};
pub use pose::Pose;
pub use rotation::Rotation;
pub use scalar::Scalar;
pub use skeg::manifold::{Manifold, Pair};
