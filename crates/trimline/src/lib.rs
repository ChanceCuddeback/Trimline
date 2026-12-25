#![doc = include_str!("../README.md")]
#![no_std]

pub mod attitude;
pub mod imu;
mod planar;
mod pose;
mod rotation;
mod scalar;
#[cfg(feature = "postcard-schema")]
mod schema;
mod series;
mod time;

pub use nalgebra;
pub use planar::{Heading, PlanarPose};
pub use pose::Pose;
pub use rotation::Rotation;
pub use scalar::Scalar;
pub use skeg;
pub use skeg::manifold::{Manifold, Pair};
