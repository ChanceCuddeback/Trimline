#![doc = include_str!("../README.md")]
#![no_std]

pub mod attitude;
pub mod body;
pub mod imu;
mod planar;
pub mod pointing;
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
