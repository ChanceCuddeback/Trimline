#![doc = include_str!("../README.md")]
#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod attitude;
pub mod body;
pub mod flight;
pub mod guidance;
pub mod imu;
pub mod navigation;
mod planar;
#[cfg(feature = "alloc")]
pub mod planning;
pub mod pointing;
mod pose;
mod rotation;
pub mod rotors;
mod scalar;
#[cfg(feature = "postcard-schema")]
mod schema;
mod series;
mod time;
pub mod trajectory;

pub use nalgebra;
pub use planar::{Heading, PlanarPose};
pub use pose::Pose;
pub use rotation::Rotation;
pub use scalar::Scalar;
pub use skeg;
pub use skeg::manifold::{Manifold, Pair};
