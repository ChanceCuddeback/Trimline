//! Helpers to describe types to a viewer.

use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};

use crate::{
    Heading, PlanarPose, Pose, Rotation,
    body::{Motion, Wrench},
    pointing::{Target, Tracking},
};

/// Only stands in for a column of numbers.
pub(crate) struct Numbers<T, const N: usize>(core::marker::PhantomData<[T; N]>);

impl<T: Schema, const N: usize> Schema for Numbers<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Vector",
        ty: &DataModelType::Tuple(&[T::SCHEMA; N]),
    };
}

/// Describes structs whose fields are vectors, or other things that have a description.
macro_rules! describe {
    ($($name:ident { $($field:ident: $ty:ty),+ $(,)? })+) => {$(
        impl<T: Schema> Schema for $name<T> {
            const SCHEMA: &'static NamedType = &NamedType {
                name: stringify!($name),
                ty: &DataModelType::Struct(&[$(&NamedValue {
                    name: stringify!($field),
                    ty: <$ty>::SCHEMA,
                }),+]),
            };
        }
    )+};
}

describe! {
    Rotation { v: Numbers<T, 3>, w: T }
    Pose { position: Numbers<T, 3>, rotation: Rotation<T> }
    Heading { cos: T, sin: T }
    PlanarPose { position: Numbers<T, 2>, heading: Heading<T> }
    Motion { pose: Pose<T>, velocity: Numbers<T, 3>, rate: Numbers<T, 3> }
    Wrench { force: Numbers<T, 3>, torque: Numbers<T, 3> }
    Target { rotation: Rotation<T>, rate: Numbers<T, 3>, acceleration: Numbers<T, 3> }
    Tracking { target: Target<T>, rotation: Rotation<T>, rate: Numbers<T, 3> }
}
