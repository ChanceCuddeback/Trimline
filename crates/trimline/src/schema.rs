//! Helpers to describe types to a viewer.

use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};

use crate::{
    Heading, PlanarPose, Pose, Rotation,
    body::{BodyState, Wrench},
    flight::Push,
    pointing::{Target, Tracking},
    rotors::Drag,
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
    BodyState { pose: Pose<T>, velocity: Numbers<T, 3>, rate: Numbers<T, 3> }
    Wrench { force: Numbers<T, 3>, torque: Numbers<T, 3> }
    Target { rotation: Rotation<T>, rate: Numbers<T, 3>, acceleration: Numbers<T, 3> }
    Push { thrust: T, target: Target<T> }
    Drag { across: T, along: T }
    Tracking { target: Target<T>, rotation: Rotation<T>, rate: Numbers<T, 3> }
}

// Guidance and planning. `Drive` describes itself.

impl<T: Schema, const N: usize> Schema for crate::trajectory::Moment<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Moment",
        ty: &DataModelType::Struct(&[
            &NamedValue {
                name: "position",
                ty: Numbers::<T, N>::SCHEMA,
            },
            &NamedValue {
                name: "velocity",
                ty: Numbers::<T, N>::SCHEMA,
            },
            &NamedValue {
                name: "acceleration",
                ty: Numbers::<T, N>::SCHEMA,
            },
        ]),
    };
}

/// Only for points, because a vector cannot describe itself.
#[cfg(feature = "alloc")]
impl<T: Schema, const N: usize> Schema for crate::planning::Route<nalgebra::SVector<T, N>, T> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Route",
        ty: &DataModelType::Struct(&[
            &NamedValue {
                name: "points",
                ty: &NamedType {
                    name: "Points",
                    ty: &DataModelType::Seq(Numbers::<T, N>::SCHEMA),
                },
            },
            &NamedValue {
                name: "length",
                ty: T::SCHEMA,
            },
            &NamedValue {
                name: "is_complete",
                ty: bool::SCHEMA,
            },
        ]),
    };
}
