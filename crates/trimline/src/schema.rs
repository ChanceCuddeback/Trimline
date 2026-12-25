//! Helpers to describe types to a viewer.

use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};

/// Only stands in for a column of numbers.
pub(crate) struct Numbers<T, const N: usize>(core::marker::PhantomData<[T; N]>);

impl<T: Schema, const N: usize> Schema for Numbers<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Vector",
        ty: &DataModelType::Tuple(&[T::SCHEMA; N]),
    };
}

impl<T: Schema> Schema for crate::Rotation<T> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Rotation",
        ty: &DataModelType::Struct(&[
            &NamedValue {
                name: "v",
                ty: Numbers::<T, 3>::SCHEMA,
            },
            &NamedValue {
                name: "w",
                ty: T::SCHEMA,
            },
        ]),
    };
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
