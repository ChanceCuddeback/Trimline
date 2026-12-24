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
                name: "w",
                ty: T::SCHEMA,
            },
            &NamedValue {
                name: "v",
                ty: Numbers::<T, 3>::SCHEMA,
            },
        ]),
    };
}
