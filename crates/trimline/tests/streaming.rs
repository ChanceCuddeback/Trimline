//! Whether the description of a type fits what is sent.
#![cfg(all(feature = "postcard-schema", feature = "serde"))]
#![allow(clippy::float_cmp, reason = "nothing is computed on the way")]

use postcard_schema::{
    Schema,
    schema::{DataModelType, DataModelVariant, NamedType},
};
use serde::Serialize;
use skeg::{Controller, Elapsed};
use trimline::{
    Heading, PlanarPose, Pose, Rotation,
    attitude::{AttitudeFilter, Noise},
    body::{Motion, Wrench},
    imu::{Calibrator, Imu, Progress, Side},
    nalgebra::{Vector2, Vector3},
    pointing::{Target, Tracking},
};

/// Reads bytes by nothing but their description, and lists each number with its name.
fn read(what: &'static NamedType, name: &str, bytes: &mut &[u8], out: &mut Vec<(String, f64)>) {
    let mut take = |count: usize| {
        let (first, rest) = bytes.split_at(count);
        *bytes = rest;
        first.to_vec()
    };
    match what.ty {
        DataModelType::F32 => {
            let bytes = take(4).try_into().unwrap();
            out.push((name.into(), f64::from(f32::from_le_bytes(bytes))));
        }
        // A small whole number takes one byte.
        DataModelType::Bool | DataModelType::U8 | DataModelType::U64 | DataModelType::Usize => {
            out.push((name.into(), f64::from(take(1)[0])));
        }
        DataModelType::Tuple(parts) => {
            for (i, part) in parts.iter().enumerate() {
                read(part, &format!("{name}.{i}"), bytes, out);
            }
        }
        DataModelType::Struct(fields) => {
            for field in *fields {
                read(field.ty, &format!("{name}.{}", field.name), bytes, out);
            }
        }
        DataModelType::Enum(variants) => {
            let variant = variants[usize::from(take(1)[0])];
            let name = format!("{name}.{}", variant.name);
            match variant.ty {
                DataModelVariant::NewtypeVariant(ty) => read(ty, &name, bytes, out),
                DataModelVariant::UnitVariant => out.push((name, 0.0)),
                other => panic!("nothing here uses {other:?}"),
            }
        }
        other => panic!("nothing here uses {other:?}"),
    }
}

fn numbers<T: Serialize + Schema>(value: &T) -> Vec<(String, f64)> {
    let all = postcard::to_allocvec(value).unwrap();
    let mut out = Vec::new();
    let mut left = all.as_slice();
    read(T::SCHEMA, "", &mut left, &mut out);
    assert!(left.is_empty(), "{} bytes are not described", left.len());
    out
}

fn get(all: &[(String, f64)], name: &str) -> f64 {
    all.iter()
        .find(|(n, _)| n == name)
        .unwrap_or_else(|| panic!("no {name} in {all:?}"))
        .1
}

#[test]
fn a_rotation_ends_with_its_scalar() {
    let turned = Rotation::exp(&Vector3::new(0.0, 0.2_f32, 0.0));
    let all = numbers(&turned);
    // As in `nalgebra` and ROS.
    let names: Vec<_> = all.iter().map(|(name, _)| name.as_str()).collect();
    assert_eq!(names, [".v.0", ".v.1", ".v.2", ".w"]);
    assert!((get(&all, ".w") - 0.1_f64.cos()).abs() < 1e-6);
    assert!((get(&all, ".v.1") - 0.1_f64.sin()).abs() < 1e-6);
}

#[test]
fn poses_are_what_they_say() {
    let turned = Rotation::exp(&Vector3::new(0.0, 0.2_f32, 0.0));
    let all = numbers(&Pose::new(Vector3::new(1.0, 2.0, 3.0), turned));
    assert_eq!(all.len(), 7);
    assert_eq!(get(&all, ".position.2"), 3.0);
    assert!((get(&all, ".rotation.v.1") - 0.1_f64.sin()).abs() < 1e-6);
    let all = numbers(&PlanarPose::new(
        Vector2::new(1.0, 2.0),
        Heading::exp(0.1_f32),
    ));
    assert_eq!(all.len(), 4);
    assert_eq!(get(&all, ".position.1"), 2.0);
    assert!((get(&all, ".heading.sin") - 0.1_f64.sin()).abs() < 1e-6);
}

#[test]
fn bodies_and_targets_are_what_they_say() {
    let turned = Rotation::exp(&Vector3::new(0.0, 0.2_f32, 0.0));
    let motion = Motion {
        pose: Pose::new(Vector3::new(1.0, 2.0, 3.0), turned),
        velocity: Vector3::new(4.0, 5.0, 6.0),
        rate: Vector3::new(7.0, 8.0, 9.0),
    };
    let all = numbers(&motion);
    assert_eq!(all.len(), 13);
    assert_eq!(get(&all, ".velocity.0"), 4.0);
    assert_eq!(get(&all, ".rate.2"), 9.0);

    let all = numbers(&Wrench {
        force: motion.velocity,
        torque: motion.rate,
    });
    assert_eq!(all.len(), 6);
    assert_eq!(get(&all, ".force.1"), 5.0);
    assert_eq!(get(&all, ".torque.1"), 8.0);

    let target = Target {
        rotation: turned,
        rate: motion.velocity,
        acceleration: motion.rate,
    };
    let all = numbers(&Tracking {
        target,
        rotation: Rotation::identity(),
        rate: motion.pose.position,
    });
    assert_eq!(all.len(), 4 + 3 + 3 + 4 + 3);
    assert_eq!(get(&all, ".target.acceleration.0"), 7.0);
    assert_eq!(get(&all, ".rotation.w"), 1.0);
    assert_eq!(get(&all, ".rate.2"), 3.0);
}

#[test]
fn only_a_rotation_is_read_as_one() {
    let read = |numbers: [f32; 4]| {
        let bytes = postcard::to_allocvec(&numbers).unwrap();
        postcard::from_bytes::<Rotation<f32>>(&bytes).ok()
    };
    for bad in [
        [0.0; 4],
        [0.0, 0.0, 3.0, 3.0],
        [f32::NAN, 0.0, 0.0, 1.0],
        [0.0, 0.0, 0.0, f32::INFINITY],
    ] {
        assert_eq!(read(bad), None, "{bad:?}");
    }
    let read = |numbers: [f32; 2]| {
        let bytes = postcard::to_allocvec(&numbers).unwrap();
        postcard::from_bytes::<Heading<f32>>(&bytes).ok()
    };
    assert_eq!(read([0.0; 2]), None);
    assert_eq!(read([f32::NAN, 1.0]), None);

    // A good one stays the same to the last bit, also after many products.
    let step = Rotation::exp(&Vector3::new(0.3, -0.2, 0.9_f32));
    let mut turned = step;
    for _ in 0..10_000 {
        turned = turned * step;
        let bytes = postcard::to_allocvec(&turned).unwrap();
        assert_eq!(postcard::from_bytes(&bytes), Ok(turned));
    }
}

#[test]
fn an_attitude_is_what_it_says() {
    let reading = Imu::from_dps_and_g([1.0_f32, 2.0, 3.0], [0.0, 0.6, 0.8]);
    assert!((get(&numbers(&reading), ".accel.1") - 0.6 * 9.80665).abs() < 1e-5);

    let mut filter = AttitudeFilter::new(Noise::default());
    let seen = filter.step(&reading, Elapsed::START).unwrap();
    let all = numbers(&seen);
    assert_eq!(all.len(), 4 + 3 + 3 + 36 + 5);
    assert_eq!(get(&all, ".rate.2"), f64::from(seen.rate.z));
    // Column by column.
    assert_eq!(
        get(&all, ".covariance.0.1"),
        f64::from(seen.covariance[(1, 0)])
    );
    assert_eq!(get(&all, ".verdict.accepted"), 1.0);
    let brief = numbers(&seen.brief());
    assert_eq!(get(&brief, ".tilt_sigma"), f64::from(seen.tilt_sigma()));
    assert_eq!(get(&brief, ".accepted"), 1.0);
}

#[test]
fn the_progress_of_a_calibration_is_what_it_says() {
    let mut calibrator = Calibrator::<f32>::new();
    let start = numbers(&calibrator.start());
    assert_eq!(get(&start, ".Waiting.wanted"), 6.0);
    let mut last = None;
    for side in Side::ALL {
        let raw = Imu {
            gyro: Vector3::new(0.01, 0.0, 0.0),
            accel: side.up::<f32>() * 9.80665 + Vector3::new(0.0, 0.0, 0.2),
        };
        for _ in 0..110 {
            last = calibrator.guide(&raw, Elapsed::seconds(0.01)).or(last);
        }
    }
    let Some(done @ Progress::Done(result)) = last else {
        panic!("{last:?}")
    };
    let all = numbers(&done);
    let matrix = result.calibration.accel_matrix;
    assert_eq!(
        get(&all, ".Done.calibration.accel_offset.2"),
        f64::from(result.calibration.accel_offset.z)
    );
    assert_eq!(
        get(&all, ".Done.calibration.accel_matrix.1.0"),
        f64::from(matrix[(0, 1)])
    );
    assert_eq!(all.len(), 30);
}
