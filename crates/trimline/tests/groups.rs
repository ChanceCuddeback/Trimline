//! The laws that filters and controllers rely on, for all types and both precisions.

mod common;

use common::Rng;
use skeg::real::{Real, real};
use trimline::{
    Heading, Manifold, Pair, PlanarPose, Pose, Rotation,
    nalgebra::{Isometry3, Matrix3, SMatrix, SVector, Vector2, Vector3, Vector6},
};

/// A step whose last `turning` numbers are a turn of less than half a circle.
fn step<const N: usize>(rng: &mut Rng, turning: usize) -> SVector<f64, N> {
    let angle = rng.angle();
    let turn = rng.vector::<3>(angle);
    let mut step = SVector::<f64, N>::from_fn(|_, _| 2.0 * rng.normal());
    for i in 0..turning {
        step[N - turning + i] = if turning == 1 {
            turn.norm() * turn[0].signum()
        } else {
            turn[i]
        };
    }
    step
}

fn laws<T, const N: usize, X>(start: X, turning: usize, digits: f64)
where
    T: Real + Into<f64>,
    X: Manifold<T, N>,
{
    let off = |a: SVector<T, N>, b: SVector<T, N>| -> f64 { (a - b).norm().into() };
    let (mut rng, mut x) = (Rng(3), start);
    for i in 0..5_000 {
        let a = step::<N>(&mut rng, turning).map(real::<T>);
        let y = x.plus(&step::<N>(&mut rng, turning).map(real::<T>));
        assert!(off(x.minus(&x), SVector::zeros()) < digits);
        assert!(off(x.plus(&a).minus(&x), a) < digits, "{i} {a}");
        let back = x.plus(&y.minus(&x)).minus(&y);
        assert!(off(back, SVector::zeros()) < digits, "{i} {back}");
        // Not too far away, where an `f32` has few digits left.
        x = if i % 10 == 0 { start } else { x.plus(&a) };
    }
}

#[test]
fn a_step_leads_to_where_it_says() {
    laws::<f64, 3, _>(Rotation::<f64>::identity(), 3, 1e-13);
    laws::<f64, 6, _>(Pose::<f64>::identity(), 3, 2e-12);
    laws::<f64, 1, _>(Heading::<f64>::identity(), 1, 1e-14);
    laws::<f64, 3, _>(PlanarPose::<f64>::identity(), 1, 2e-12);
    laws::<f64, 6, _>(
        Pair::<_, 3, _, 3>(Vector3::<f64>::zeros(), Rotation::<f64>::identity()),
        3,
        1e-13,
    );
    laws::<f32, 3, _>(Rotation::<f32>::identity(), 3, 1e-5);
    laws::<f32, 6, _>(Pose::<f32>::identity(), 3, 2e-3);
    laws::<f32, 1, _>(Heading::<f32>::identity(), 1, 2e-6);
    laws::<f32, 3, _>(PlanarPose::<f32>::identity(), 1, 2e-3);
}

/// The Jacobian against what small changes do.
fn slopes<const N: usize>(f: impl Fn(&SVector<f64, N>) -> SVector<f64, N>) -> SMatrix<f64, N, N> {
    let small = 1e-5;
    SMatrix::from_fn(|row, column| {
        let mut change = SVector::zeros();
        change[column] = small;
        (f(&change)[row] - f(&-change)[row]) / (2.0 * small)
    })
}

fn small_changes<const N: usize, X: Manifold<f64, N>>(
    x: X,
    turning: usize,
    right_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, N, N>,
) {
    let mut rng = Rng(4);
    for _ in 0..1_000 {
        let a = step::<N>(&mut rng, turning);
        let there = x.plus(&a);
        // Of the step.
        let seen = slopes(|change| x.plus(&(a + change)).minus(&there));
        assert!((right_jacobian(&a) - seen).norm() < 1e-7, "{a}{seen}");
        // Of where it starts.
        let seen = slopes(|error| x.plus(error).plus(&a).minus(&there));
        assert!((x.transport(&a) - seen).norm() < 1e-7, "{a}{seen}");
    }
}

#[test]
fn a_small_change_does_what_the_matrices_say() {
    small_changes(Rotation::identity(), 3, Rotation::right_jacobian);
    small_changes(Pose::identity(), 3, Pose::right_jacobian);
    small_changes::<1, _>(Heading::identity(), 1, |_| SMatrix::identity());
    small_changes(PlanarPose::identity(), 1, PlanarPose::right_jacobian);
}

#[test]
fn the_inverse_jacobians_are_the_inverse() {
    let mut rng = Rng(5);
    for _ in 0..2_000 {
        let a = step::<6>(&mut rng, 3);
        let turn = Vector3::new(a[3], a[4], a[5]);
        let one = Rotation::right_jacobian(&turn) * Rotation::right_jacobian_inverse(&turn);
        assert!((one - Matrix3::identity()).norm() < 1e-12, "{turn}{one}");
        let one = Pose::right_jacobian(&a) * Pose::right_jacobian_inverse(&a);
        assert!((one - SMatrix::identity()).norm() < 1e-11, "{a}{one}");
    }
}

/// An arc is what comes out of many tiny movements with a constant speed and turning rate.
#[test]
fn a_step_is_an_arc() {
    let mut rng = Rng(6);
    for _ in 0..20 {
        let a = step::<6>(&mut rng, 3);
        let (speed, rate) = (
            Vector3::new(a[0], a[1], a[2]),
            Vector3::new(a[3], a[4], a[5]),
        );
        let (mut place, mut turned) = (Vector3::zeros(), Matrix3::identity());
        let count = 20_000;
        let dt = 1.0 / f64::from(count);
        // Halfway through each part, with a rotation matrix from the plain definition.
        let part = |t: f64| {
            let k = (rate * t).cross_matrix();
            Matrix3::identity() + k + k * k / 2.0
        };
        for _ in 0..count {
            place += turned * part(dt / 2.0) * speed * dt;
            turned *= part(dt);
        }
        let pose = Pose::exp(&a);
        assert!((pose.position - place).norm() < 1e-6, "{a}{place}");
        assert!((pose.rotation.matrix() - turned).norm() < 1e-6);
        // The same for a flat world.
        let flat = PlanarPose::exp(&Vector3::new(a[0], a[1], a[5]));
        let same = Pose::exp(&Vector6::new(a[0], a[1], 0.0, 0.0, 0.0, a[5]));
        let position = Vector3::new(flat.position[0], flat.position[1], 0.0);
        assert!((same.position - position).norm() < 1e-13);
    }
}

#[test]
fn products_and_vectors_agree_with_matrices() {
    let mut rng = Rng(7);
    for _ in 0..1_000 {
        let [a, b] = [(); 2].map(|()| Pose::exp(&step::<6>(&mut rng, 3)));
        let point = rng.vector::<3>(3.0);
        assert!((a.rotation.matrix() * point - a.rotation.act(&point)).norm() < 1e-14);
        let product = a.rotation.matrix() * b.rotation.matrix();
        assert!(((a.rotation * b.rotation).matrix() - product).norm() < 1e-14);
        assert!(((a * b).act(&point) - a.act(&b.act(&point))).norm() < 1e-13);
        assert!((a.inverse().act(&a.act(&point)) - point).norm() < 1e-13);
        // nalgebra means the same.
        let (x, y) = (Isometry3::from(a), Isometry3::from(b));
        let theirs: Pose<f64> = (x * y).into();
        assert!(theirs.minus(&(a * b)).norm() < 1e-13);
        // A step along the axes of the body, and the same one along those of the world.
        let small = step::<6>(&mut rng, 3) * 0.1;
        let same = Pose::exp(&(a.adjoint() * small)) * a;
        assert!(same.minus(&a.plus(&small)).norm() < 1e-12);

        let c = PlanarPose::exp(&step::<3>(&mut rng, 1));
        let point = Vector2::new(point[0], point[1]);
        assert!((c.inverse().act(&c.act(&point)) - point).norm() < 1e-13);
    }
}

#[test]
fn it_takes_the_short_way() {
    let turn = |degrees: f64| Rotation::exp(&(Vector3::z() * degrees.to_radians()));
    let step = turn(170.0).minus(&turn(-170.0));
    assert!((step[2].to_degrees() + 20.0).abs() < 1e-9, "{step}");
    // Two full turns are none.
    let mut sum = Rotation::identity();
    for _ in 0..8 {
        sum = sum * turn(90.0);
    }
    assert!(sum.log().norm() < 1e-14);
}

#[test]
fn small_steps_stay_exact_far_away() {
    // 20 km from the middle of the world, `f32` has steps of 2 mm. The difference between two such places is exact.
    let turned = Heading::exp(0.7_f32);
    let (a, b) = (
        Vector2::new(20_000.0, -15_000.0),
        Vector2::new(20_000.01, -15_000.02_f32),
    );
    let step = PlanarPose::new(b, turned).minus(&PlanarPose::new(a, turned));
    let known = (b - a).cast::<f64>();
    assert!((f64::from(step.xy().norm()) - known.norm()).abs() < 1e-7);

    let (a, b) = (a.push(100.0), b.push(100.0));
    let turned = Rotation::exp(&Vector3::new(0.7_f32, 0.4, -1.0));
    let step = Pose::new(b, turned).minus(&Pose::new(a, turned));
    assert!((f64::from(step.fixed_rows::<3>(0).norm()) - known.norm()).abs() < 1e-7);
}

#[test]
fn rounding_does_not_add_up() {
    let mut rng = Rng(8);
    let mut x = Rotation::<f32>::identity();
    for _ in 0..1_000_000 {
        x = x * Rotation::exp(&rng.vector::<3>(0.01).cast());
    }
    let (w, v) = x.quaternion();
    assert!((w * w + v.norm_squared() - 1.0).abs() < 5e-7);
}

#[test]
fn between_two_directions_is_the_shortest_turn() {
    let mut rng = Rng(9);
    for i in 0..5_000 {
        let from = rng.vector::<3>(10_f64.powi(i % 9 - 4));
        let to = match i % 4 {
            0 => -from * 2.0,
            1 => -from + rng.vector::<3>(from.norm() * 1e-5),
            _ => rng.vector::<3>(3.0),
        };
        let turn = Rotation::between(&from, &to).unwrap();
        let there = turn.act(&from.normalize());
        assert!((there - to.normalize()).norm() < 1e-10, "{i} {there}");
        // Kahan's formula, which is exact for all angles.
        let (a, b) = (from.normalize(), to.normalize());
        let angle = 2.0 * (a - b).norm().atan2((a + b).norm());
        let off = turn.log().norm() - angle;
        assert!(off.abs() < 1e-9, "{i} {off}");
    }
    let x = Vector3::<f64>::x();
    // A single wrong number must not hide behind the others.
    let one = |i: usize, number: f64| {
        let mut v = Vector3::new(1.0, 2.0, 3.0);
        v[i] = number;
        v
    };
    let bad = (0..3).flat_map(|i| [one(i, f64::NAN), one(i, f64::INFINITY)]);
    for bad in bad.chain([Vector3::zeros()]) {
        assert_eq!(Rotation::between(&x, &bad), None);
        assert_eq!(Rotation::between(&bad, &x), None);
    }
    let up = Rotation::between(&Vector3::z(), &Vector3::<f64>::z()).unwrap();
    assert_eq!(up.log(), Vector3::zeros());
}

/// This is how filters and controllers notice nonsense.
#[test]
fn nonsense_stays_nonsense() {
    for bad in [f64::NAN, f64::INFINITY] {
        for i in 0..6 {
            let mut step = Vector6::repeat(0.1);
            step[i] = bad;
            let pose = Pose::identity().plus(&step);
            let seen = pose.minus(&Pose::identity());
            assert!(seen.iter().any(|x| !x.is_finite()), "{i} {seen}");
        }
    }
}
