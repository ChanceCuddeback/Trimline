//! The same as another library computes, in another way, by somebody else.

mod common;

use common::Rng;
use helicoid::{LieGroup, SE3, SO3, SO3Tangent, Twist};
use helicoid_linalg::Vector;
use skeg::optimize::Slope;
use trimline::{
    Pose, Rotation,
    nalgebra::{Matrix6, Vector3, Vector6},
};

fn theirs(turn: &Vector3<f64>) -> SO3Tangent<f64> {
    SO3Tangent {
        phi: Vector([turn[0], turn[1], turn[2]]),
    }
}

#[test]
fn rotations_agree_with_helicoid() {
    let mut rng = Rng(11);
    for _ in 0..20_000 {
        let angle = rng.angle();
        let turn = rng.vector::<3>(angle);
        let (ours, other) = (Rotation::exp(&turn), SO3::exp(&theirs(&turn)));
        let (w, v) = ours.quaternion();
        let q = other.quat();
        let off = [w - q.w, v[0] - q.x, v[1] - q.y, v[2] - q.z];
        assert!(off.iter().all(|x| x.abs() < 4e-16), "{turn} {off:?}");
        let log = other.log().phi.0;
        assert!((ours.log() - Vector3::from(log)).norm() < 2e-15);
        let (jacobian, inverse) = (SO3::jr(&theirs(&turn)), SO3::jr_inv(&theirs(&turn)));
        for (r, c) in (0..9).map(|i| (i / 3, i % 3)) {
            let ours = Rotation::right_jacobian(&turn)[(r, c)];
            assert!((ours - jacobian.get(r, c)).abs() < 1e-15);
            let ours = Rotation::right_jacobian_inverse(&turn)[(r, c)];
            assert!((ours - inverse.get(r, c)).abs() < 2e-15);
        }
    }
}

#[test]
fn poses_agree_with_helicoid() {
    let mut rng = Rng(12);
    for _ in 0..20_000 {
        let (movement, angle) = (rng.vector::<3>(2.0), rng.angle());
        let turn = rng.vector::<3>(angle);
        let step = Vector6::from_fn(|i, _| if i < 3 { movement[i] } else { turn[i - 3] });
        let twist = Twist::from_translation_first(step.into());
        let (ours, other) = (Pose::exp(&step), SE3::exp(&twist));
        let position = Vector3::from(other.translation().0);
        assert!((ours.position - position).norm() < 3e-15, "{step}");
        let log = Vector6::from(other.log().to_translation_first());
        assert!((ours.log() - log).norm() < 2e-14, "{step}");

        let dense = |jacobian: <SE3<f64> as LieGroup>::Jac| {
            let columns: [_; 6] = core::array::from_fn(|c| {
                let mut unit = [0.0; 6];
                unit[c] = 1.0;
                let column = helicoid::Jac::apply(&jacobian, &Twist::from_translation_first(unit));
                Vector6::from(column.to_translation_first())
            });
            Matrix6::from_columns(&columns)
        };
        let off = Pose::right_jacobian(&step) - dense(SE3::jr(&twist));
        assert!(off.amax() < 5e-15, "{step}{off}");
        let off = Pose::right_jacobian_inverse(&step) - dense(SE3::jr_inv(&twist));
        assert!(off.amax() < 2e-14, "{step}{off}");
        let off = ours.adjoint() - dense(other.adjoint());
        assert!(off.amax() < 5e-15, "{step}{off}");
    }
}

/// A planner takes slopes through its models. They have to agree with the Jacobians.
#[test]
fn slopes_go_through() {
    let mut rng = Rng(13);
    for _ in 0..500 {
        let angle = rng.angle();
        let (movement, turn) = (rng.vector::<3>(1.0), rng.vector::<3>(angle));
        let step = Vector6::from_fn(|i, _| if i < 3 { movement[i] } else { turn[i - 3] });
        // exp(step)⁻¹ exp(step + change), with the slopes of the change.
        let varying = Vector6::from_fn(|i, _| Slope::<f64, 6> {
            value: step[i],
            slopes: core::array::from_fn(|k| f64::from(u8::from(i == k))),
        });
        let fixed = Pose::exp(&step.map(Slope::from)).inverse();
        let out = (fixed * Pose::exp(&varying)).log();
        let seen = Matrix6::from_fn(|r, c| out[r].slopes[c]);
        let off = seen - Pose::right_jacobian(&step);
        assert!(off.amax() < 1e-9, "{step}{off}");
    }
}

/// How much worse an `f32` is than an `f64`.
#[test]
fn single_precision_is_as_good_as_it_can_be() {
    let mut rng = Rng(14);
    for _ in 0..20_000 {
        let (movement, angle) = (rng.vector::<3>(1.0), rng.angle());
        let turn = rng.vector::<3>(angle);
        let step: Vector6<f32> =
            Vector6::from_fn(|i, _| if i < 3 { movement[i] } else { turn[i - 3] }).cast();
        let exact: Vector6<f64> = step.cast();
        let (a, b) = (Pose::exp(&step), Pose::exp(&exact));
        assert!(
            (a.position.cast::<f64>() - b.position).norm() < 6e-7,
            "{step}"
        );
        assert!((a.rotation.matrix().cast::<f64>() - b.rotation.matrix()).amax() < 6e-7);
        let off = Pose::right_jacobian(&step).cast::<f64>() - Pose::right_jacobian(&exact);
        assert!(off.amax() < 1.5e-6, "{step}{off}");
        let off = Pose::right_jacobian_inverse(&step).cast::<f64>()
            - Pose::right_jacobian_inverse(&exact);
        assert!(off.amax() < 3e-6, "{step}{off}");
        let (w, v) = a.rotation.quaternion();
        let half = 2.0 * v.cast::<f64>().norm().atan2(f64::from(w));
        assert!(
            (f64::from(a.rotation.log().norm()) - half).abs() < 6e-7,
            "{step}"
        );
    }
}
