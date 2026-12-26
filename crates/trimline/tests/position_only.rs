//! A filter that sees only where something is must not believe that this tells how it is turned.

mod common;

use common::Rng;
use skeg::{
    Controller, Elapsed,
    kalman::{Correction, Estimate, Kalman, Motion, Offset, Prediction, SensorModel, Step},
};
use trimline::{
    Heading, Pair, Pose, Rotation,
    body::BodyState,
    nalgebra::{Matrix2, Matrix3, SMatrix, Vector2, Vector3},
};

/// Where a rover is, and where it looks.
type Rover = Pair<Vector2<f64>, 2, Heading<f64>, 1>;

/// What the wheels measured in one second: how far ahead, and how far it turned.
struct Wheels {
    ahead: f64,
    turn: f64,
}

/// In m and rad after one second.
const SLIP: f64 = 0.02;

impl Motion<f64, 3, Rover> for Wheels {
    fn step(&self, state: &Rover, seconds: f64) -> Step<f64, 3, Rover> {
        let moved = state.1.act(&Vector2::new(self.ahead * seconds, 0.0));
        let mut transition = Matrix3::identity();
        // A turn to the left moves the end to the left.
        transition[(0, 2)] = -moved.y;
        transition[(1, 2)] = moved.x;
        Step {
            state: Pair(state.0 + moved, state.1 * Heading::exp(self.turn * seconds)),
            transition,
            noise: Matrix3::identity() * (SLIP * SLIP * seconds),
        }
    }
}

/// A satellite receiver, which is off by so many m on each axis.
struct Receiver(f64);

impl SensorModel<f64, 3, Rover> for Receiver {
    type Value = Vector2<f64>;
    type Shared = Offset<f64, 3>;

    fn update(
        &self,
        value: &Vector2<f64>,
        prediction: Prediction<'_, f64, 3, Rover>,
        shared: &mut Offset<f64, 3>,
    ) -> Correction<f64, 3, Rover> {
        let residual = value - prediction.state().0;
        let noise = Matrix2::identity() * (self.0 * self.0);
        prediction.correct(residual, SMatrix::<f64, 2, 3>::identity(), noise, shared)
    }
}

#[test]
fn a_rover_learns_its_heading_only_from_driving() {
    let start = 30_f64.to_radians();
    let (mut standing, mut driving) = (0.0, 0.0);
    for seed in 1..=200 {
        let mut rng = Rng(seed * 7919);
        let mut truth: Rover = Pair(Vector2::zeros(), Heading::exp(0.4));
        let mut wrong = |sigma: f64| Vector2::from_fn(|_, _| rng.normal() * sigma);
        let guess = Pair(truth.0 + wrong(5.0), truth.1 * Heading::exp(wrong(start).x));
        let mut covariance = Matrix3::identity() * 25.0;
        covariance[(2, 2)] = start * start;
        let still = Wheels {
            ahead: 0.0,
            turn: 0.0,
        };
        let mut filter = Kalman::new(still, Receiver(1.0), Estimate::new(guess, covariance));
        let off = |estimate: &Estimate<f64, 3, Rover>, truth: &Rover| {
            let angle: f64 = (truth.1.inverse() * estimate.mean.1).log();
            angle * angle / estimate.covariance[(2, 2)]
        };

        // It stands there and gets positions.
        for _ in 0..20 {
            let fused = filter.step(&(truth.0 + wrong(1.0)), Elapsed::seconds(1.0));
            let estimate = fused.unwrap().estimate;
            assert!(estimate.covariance[(2, 2)] >= start * start);
            standing += off(&estimate, &truth) / (20.0 * 200.0);
        }
        // Then it drives a bend, a bit differently than its wheels say.
        for second in 1..=60 {
            let wheels = Wheels {
                ahead: 1.0,
                turn: 0.05,
            };
            truth = wheels.step(&truth, 1.0).state;
            let slip = wrong(SLIP);
            truth.0 += wrong(SLIP);
            truth.1 = truth.1 * Heading::exp(slip.x);
            *filter.motion_mut() = wheels;
            let fused = filter.step(&(truth.0 + wrong(1.0)), Elapsed::seconds(1.0));
            let estimate = fused.unwrap().estimate;
            if second > 30 {
                assert!(estimate.covariance[(2, 2)].sqrt().to_degrees() < 8.0);
                driving += off(&estimate, &truth) / (30.0 * 200.0);
            }
        }
    }
    // 1 is honest.
    assert!((0.8..1.25).contains(&standing), "{standing}");
    assert!((0.7..1.4).contains(&driving), "{driving}");
}

/// Something that floats in space, without any force.
struct Floats;

impl Motion<f64, 12, BodyState<f64>> for Floats {
    fn step(&self, state: &BodyState<f64>, seconds: f64) -> Step<f64, 12, BodyState<f64>> {
        let mut transition = SMatrix::<f64, 12, 12>::identity();
        for i in 0..3 {
            transition[(i, i + 6)] = seconds;
        }
        let mut next = *state;
        next.pose.position += state.velocity * seconds;
        Step {
            state: next,
            transition,
            noise: SMatrix::zeros(),
        }
    }
}

impl SensorModel<f64, 12, BodyState<f64>> for Receiver {
    type Value = Vector3<f64>;
    type Shared = Offset<f64, 12>;

    fn update(
        &self,
        value: &Vector3<f64>,
        prediction: Prediction<'_, f64, 12, BodyState<f64>>,
        shared: &mut Offset<f64, 12>,
    ) -> Correction<f64, 12, BodyState<f64>> {
        let residual = value - prediction.state().pose.position;
        let noise = Matrix3::identity() * (self.0 * self.0);
        prediction.correct(residual, SMatrix::<f64, 3, 12>::identity(), noise, shared)
    }
}

#[test]
fn positions_do_not_tell_how_a_floating_body_is_turned() {
    let mut rng = Rng(5);
    let turned = Rotation::exp(&Vector3::new(0.3, -0.5, 1.0));
    let mut guess = BodyState::at_rest(Pose::new(Vector3::new(4.0, -3.0, 5.0), turned));
    guess.velocity = Vector3::new(0.5, 0.0, 0.0);
    let start = SMatrix::<f64, 12, 12>::from_diagonal_element(0.3);
    let mut covariance = start;
    for i in 0..3 {
        covariance[(i, i)] = 25.0;
    }
    let mut filter = Kalman::new(Floats, Receiver(1.0), Estimate::new(guess, covariance));
    let mut last = None;
    for _ in 0..100 {
        let seen = Vector3::from_fn(|_, _| rng.normal());
        last = filter.step(&seen, Elapsed::seconds(1.0));
    }
    let known = last.unwrap().estimate;
    // It knows where it is, and nothing more about how it is turned than before.
    assert!(known.mean.pose.position.norm() < 1.0 && known.covariance[(0, 0)] < 0.1);
    assert!((known.mean.pose.rotation.inverse() * turned).log().norm() < 1e-12);
    let turn = known.covariance.fixed_view::<3, 3>(3, 3).into_owned();
    assert!((turn - Matrix3::identity() * 0.3).amax() < 1e-12, "{turn}");
}
