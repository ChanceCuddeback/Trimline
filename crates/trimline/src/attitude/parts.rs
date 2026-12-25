use nalgebra::{Matrix3, Matrix6, SMatrix, Vector3};
use skeg::{
    kalman::{Correction, Motion, Offset, Prediction, SensorModel, Step},
    real::{Real, real},
};

use crate::{Pair, Rotation, series::cross_matrix};

/// How something is turned, and what its gyroscope reads when it does not turn, in rad/s.
///
/// A step of it is a turn about the axes of the body in rad, and then the change of the second one.
pub type Drifting<T> = Pair<Rotation<T>, 3, Vector3<T>, 3>;

/// Turns by what a gyroscope reads, as the [`Motion`] of a filter of your own.
///
/// Before each step of the filter, set the `rate` to the average since the last one.
///
/// ```
/// use skeg::{Controller, Elapsed, kalman::{Estimate, Kalman}};
/// use trimline::{Pair, Rotation, attitude::{Direction, Drifting, Gyroscope}};
/// use trimline::nalgebra::{Matrix6, Vector3};
///
/// // A satellite that sees the sun, whose direction is known.
/// let gyroscope = Gyroscope { rate: Vector3::zeros(), noise: 1e-3, drift: 1e-5 };
/// let sun = Direction { known: Vector3::x(), sigma: 0.01 };
/// let start: Drifting<f32> = Pair(Rotation::identity(), Vector3::zeros());
/// let mut filter = Kalman::new(gyroscope, sun, Estimate::new(start, Matrix6::identity() * 0.1));
///
/// filter.motion_mut().rate = Vector3::new(0.0, 0.0, 0.2);
/// let seen = Vector3::new(0.98, -0.2, 0.0);
/// let fused = filter.step(&seen, Elapsed::seconds(1.0)).expect("a valid time");
/// let turned = fused.estimate.mean.0.log();
/// assert!((turned.z - 0.2).abs() < 0.01);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gyroscope<T> {
    /// What it reads, in rad/s, along the axes of the body.
    pub rate: Vector3<T>,
    /// How much it scatters, in rad/s/√Hz. After a second, the angle is off by about this many radians.
    pub noise: T,
    /// How fast its offset wanders, in rad/s²/√Hz. After a second, it has changed by about this many
    /// rad/s.
    pub drift: T,
}

impl<T: Real> Motion<T, 6, Drifting<T>> for Gyroscope<T> {
    fn step(&self, state: &Drifting<T>, dt: T) -> Step<T, 6, Drifting<T>> {
        let half = real::<T>(0.5);
        let angle = (self.rate - state.1) * dt;
        let turn = Rotation::exp(&angle);

        let mut transition = Matrix6::identity();
        transition
            .fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&turn.inverse().matrix());
        transition
            .fixed_view_mut::<3, 3>(0, 3)
            .copy_from(&(Rotation::right_jacobian(&angle) * -dt));

        // The noise of an angle that is the sum of a noisy rate with a wandering offset. It is exact if the
        // turn during the step is small.
        let (noise, drift) = (self.noise * self.noise, self.drift * self.drift);
        let angles = noise * dt + drift * dt * dt * dt * real::<T>(1.0 / 3.0);
        let both = -drift * dt * dt * half;
        let mut spread = Matrix6::zeros();
        for i in 0..3 {
            spread[(i, i)] = angles;
            spread[(i, i + 3)] = both;
            spread[(i + 3, i)] = both;
            spread[(i + 3, i + 3)] = drift * dt;
        }
        Step {
            state: Pair(state.0 * turn, state.1),
            transition,
            noise: spread,
        }
    }
}

/// A sensor that sees a direction which is known in the world, such as up, north, the sun or a star. For filters of
/// your own.
///
/// Its values are that direction as the body sees it. Their length should be 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Direction<T> {
    /// The same direction, as the world sees it. Its length is 1.
    pub known: Vector3<T>,
    /// How far each number of a value usually is off. For a direction, that is the same as an angle in rad.
    pub sigma: T,
}

impl<T: Real> SensorModel<T, 6, Drifting<T>> for Direction<T> {
    type Value = Vector3<T>;
    type Shared = Offset<T, 6>;

    fn update(
        &self,
        value: &Vector3<T>,
        prediction: Prediction<'_, T, 6, Drifting<T>>,
        shared: &mut Offset<T, 6>,
    ) -> Correction<T, 6, Drifting<T>> {
        let expected = prediction.state().0.inverse().act(&self.known);
        let mut jacobian = SMatrix::<T, 3, 6>::zeros();
        jacobian
            .fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&cross_matrix(&expected));
        let noise = Matrix3::identity() * (self.sigma * self.sigma);
        prediction.correct(value - expected, jacobian, noise, shared)
    }
}
