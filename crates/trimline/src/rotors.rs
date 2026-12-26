//! Rotors: what they do to a body, and what each of them should do.
//!
//! ```
//! use trimline::{nalgebra::Vector3, rotors::{Mixer, Rotors}};
//!
//! // A drone with four propellers in an X, 0.12 m from the middle, of 0 to 6 N each. Its first one is at the front left.
//! let rotors = Rotors::<f32, 4>::ring(0.12, 45_f32.to_radians(), 0.015, [0.0, 6.0]);
//! let mixer = Mixer::new(&rotors);
//!
//! // Carry 1 kg and roll to the right.
//! let mixed = mixer.mix(9.81, &Vector3::new(0.1, 0.0, 0.0)).ok_or("numbers that make no sense")?;
//! let (front_left, front_right) = (mixed.thrusts[0], mixed.thrusts[3]);
//! assert!(front_left > front_right);
//!
//! // Both agree.
//! let push = rotors.wrench(&mixed.thrusts);
//! assert!((push.force.z - 9.81).abs() < 1e-3 && (push.torque.x - 0.1).abs() < 1e-4);
//! # Ok::<(), &str>(())
//! ```
//!
//! All axes are those of the body, around its center of mass: x forward, y to the left and z up.
//!
//! # What does not work
//!
//! Air is complicated. In here, a rotor pushes along its axis with the square of its speed, whatever the air around it does. In truth, it loses up to a third of that in
//! fast flight or when it sinks into its own wake, and gains some close to the ground. A controller has to make up for that, and does.

use core::f64::consts::TAU;

use nalgebra::{ComplexField, SMatrix, SVector, Vector3, Vector4};
use num_traits::float::FloatCore;
use skeg::{
    allocate::{Allocator, Shared},
    optimize::Number,
    real::{Real, all_finite, real},
};

use crate::{Scalar, body::Wrench, series::cross};

/// A rotor on a body.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Rotor<T> {
    /// Where it is, from the center of mass, in m.
    pub position: Vector3<T>,
    /// Where it pushes to. Of length 1.
    pub axis: Vector3<T>,
    /// How much it turns the body around its axis for each N that it pushes, in m. For small propellers, that is about 0.01 to 0.02.
    ///
    /// The air holds a rotor back, and that turns the body the other way. So this is above 0 for a rotor that turns clockwise, seen from where it pushes to.
    pub twist: T,
}

/// All `M` rotors of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotors<T, const M: usize> {
    rotors: [Rotor<T>; M],
    limits: [T; 2],
}

impl<T: Real, const M: usize> Rotors<T, M> {
    /// Any rotors. `limits` are the least and the most thrust of each one, in N. The least one is above 0 for most motors, because they must not stop in flight.
    ///
    /// # Panics
    ///
    /// If something is not finite, if an axis does not have a length of 1, or if the least thrust is not below the most.
    #[must_use]
    pub fn new(rotors: [Rotor<T>; M], limits: [T; 2]) -> Self {
        for rotor in &rotors {
            assert!(
                all_finite(&rotor.position) && FloatCore::is_finite(rotor.twist),
                "a rotor needs finite numbers"
            );
            let length = rotor.axis.norm_squared();
            assert!(
                ComplexField::abs(length - T::one()) < real(1e-3),
                "the axis of a rotor must have a length of 1"
            );
        }
        assert!(
            limits.iter().all(|limit| FloatCore::is_finite(*limit)) && limits[0] < limits[1],
            "the least thrust must be below the most"
        );
        Self { rotors, limits }
    }

    /// Rotors that push up, evenly around the middle, as on most drones.
    ///
    /// `radius` is how far they are from the middle, in m. The first one is at the angle `first`, in rad from the front to the left, and the others follow counterclockwise, seen from above.
    /// Every other one turns the other way. The first one has this `twist`, see [`Rotor::twist`].
    ///
    /// # Panics
    ///
    /// As [`new`](Self::new).
    #[must_use]
    pub fn ring(radius: T, first: T, twist: T, limits: [T; 2]) -> Self {
        let rotors = core::array::from_fn(|i| {
            let angle = first + real::<T>(TAU * i as f64 / M as f64);
            let (sin, cos) = ComplexField::sin_cos(angle);
            Rotor {
                position: Vector3::new(radius * cos, radius * sin, T::zero()),
                axis: Vector3::z(),
                twist: if i % 2 == 0 { twist } else { -twist },
            }
        });
        Self::new(rotors, limits)
    }

    /// The least and the most thrust of each one, in N.
    #[must_use]
    pub const fn limits(&self) -> [T; 2] {
        self.limits
    }

    /// What they do together. `thrusts` are in N. This works with any [`Number`], for planners.
    #[must_use]
    pub fn wrench<N: Number<T>>(&self, thrusts: &SVector<N, M>) -> Wrench<N> {
        let mut all = Wrench::none();
        for (rotor, thrust) in self.rotors.iter().zip(thrusts) {
            let [force, torque] = rotor.effect();
            for i in 0..3 {
                all.force[i] += *thrust * force[i];
                all.torque[i] += *thrust * torque[i];
            }
        }
        all
    }
}

impl<T: Scalar> Rotor<T> {
    /// The force and the torque for each N.
    fn effect(&self) -> [Vector3<T>; 2] {
        let lever = cross(&self.position, &self.axis);
        let torque = Vector3::from_fn(|i, _| lever[i] + self.axis[i] * self.twist);
        [self.axis, torque]
    }
}

/// What each rotor should do. See [`Mixer::mix`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mixed<T, const M: usize> {
    /// The thrust of each rotor, in N. Always within the limits.
    pub thrusts: SVector<T, M>,
    /// The thrust of all of them along z, in N.
    pub thrust: T,
    /// The torque that comes out, in N m. It is what was wanted, unless that is too much.
    pub torque: Vector3<T>,
}

/// Finds out how much each rotor should push, for a thrust along z and a torque.
///
/// If the rotors cannot do all of it, they first give up the turn around z, then thrust, and roll and pitch last. For a drone, that is the difference between
/// looking the wrong way, sinking and falling over. [`Allocator`] of Skeg does the work.
///
/// It does not care about forces along x and y, which rotors that lean would add.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mixer<T, const M: usize> {
    allocator: Allocator<T, 4, M>,
    low: SVector<T, M>,
    high: SVector<T, M>,
}

/// How much more the others count than the turn around z, compared to what the rotors can do at most: thrust, and roll and pitch.
const THRUST: f64 = 5.0;
const LEAN: f64 = 30.0;

impl<T: Real, const M: usize> Mixer<T, M> {
    /// For these rotors.
    #[must_use]
    pub fn new(rotors: &Rotors<T, M>) -> Self {
        let effect = SMatrix::<T, 4, M>::from_fn(|i, j| {
            let [force, torque] = rotors.rotors[j].effect();
            if i == 0 { force.z } else { torque[i - 1] }
        });
        let [least, most] = rotors.limits;
        // How much of each they can do at most.
        let reach = Vector4::from_fn(|i, _| effect.row(i).abs().sum() * most);
        let important = Vector4::new(THRUST, LEAN, LEAN, 1.0).map(real::<T>);
        let weights = important.zip_map(&reach, |important, reach| {
            // What they cannot do at all does not matter.
            if reach > T::zero() {
                important / reach
            } else {
                T::one()
            }
        });
        let (low, high) = (SVector::repeat(least), SVector::repeat(most));
        Self {
            allocator: Allocator::new(effect, low, high).with_weights(weights),
            low,
            high,
        }
    }

    /// Goes on without one of the rotors, because it is broken.
    ///
    /// With eight rotors, a drone flies on as if nothing had happened, as long as there is enough thrust. With six that alternate, it keeps its height and its balance, but may start to
    /// spin. With four, it falls over, unless you let it spin on purpose, which needs another kind of control.
    ///
    /// # Panics
    ///
    /// If `rotor` is not below `M`.
    #[must_use]
    pub fn without(mut self, rotor: usize) -> Self {
        self.low[rotor] = T::zero();
        self.high[rotor] = T::zero();
        self.allocator = self.allocator.with_limits(self.low, self.high);
        self
    }

    /// The thrusts for a `thrust` along z in N and a `torque` in N m. `None` if they are not finite.
    #[must_use]
    pub fn mix(&self, thrust: T, torque: &Vector3<T>) -> Option<Mixed<T, M>> {
        let demand = Vector4::new(thrust, torque.x, torque.y, torque.z);
        let Shared {
            commands, reached, ..
        } = self.allocator.share(&demand)?;
        Some(Mixed {
            thrusts: commands,
            thrust: reached[0],
            torque: reached.fixed_rows::<3>(1).into_owned(),
        })
    }
}

/// A motor with a propeller: how its speed and its thrust belong together, and how quickly it reacts.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Propeller<T> {
    /// The thrust for the square of the speed, in N/(rad/s)². A propeller of 5 inches has about 1.5e-6.
    pub lift: T,
    /// How long it takes until 63 % of a change of the speed are done, in s. Usually 0.02 to 0.05.
    pub lag: T,
}

impl<T: Real> Propeller<T> {
    /// The thrust in N at a speed in rad/s.
    #[must_use]
    pub fn thrust(&self, speed: T) -> T {
        self.lift * speed * speed
    }

    /// The speed in rad/s for a thrust in N. 0 for less than nothing.
    #[must_use]
    pub fn speed(&self, thrust: T) -> T {
        ComplexField::sqrt(FloatCore::max(thrust, T::zero()) / self.lift)
    }

    /// The speed after `seconds`, if the motor should go from `speed` to `wanted`. Exact for any time.
    #[must_use]
    pub fn follow(&self, speed: T, wanted: T, seconds: T) -> T {
        wanted + (speed - wanted) * ComplexField::exp(-seconds / self.lag)
    }
}

/// How the air holds back a body with rotors.
///
/// Rotors that turn push against wind from the side, in proportion to its speed. For drones up to about 15 m/s, that is most of the resistance. (It is called rotor drag or
/// blade flapping, as in M. Faessler et al., "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag", 2018. The shape of the body adds something with the
/// square of the speed, which is not in here.)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Drag<T> {
    /// Along x and y of the body, in N for each m/s. For a small drone, that is about 0.2 to 0.5 times its mass in kg.
    pub across: T,
    /// Along z, in N for each m/s. Often close to 0.
    pub along: T,
}

impl<T: Real> Drag<T> {
    /// The force in N, for a body that moves with this velocity through the air, in m/s. Both are along the axes of the **body**.
    ///
    /// If there is wind, subtract it from the velocity over the ground first.
    #[must_use]
    pub fn force<N: Number<T>>(&self, velocity: &Vector3<N>) -> Vector3<N> {
        Vector3::new(
            -velocity[0] * self.across,
            -velocity[1] * self.across,
            -velocity[2] * self.along,
        )
    }
}
