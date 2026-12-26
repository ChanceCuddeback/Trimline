use nalgebra::Vector3;
use skeg::real::{Real, real};

use crate::{Rotation, imu::Imu};

/// How something has turned, and what has pushed it, over a short time.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
pub struct Increment<T> {
    /// The whole turn: from the axes of the body at the end to those at the start.
    pub turned: Rotation<T>,
    /// The sum of all accelerations that the accelerometer felt, in m/s, along the axes that the body had at the **start**.
    pub push: Vector3<T>,
    /// How long that took, in seconds.
    pub seconds: T,
}

/// Adds up the readings of a motion sensor, while it turns.
///
/// That is not a plain sum, because the axes turn in between:
///
/// - **Coning.** If the axis of the turn moves around, as when something wobbles, the body turns although each axis goes back and forth evenly. A plain sum
///   misses that, and it looks like an offset of the gyroscope.
/// - **Sculling.** If something rocks and is pushed in the same rhythm, as an arm with a motor at its end, it speeds up although the accelerometer reads 0 on average.
///
/// Both come from vibration, and drones have plenty of it. So add every reading that the sensor has, such as 1000 per second, and
/// [`take`](Self::take) the sum less often. A slow filter then loses nothing.
///
/// ```
/// use trimline::{imu::Imu, navigation::Integrator, nalgebra::Vector3};
///
/// let mut sum = Integrator::new();
/// for _ in 0..20 {
///     sum.add(&Imu { gyro: Vector3::new(0.0, 0.0, 1.0_f32), accel: Vector3::new(0.0, 0.0, 9.81) }, 0.001);
/// }
/// let all = sum.take();
/// assert!((all.turned.log()[2] - 0.02).abs() < 1e-6 && (all.push.z - 0.1962).abs() < 1e-6);
/// ```
///
/// Each reading has to be the average since the last one. Most chips give something close to that if their low-pass filter fits their rate. What is faster than half
/// of that rate cannot be seen, and nothing in here can bring it back.
///
/// # How well it works
///
/// With 1000 readings per second, something that wobbles by 2° and 40 times per second seems to turn by 9° per second if you add up what the gyroscope reads over whole rounds. With this, 0.001° per second
/// of that are left.
///
/// It multiplies small [`Rotation`]s, and corrects each with how the axis has moved since the reading before. The usual way is to add up turn vectors with cross products, as
/// Savage described in 1998. That saves a few hundred instructions per reading, but in this example, it leaves 0.3° per second.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: Real + serde::Deserialize<'de>"
    ))
)]
#[doc(alias = "preintegration")]
pub struct Integrator<T> {
    sum: Increment<T>,
    /// The turn and the push of the last reading, and its seconds.
    last: Option<(Vector3<T>, Vector3<T>, T)>,
}

impl<T: Real> Default for Integrator<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Real> Integrator<T> {
    /// Nothing so far.
    #[must_use]
    pub fn new() -> Self {
        Self {
            sum: Increment {
                turned: Rotation::identity(),
                push: Vector3::zeros(),
                seconds: T::zero(),
            },
            last: None,
        }
    }

    /// Adds a reading that is the average over the last `seconds`. Nothing happens if these are 0.
    pub fn add(&mut self, reading: &Imu<T>, seconds: T) {
        if seconds <= T::zero() {
            return;
        }
        let (turn, push) = (reading.gyro * seconds, reading.accel * seconds);
        let mut coning = Vector3::zeros();
        // As if the turn stayed the same during this reading.
        let mut sculling = turn.cross(&push) * real::<T>(0.5);
        if let Some((turn_before, push_before, seconds_before)) = self.last {
            // How both change from one reading to the next also tells how they change within one.
            let part = seconds / (seconds + seconds_before) * real::<T>(1.0 / 6.0);
            let scale = seconds / seconds_before;
            let (turn_before, push_before) = (turn_before * scale, push_before * scale);
            coning = turn_before.cross(&turn) * part;
            sculling += (turn_before.cross(&push) + push_before.cross(&turn)) * part;
        }
        let sum = &mut self.sum;
        sum.push += sum.turned.act(&(push + sculling));
        sum.turned = sum.turned * Rotation::exp(&(turn + coning));
        sum.seconds += seconds;
        self.last = Some((turn, push, seconds));
    }

    /// The sum so far.
    #[must_use]
    pub const fn sum(&self) -> &Increment<T> {
        &self.sum
    }

    /// The sum so far, and starts again from 0.
    pub fn take(&mut self) -> Increment<T> {
        // The next reading still wants to know how the axis moves.
        let next = Self {
            last: self.last,
            ..Self::new()
        };
        core::mem::replace(self, next).sum
    }
}
