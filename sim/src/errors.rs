use trimline::{
    Rotation,
    imu::{GRAVITY, Imu},
    nalgebra::{Matrix3, Vector3},
};

/// What is wrong with a sensor that measures three numbers along its axes. The default is a perfect one.
///
/// All numbers are in the unit of the sensor, such as rad/s or m/s².
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Errors {
    /// How much it scatters, in units/√Hz. Averaged over a second, it is off by about this much. Datasheets call it noise
    /// density.
    pub noise: f64,
    /// What it reads if there is nothing.
    pub offset: Vector3<f64>,
    /// How fast the offset wanders, in units/s/√Hz. After a second, it has changed by about this much.
    pub drift: f64,
    /// Scales that are off, and axes that are not at right angles. It is multiplied with the true value.
    pub matrix: Matrix3<f64>,
    /// The largest number it can read. Beyond that it stays there.
    pub limit: f64,
    /// The step between two numbers that it can tell apart.
    pub resolution: f64,
}

impl Default for Errors {
    fn default() -> Self {
        Self {
            noise: 0.0,
            offset: Vector3::zeros(),
            drift: 0.0,
            matrix: Matrix3::identity(),
            limit: f64::INFINITY,
            resolution: 0.0,
        }
    }
}

/// What is wrong with a motion sensor. The default is a perfect one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuErrors {
    /// In rad/s.
    pub gyro: Errors,
    /// In m/s².
    pub accel: Errors,
}

impl ImuErrors {
    /// Like the cheap ones in phones and toys: a gyroscope up to 2000 °/s that is off by about 1 °/s, and an accelerometer
    /// up to 8 g that is off by about 0.3 m/s² and 1 %. `seed` chooses a particular one.
    pub fn cheap(seed: u64) -> Self {
        let mut random = Random::new(seed);
        let mut off = |sigma: f64| random.vector() * sigma;
        let scale = off(0.01);
        Self {
            gyro: Errors {
                noise: 1.5e-4,
                offset: off(1_f64.to_radians()),
                drift: 2e-5,
                matrix: Matrix3::from_diagonal(&off(0.01).add_scalar(1.0)),
                limit: 2000_f64.to_radians(),
                resolution: 4000_f64.to_radians() / 65536.0,
            },
            accel: Errors {
                noise: 1.5e-3,
                offset: off(0.3),
                drift: 1e-4,
                matrix: Matrix3::from_diagonal(&scale.add_scalar(1.0))
                    * Rotation::exp(&off(0.005)).matrix(),
                limit: 8.0 * GRAVITY,
                resolution: 16.0 * GRAVITY / 65536.0,
            },
        }
    }
}

/// Turns the perfect readings of a simulation into those of a real motion sensor.
///
/// ```
/// use trimline_sim::{ImuErrors, RealImu, trimline::{imu::Imu, nalgebra::Vector3}};
///
/// let still = Imu { gyro: Vector3::zeros(), accel: Vector3::new(0.0, 0.0, 9.81) };
/// let mut sensor = RealImu::new(ImuErrors::cheap(7), 7);
/// let read = sensor.read(&still, 0.005);
/// assert!(read != still && (read.accel - still.accel).norm() < 2.0);
/// ```
#[derive(Clone, Debug)]
pub struct RealImu {
    errors: ImuErrors,
    random: Random,
}

impl RealImu {
    /// The same `seed` gives the same noise each time.
    pub const fn new(errors: ImuErrors, seed: u64) -> Self {
        Self {
            errors,
            random: Random::new(seed),
        }
    }

    /// What is wrong with it by now. The offsets wander.
    pub const fn errors(&self) -> &ImuErrors {
        &self.errors
    }

    /// What it reads instead of `exact`, `dt` seconds after the last reading.
    ///
    /// # Panics
    ///
    /// If `dt` is not above 0.
    pub fn read(&mut self, exact: &Imu<f64>, dt: f64) -> Imu<f64> {
        assert!(dt > 0.0, "a sensor needs time to measure");
        let random = &mut self.random;
        Imu {
            gyro: self.errors.gyro.read(&exact.gyro, dt, random),
            accel: self.errors.accel.read(&exact.accel, dt, random),
        }
    }
}

impl Errors {
    fn read(&mut self, exact: &Vector3<f64>, dt: f64, random: &mut Random) -> Vector3<f64> {
        self.offset += random.vector() * (self.drift * dt.sqrt());
        let noise = random.vector() * (self.noise / dt.sqrt());
        (self.matrix * exact + self.offset + noise).map(|x| {
            let x = x.clamp(-self.limit, self.limit);
            if self.resolution > 0.0 {
                (x / self.resolution).round() * self.resolution
            } else {
                x
            }
        })
    }
}

/// Numbers that look random, but are the same for the same seed.
#[derive(Clone, Debug)]
struct Random(u64);

impl Random {
    const fn new(seed: u64) -> Self {
        Self(seed)
    }

    /// Uniform from 0 to 1. (SplitMix64)
    fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (((z ^ (z >> 31)) >> 11) as f64 + 0.5) / (1_u64 << 53) as f64
    }

    /// Normal, with a standard deviation of 1. (Box and Muller)
    fn normal(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
    }

    fn vector(&mut self) -> Vector3<f64> {
        Vector3::from_fn(|_, _| self.normal())
    }
}
