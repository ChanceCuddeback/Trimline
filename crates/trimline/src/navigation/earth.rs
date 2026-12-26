use core::f64::consts::FRAC_PI_2;

use nalgebra::{ComplexField, Matrix3, Quaternion, RealField, UnitQuaternion, Vector3};
use skeg::real::{Real, real};

use super::Whereabouts;
use crate::{Pose, Rotation, body::BodyState};

/// How fast the Earth turns about its axis, in rad/s.
pub const EARTH_RATE: f64 = 7.292_115e-5;

/// Half of the largest diameter of the Earth, in m, and how much shorter the smallest one is (WGS 84).
const RADIUS: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;
/// `1 - (smallest / largest)²`
const ECCENTRICITY_SQUARED: f64 = FLATTENING * (2.0 - FLATTENING);
/// How strongly the Earth attracts, in m³/s², and how much its bulge adds to that.
const ATTRACTION: f64 = 3.986_004_418e14;
const BULGE: f64 = 1.082_627e-3;

/// A place on the Earth, as maps have it (WGS 84).
///
/// Everything in [`navigation`](super) computes with positions in m from the center of the Earth instead (ECEF): x points to where the equator meets the meridian of
/// Greenwich, z to the north pole, and both turn along with the Earth. They have no poles or jumps, and each step is a plain sum.
///
/// ```
/// use trimline::navigation::Geodetic;
///
/// let phoenix = Geodetic { latitude: 33.45_f64.to_radians(), longitude: -112.07_f64.to_radians(), height: 340.0 };
/// let back = Geodetic::from_ecef(&phoenix.to_ecef());
/// assert!((back.height - 340.0).abs() < 1e-6);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Geodetic {
    /// In rad, from -π/2 at the south pole to π/2 at the north pole.
    pub latitude: f64,
    /// In rad. Positive to the east of Greenwich.
    pub longitude: f64,
    /// In m above the ellipsoid. That is not the height above the sea, which differs by up to 100 m from it.
    pub height: f64,
}

impl Geodetic {
    /// The same place in m from the center of the Earth.
    #[must_use]
    pub fn to_ecef(&self) -> Vector3<f64> {
        let (sin, cos) = ComplexField::sin_cos(self.latitude);
        let (sin_lon, cos_lon) = ComplexField::sin_cos(self.longitude);
        // From the surface to the axis, straight down.
        let down = RADIUS / ComplexField::sqrt(1.0 - ECCENTRICITY_SQUARED * sin * sin);
        let across = (down + self.height) * cos;
        Vector3::new(
            across * cos_lon,
            across * sin_lon,
            (down * (1.0 - ECCENTRICITY_SQUARED) + self.height) * sin,
        )
    }

    /// The other way round. Exact to less than a µm up to a height of 1000 km. Close to the center of the Earth, it makes no sense.
    #[must_use]
    pub fn from_ecef(position: &Vector3<f64>) -> Self {
        let across = ComplexField::hypot(position.x, position.y);
        let polar = RADIUS * (1.0 - FLATTENING);
        // Bowring's formula is off by nanometers at the surface, and a second round makes that good for high above it.
        let mut reduced = RealField::atan2(position.z, across * (1.0 - FLATTENING));
        let mut latitude = 0.0;
        for _ in 0..3 {
            let (sin, cos) = ComplexField::sin_cos(reduced);
            let second = ECCENTRICITY_SQUARED / (1.0 - ECCENTRICITY_SQUARED);
            latitude = RealField::atan2(
                position.z + second * polar * sin * sin * sin,
                across - ECCENTRICITY_SQUARED * RADIUS * cos * cos * cos,
            );
            let (sin, cos) = ComplexField::sin_cos(latitude);
            reduced = RealField::atan2((1.0 - FLATTENING) * sin, cos);
        }
        let (sin, cos) = ComplexField::sin_cos(latitude);
        let down = RADIUS / ComplexField::sqrt(1.0 - ECCENTRICITY_SQUARED * sin * sin);
        // This form works everywhere, also at the poles.
        let height =
            across * cos + position.z * sin - down * (1.0 - ECCENTRICITY_SQUARED * sin * sin);
        Self {
            latitude,
            longitude: RealField::atan2(position.y, position.x),
            height,
        }
    }

    /// Turns directions of a map in here into those of the Earth: from x to the east, y to the north and z up, to the axes of a position from
    /// [`to_ecef`](Self::to_ecef).
    ///
    /// With it, an [`Attitude`](crate::attitude::Attitude) becomes an orientation for a [`Navigator`](super::Navigator), if its yaw is counted from
    /// the east.
    #[must_use]
    pub fn level<T: Real>(&self) -> Rotation<T> {
        let about_z = Vector3::z() * (FRAC_PI_2 + self.longitude);
        let about_x = Vector3::x() * (FRAC_PI_2 - self.latitude);
        // In `T`, because a unit quaternion needs no more digits.
        Rotation::exp(&about_z.map(real::<T>)) * Rotation::exp(&about_x.map(real::<T>))
    }
}

/// A flat piece of the Earth around a place, for whatever stays close to it, such as [`Flight`](crate::flight::Flight).
///
/// Its axes are x to the east, y to the north and z up, in m from its origin. The Earth curves away below it: 1 km from the origin, it is 8 cm lower than this plane, and 10 km from there, 8 m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site {
    origin: Vector3<f64>,
    /// From the axes of the site to those of the Earth.
    level: Rotation<f64>,
}

impl Site {
    /// Around this place.
    #[must_use]
    pub fn new(origin: &Geodetic) -> Self {
        Self {
            origin: origin.to_ecef(),
            level: origin.level(),
        }
    }

    /// The motion of a body as seen from here.
    ///
    /// ```
    /// use trimline::{nalgebra::Vector3, navigation::{Geodetic, Site, Whereabouts}};
    ///
    /// let field = Geodetic { latitude: 0.58, longitude: -1.95, height: 340.0 };
    /// let site = Site::new(&field);
    /// // It hovers 20 m above the origin.
    /// let drone = Whereabouts::<f32> {
    ///     position: Geodetic { height: 360.0, ..field }.to_ecef(),
    ///     velocity: Vector3::zeros(),
    ///     orientation: field.level(),
    ///     rate: Vector3::zeros(),
    /// };
    /// let motion = site.locate(&drone);
    /// assert!((motion.pose.position - Vector3::new(0.0, 0.0, 20.0)).norm() < 1e-4);
    /// assert!(motion.pose.rotation.log().norm() < 1e-6);
    /// ```
    #[must_use]
    pub fn locate<T: Real>(&self, there: &Whereabouts<T>) -> BodyState<T> {
        let down = self.level.inverse();
        let (w, v) = down.quaternion();
        let turn =
            UnitQuaternion::new_normalize(Quaternion::from_parts(real::<T>(w), v.map(real::<T>)));
        let turn = Rotation::from(turn);
        BodyState {
            pose: Pose::new(
                down.act(&(there.position - self.origin)).map(real::<T>),
                turn * there.orientation,
            ),
            velocity: turn.act(&there.velocity),
            rate: there.rate,
        }
    }

    /// Where a point of the site is, in m from the center of the Earth.
    #[must_use]
    pub fn to_ecef(&self, point: &Vector3<f64>) -> Vector3<f64> {
        self.origin + self.level.act(point)
    }

    /// Turns directions of the site into those of the Earth. The same as [`Geodetic::level`] of its origin.
    #[must_use]
    pub const fn level(&self) -> &Rotation<f64> {
        &self.level
    }
}

/// How something falls that turns along with the Earth, in m/s² along its axes, at a position in m from its center.
///
/// It includes the bulge of the Earth and the centrifugal push. Mountains and ore make it differ by up to 0.001 m/s² from that. In `f32`, it is exact to 0.000 01 m/s².
#[must_use]
pub fn gravity<T: Real>(position: &Vector3<T>) -> Vector3<T> {
    // In units of the radius of the Earth, because the third power of m would be too large for `f32` in between.
    let scaled = position * real::<T>(1.0 / RADIUS);
    let squared = scaled.norm_squared();
    let strength =
        real::<T>(-ATTRACTION / (RADIUS * RADIUS)) / (squared * ComplexField::sqrt(squared));
    let bulge = real::<T>(1.5 * BULGE) / squared;
    let tilt = scaled.z * scaled.z / squared * real::<T>(5.0);
    let turned = real::<T>(EARTH_RATE * EARTH_RATE * RADIUS);
    let across = strength * (T::one() + bulge * (T::one() - tilt)) + turned;
    let along = strength * (T::one() + bulge * (real::<T>(3.0) - tilt));
    Vector3::new(scaled.x * across, scaled.y * across, scaled.z * along)
}

/// How gravity changes with the position, in 1/s². Without the bulge, which adds 0.5 % to that.
pub(super) fn gravity_slope<T: Real>(position: &Vector3<T>) -> Matrix3<T> {
    let scaled = position * real::<T>(1.0 / RADIUS);
    let squared = scaled.norm_squared();
    let strength = real::<T>(-ATTRACTION / (RADIUS * RADIUS * RADIUS))
        / (squared * ComplexField::sqrt(squared));
    let up = scaled * scaled.transpose() * (real::<T>(3.0) / squared);
    (Matrix3::identity() - up) * strength
}
