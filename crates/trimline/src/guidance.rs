//! Paths, and what to do to follow them.
//!
//! ```
//! use trimline::{Heading, PlanarPose, nalgebra::Vector2};
//! use trimline::guidance::{Pace, Path, PathFollower};
//! use trimline::skeg::{Controller, Elapsed};
//! # use trimline::Manifold;
//!
//! // A cart that needs 1 m of radius to turn has to get to a place 4 m to its left, and look back there.
//! let start = PlanarPose::<f32>::identity();
//! let goal = PlanarPose::new(Vector2::new(0.0, 4.0), Heading::exp(core::f32::consts::PI));
//! let path = Path::dubins(&start, &goal, 1.0)?;
//! // Two quarters of a circle, and 2 m straight on in between.
//! assert!((path.length() - (core::f32::consts::PI + 2.0)).abs() < 1e-5);
//!
//! let pace = Pace { speed: 0.5, lookahead: 0.5, braking: 0.4 };
//! let mut follower = PathFollower::new(path, pace, 1.5);
//! let mut cart = PlanarPose::new(Vector2::new(0.0, -0.2), Heading::identity());
//! for _ in 0..2000 {
//!     let drive = follower.step(&cart, Elapsed::seconds(0.01)).ok_or("where is it?")?;
//!     // Here, the wheels get `drive.speed` and `drive.turning_rate()`.
//!     # cart = cart.plus(&(trimline::nalgebra::Vector3::new(drive.speed, 0.0, drive.turning_rate()) * 0.01));
//! }
//! assert!((cart.position - goal.position).norm() < 0.01);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! [`PathFollower`] is for what drives on flat ground, and [`LegFollower`] for what can move in any direction in 3D. Both say where to go, not how:
//! something below them has to make the wheels or the propellers do it, clearly faster than the body gets around the bends.
//!
//! Neither of them sees obstacles.

use nalgebra::{ComplexField, RealField, Vector2, Vector3};
use num_traits::float::FloatCore;
use skeg::{
    Controller, Elapsed,
    manifold::Manifold,
    real::{Real, all_finite, real},
};

use crate::{Heading, PlanarPose};

/// A piece of a [`Path`]: a part of a circle, or a straight line if the curvature is 0.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Segment<T> {
    start: PlanarPose<T>,
    curvature: T,
    length: T,
}

impl<T: Real> Segment<T> {
    fn pose_at(&self, along: T) -> PlanarPose<T> {
        let step = Vector3::new(along, T::zero(), along * self.curvature);
        self.start.plus(&step)
    }

    /// The point between `low` and `high` that is closest to `point`.
    fn closest(&self, point: &Vector2<T>, low: T, high: T) -> Nearest<T> {
        let k = self.curvature;
        let seen = seen_from(&self.start, point);
        let along = if k == T::zero() {
            seen[0]
        } else {
            // The direction from the center of the circle, which stays exact for a circle that is almost straight.
            let along = (k * seen[0]).atan2(T::one() - k * seen[1]) / k;
            if along < low {
                along + T::two_pi() / ComplexField::abs(k)
            } else {
                along
            }
        };
        let nearest = |along| {
            let pose = self.pose_at(along);
            Nearest {
                along,
                pose,
                curvature: k,
                distance: (point - pose.position).norm(),
            }
        };
        if along >= low && along <= high {
            return nearest(along);
        }
        let (first, last) = (nearest(low), nearest(high));
        if last.distance < first.distance {
            last
        } else {
            first
        }
    }
}

/// A point as the pose sees it: ahead, and to the left.
fn seen_from<T: Real>(pose: &PlanarPose<T>, point: &Vector2<T>) -> Vector2<T> {
    // The difference first, so that nothing is lost far away from the middle of the world.
    pose.heading.inverse().act(&(point - pose.position))
}

/// The point of a [`Path`] that is closest to something.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nearest<T> {
    /// How far it is from the start, along the path, in m.
    pub along: T,
    /// Where it is, and the direction of the path there.
    pub pose: PlanarPose<T>,
    /// How much the path bends there, in 1/m. Positive to the left.
    pub curvature: T,
    /// How far away it is, in m.
    pub distance: T,
}

/// Why there is no such [`Path`].
#[derive(thiserror::Error, Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PathError {
    /// A number is not finite, or a length, a radius or a curvature that cannot be.
    #[error("a number makes no sense")]
    Nonsense,
    /// There are fewer than two different points.
    #[error("a path needs at least two different points")]
    TooFewPoints,
    /// The legs at a corner are too short for its bend, and for the one before it. Take a smaller radius, or leave out a point.
    #[error("no room for the bend at point {point}")]
    NoRoom {
        /// Which of the points the corner is, counted from 0.
        point: usize,
    },
    /// The path would need more parts than the `K` that it can have.
    #[error("too many parts for this path")]
    TooManyParts,
}

/// A way on flat ground, made of up to `K` straight lines and parts of circles.
///
/// It has no corners, because each part starts where the last one ends, in the same direction. The curvature jumps between them, so a
/// car would have to turn its front wheels at once. It is off by a bit there, and the more, the faster it is.
///
/// Curvature is 1 divided by the radius, in 1/m. It is positive to the left, and 0 for a straight line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Path<T, const K: usize> {
    start: PlanarPose<T>,
    /// Only the first `count` are in use.
    segments: [Segment<T>; K],
    count: usize,
    length: T,
}

impl<T: Real, const K: usize> Path<T, K> {
    /// A path that starts here. It has no parts yet.
    #[must_use]
    pub fn new(start: PlanarPose<T>) -> Self {
        let nothing = Segment {
            start,
            curvature: T::zero(),
            length: T::zero(),
        };
        Self {
            start,
            segments: [nothing; K],
            count: 0,
            length: T::zero(),
        }
    }

    /// Goes on for `length` m, with this curvature in 1/m.
    ///
    /// # Errors
    ///
    /// [`TooManyParts`](PathError::TooManyParts) if there are `K` already, and [`Nonsense`](PathError::Nonsense) if a number makes no sense, or if it is
    /// more than a full circle. Nothing changes then.
    pub fn push(&mut self, length: T, curvature: T) -> Result<(), PathError> {
        // A bit more, because of rounding.
        let most = T::two_pi() * real(1.000_01);
        let turn = ComplexField::abs(length * curvature);
        let is_valid = length >= T::zero() && FloatCore::is_finite(length) && turn <= most;
        if !is_valid {
            return Err(PathError::Nonsense);
        }
        if length == T::zero() {
            return Ok(());
        }
        let start = self.end();
        let place = self.segments.get_mut(self.count);
        let place = place.ok_or(PathError::TooManyParts)?;
        *place = Segment {
            start,
            curvature,
            length,
        };
        self.count += 1;
        self.length += length;
        Ok(())
    }

    /// Straight lines from point to point, with a part of a circle in place of each corner.
    ///
    /// It starts at the first point and ends at the last one. It passes the others on the inside, at a distance of
    /// `radius * (1 / cos(turn / 2) - 1)`. That is 0.41 of the radius for a right angle. Keep that in mind near obstacles.
    ///
    /// `radius` is in m. `n` points need up to `2 n - 3` parts.
    ///
    /// A way that was planned around obstacles often has a short leg next to a wall, where there is no room for the bend that a robot likes best. Something that
    /// can also turn more sharply takes the largest radius that fits:
    ///
    /// ```
    /// use trimline::{guidance::{Path, PathError}, nalgebra::Vector2};
    ///
    /// let points = [(0.0, 0.0), (3.0, 0.0), (3.0, 0.5), (6.0, 0.5)].map(|(x, y)| Vector2::new(x, y));
    /// assert_eq!(Path::<f32, 5>::through(&points, 1.0), Err(PathError::NoRoom { point: 2 }));
    ///
    /// let radii = [1.0, 0.5, 0.25, 0.125];
    /// let path = radii.iter().find_map(|radius| Path::<f32, 5>::through(&points, *radius).ok());
    /// assert!(path.is_some());
    /// ```
    ///
    /// # Errors
    ///
    /// All that [`PathError`] knows.
    pub fn through(points: &[Vector2<T>], radius: T) -> Result<Self, PathError> {
        let is_valid = radius > T::zero() && FloatCore::is_finite(radius);
        if !(is_valid && points.iter().all(all_finite)) {
            return Err(PathError::Nonsense);
        }
        // With the number of the point where each of them starts.
        let mut legs = points.windows(2).enumerate().filter_map(|(point, pair)| {
            let leg = pair[1] - pair[0];
            let length = leg.norm();
            (length > T::zero()).then(|| (point, leg / length, length))
        });
        let (_, mut direction, mut length) = legs.next().ok_or(PathError::TooFewPoints)?;
        let heading = Heading::exp(direction[1].atan2(direction[0]));
        let mut path = Self::new(PlanarPose::new(points[0], heading));
        // How much of the straight line is left, up to rounding.
        let straight = |left: T, length: T| {
            let enough = left > -length * T::epsilon() * real(16.0);
            enough.then(|| RealField::max(left, T::zero()))
        };
        let (mut used, mut corner) = (T::zero(), 0);
        for (point, next, next_length) in legs {
            let across = direction.perp(&next);
            let turn = across.atan2(direction.dot(&next));
            let cut = radius * (ComplexField::abs(turn) * real(0.5)).tan();
            corner = point;
            let left = straight(length - used - cut, length);
            let left = left.ok_or(PathError::NoRoom { point })?;
            let side = FloatCore::signum(turn);
            path.push(left, T::zero())?;
            path.push(radius * ComplexField::abs(turn), side / radius)?;
            (direction, length, used) = (next, next_length, cut);
        }
        let left = straight(length - used, length);
        path.push(left.ok_or(PathError::NoRoom { point: corner })?, T::zero())?;
        Ok(path)
    }

    /// In m.
    #[must_use]
    pub const fn length(&self) -> T {
        self.length
    }

    /// Where it ends.
    #[must_use]
    pub fn end(&self) -> PlanarPose<T> {
        let last = self.segments().last();
        last.map_or(self.start, |last| last.pose_at(last.length))
    }

    /// Where it is after so many m, and its direction there. Before the start, it is the start, and after the end, it is the end.
    #[must_use]
    pub fn pose_at(&self, along: T) -> PlanarPose<T> {
        let mut left = RealField::max(along, T::zero());
        for segment in self.segments() {
            if left < segment.length {
                return segment.pose_at(left);
            }
            left -= segment.length;
        }
        self.end()
    }

    /// The point that is closest to this one. If several are, it is the first of them.
    #[must_use]
    pub fn closest(&self, point: &Vector2<T>) -> Nearest<T> {
        self.closest_between(point, T::zero(), self.length)
    }

    /// The same, but only for the part of the path from `from` to `to`, in m from the start.
    ///
    /// If something moves along a path that crosses itself, look only around where it was the last time. Otherwise, it can take the wrong
    /// turn at the crossing.
    #[must_use]
    pub fn closest_between(&self, point: &Vector2<T>, from: T, to: T) -> Nearest<T> {
        let inside = |along| RealField::max(RealField::min(along, self.length), T::zero());
        let (from, to) = (inside(from), inside(to));
        let mut best: Option<Nearest<T>> = None;
        let mut before = T::zero();
        // So that it is the first round of a path that goes around several times.
        let rounding = self.length * T::epsilon() * real(16.0);
        for segment in self.segments() {
            let (low, high) = (from - before, to - before);
            if high >= T::zero() && low <= segment.length {
                let low = RealField::max(low, T::zero());
                let high = RealField::min(high, segment.length);
                let mut found = segment.closest(point, low, high);
                found.along += before;
                let is_closer = |best: Nearest<T>| found.distance < best.distance - rounding;
                if best.is_none_or(is_closer) {
                    best = Some(found);
                }
            }
            before += segment.length;
        }
        best.unwrap_or_else(|| Nearest {
            along: from,
            pose: self.pose_at(from),
            curvature: T::zero(),
            distance: (point - self.pose_at(from).position).norm(),
        })
    }

    fn segments(&self) -> &[Segment<T>] {
        self.segments.get(..self.count).unwrap_or_default()
    }
}

impl<T: Real> Path<T, 3> {
    /// The shortest path for something that only drives forward and cannot turn with less than this radius, in m.
    ///
    /// (These are the paths of Dubins, from 1957: two bends, with a straight line or a third bend in between.)
    ///
    /// The length can jump by a whole circle if the goal moves just a bit. For example, a car cannot get to a place that is 1 cm to its left without
    /// going around. So do not plan again and again while it is almost there.
    ///
    /// # Errors
    ///
    /// [`Nonsense`](PathError::Nonsense) if a number is not finite or the radius is not above 0.
    pub fn dubins(from: &PlanarPose<T>, to: &PlanarPose<T>, radius: T) -> Result<Self, PathError> {
        let is_valid = radius > T::zero()
            && FloatCore::is_finite(radius)
            && all_finite(&from.position)
            && all_finite(&to.position);
        if !is_valid {
            return Err(PathError::Nonsense);
        }
        // In units of the radius, as seen from the start.
        let goal = seen_from(from, &to.position) / radius;
        let turn = (from.heading.inverse() * to.heading).log();
        let mut best: Option<([T; 3], [T; 3])> = None;
        // Those that begin with a bend to the right are the same in a mirror.
        for side in [T::one(), -T::one()] {
            let (goal, turn) = (Vector2::new(goal[0], goal[1] * side), turn * side);
            let words = left_first(goal[0], goal[1], turn);
            let goal = PlanarPose::new(goal, Heading::exp(turn));
            for word in words.into_iter().flatten() {
                let (lengths, bends) = without_circles(&word, &goal).unwrap_or(word);
                let total = |lengths: &[T; 3]| lengths[0] + lengths[1] + lengths[2];
                if best.is_none_or(|(best, _)| total(&lengths) < total(&best)) {
                    best = Some((lengths, bends.map(|bend| bend * side)));
                }
            }
        }
        // There always is one, unless the numbers are too large.
        let (lengths, bends) = best.ok_or(PathError::Nonsense)?;
        let mut path = Self::new(*from);
        for (length, bend) in lengths.into_iter().zip(bends) {
            path.push(length * radius, bend / radius)?;
        }
        Ok(path)
    }
}

/// Lengths and curvatures of three parts, for a radius of 1.
type Word<T> = ([T; 3], [T; 3]);

/// The ways to a goal that begin with a bend to the left, for a radius of 1.
///
/// Each bend is a part of a circle. What is in between follows from the line between the centers of the first and the last one.
fn left_first<T: Real>(x: T, y: T, turn: T) -> [Option<Word<T>>; 3] {
    let (o, one, two) = (T::zero(), T::one(), real::<T>(2.0));
    let (sin, cos) = turn.sin_cos();
    // To the center of a last bend to the left, and to the right.
    let left = Vector2::new(x - sin, y + cos - one);
    let right = Vector2::new(x + sin, y - cos - one);

    let direction = left[1].atan2(left[0]);
    let distance = left.norm();
    let same_side = Some((
        [
            positive_turn(direction),
            distance,
            positive_turn(turn - direction),
        ],
        [one, o, one],
    ));

    let square = right.norm_squared() - real(4.0);
    // If both circles touch, there is nothing in between. Rounding must not send it around a circle then.
    let other_side = (square > -T::epsilon() * real(64.0)).then(|| {
        let distance = RealField::max(square, o).sqrt();
        let direction = right[1].atan2(right[0]) + two.atan2(distance);
        let lengths = [
            positive_turn(direction),
            distance,
            positive_turn(direction - turn),
        ];
        (lengths, [one, o, -one])
    });

    let quarter = distance / real(4.0);
    let three_bends = (quarter <= one).then(|| {
        // The three centers are the corners of a triangle with two sides of length 2.
        let corner = quarter.acos();
        let first = direction + corner + T::frac_pi_2();
        let last = direction - corner - T::frac_pi_2();
        let lengths = [
            positive_turn(first),
            T::pi() + two * corner,
            positive_turn(turn - last),
        ];
        (lengths, [one, -one, one])
    });
    [same_side, other_side, three_bends]
}

/// The same angle from 0 to 2π. Because of rounding, it can be a full circle in place of nothing.
fn positive_turn<T: Real>(angle: T) -> T {
    let circle = T::two_pi();
    angle - FloatCore::floor(angle / circle) * circle
}

/// The same way without bends that are full circles only because of rounding. `None` if there are none.
///
/// If the part in between is short, the direction of it is not exact, and a bend of almost 0 can end up on the other side of it.
fn without_circles<T: Real>((lengths, bends): &Word<T>, goal: &PlanarPose<T>) -> Option<Word<T>> {
    let (o, few) = (T::zero(), T::epsilon() * real(64.0));
    let near = few.sqrt() + few / lengths[1];
    let is_circle = |i: usize| T::two_pi() - lengths[i] < near;
    if !is_circle(0) && !is_circle(2) {
        return None;
    }
    let digits = few * (T::one() + goal.position.amax());
    [(true, true), (true, false), (false, true)]
        .into_iter()
        .filter(|(first, last)| (!first || is_circle(0)) && (!last || is_circle(2)))
        .find_map(|(first, last)| {
            let mut lengths = *lengths;
            let drive = |lengths: &[T; 3]| {
                let parts = lengths.iter().zip(bends);
                parts.fold(PlanarPose::identity(), |at, (length, bend)| {
                    at.plus(&Vector3::new(*length, o, *length * *bend))
                })
            };
            if first {
                lengths[0] = o;
            }
            if last {
                lengths[2] = o;
            }
            // The other one turns by what is missing.
            let rest = usize::from(first) * 2;
            if first != last {
                let missing: T = (drive(&lengths).heading.inverse() * goal.heading).log();
                lengths[rest] = positive_turn(lengths[rest] + missing * bends[rest]);
            }
            // Only if it still gets there.
            let end = drive(&lengths);
            let turn: T = (end.heading.inverse() * goal.heading).log();
            let is_there =
                (end.position - goal.position).amax() < digits && ComplexField::abs(turn) < digits;
            is_there.then_some((lengths, *bends))
        })
}

/// How to move along a path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Pace<T> {
    /// In m/s.
    pub speed: T,
    /// It aims at a point that is so far ahead on the path, in m.
    ///
    /// After 5 times this distance, less than a twentieth of a small error is left. A shorter one is faster, and shakes if what is below it
    /// cannot keep up: take at least the way that the body moves in 3 times that delay.
    pub lookahead: T,
    /// How hard it brakes for the end, in m/s².
    pub braking: T,
}

impl<T: Real> Pace<T> {
    fn check(&self) {
        let is_valid = |x: T| x > T::zero() && FloatCore::is_finite(x);
        assert!(
            is_valid(self.speed) && is_valid(self.lookahead) && is_valid(self.braking),
            "speed, lookahead and braking must be above 0 and finite"
        );
    }
}

/// What something with wheels has to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "postcard-schema", derive(postcard_schema::Schema))]
pub struct Drive<T> {
    /// Forward, in m/s.
    pub speed: T,
    /// How much its way bends, in 1/m. Positive to the left. For a car, this is the tangent of the steering angle divided by the distance of its axles.
    pub curvature: T,
}

impl<T: Real> Drive<T> {
    /// To the left, in rad/s.
    #[must_use]
    pub fn turning_rate(&self) -> T {
        self.speed * self.curvature
    }
}

/// Follows a [`Path`] on flat ground, for anything that drives forward and steers.
///
/// Its input is where the body is, and its output is a [`Drive`]. For a car, that is the middle of the rear axle.
///
/// # How it works
///
/// It aims at a point ahead of the closest one, straight on along the direction of the path. The angle between the body and this aim shrinks to a third
/// over each lookahead distance. If the body does what it is told, it gets to the path from any distance, and stays on it in bends too, without
/// an error that remains. (With an error `e` to the left and a lookahead `L`, the aim is at an angle of `-atan(e / L)` to the path. The error
/// of the angle goes to 0 on its own, and then `e` shrinks with every meter, because the body moves towards the path.)
///
/// This also holds with the limit for the curvature, as long as it is above that of the path plus `1 / lookahead`. Close to the center of a
/// bend, the closest point runs away, and nothing is guaranteed.
///
/// # Limits
///
/// - It brakes only for the end, and not for bends. There, the body feels `speed² * curvature` to the side.
/// - It does not drive backward. If it misses the end by some distance to the side, it stops next to it.
///
/// # Where it begins
///
/// It begins at the start of the path. The [state](Controller::State) is how far it is along the path, in m. Each step only looks for the closest point within a
/// lookahead distance of that, so that it goes the right way where a path crosses itself, and all the way around if it ends where it starts.
///
/// If the body is already somewhere in the middle, such as after a restart, there are two ways to go on:
///
/// - [Restore](Controller::restore) the last state, if you have it. This always works.
/// - Otherwise [join](Self::joining) the path at the closest point. Not if the path ends where it starts: there, noise decides whether it is at the start, or has
///   arrived already.
///
/// Without that, it goes on from the start to the first place that is closer than those around it. On a path without tight bends, that is often the right one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathFollower<T, const K: usize> {
    path: Path<T, K>,
    pace: Pace<T>,
    max_curvature: T,
    along: T,
}

impl<T: Real, const K: usize> PathFollower<T, K> {
    /// Follows this path from its start, with a curvature of up to `max_curvature` in 1/m. For another path, make a new one.
    ///
    /// # Panics
    ///
    /// If a number of the pace or the curvature is not above 0 and finite.
    #[must_use]
    pub fn new(path: Path<T, K>, pace: Pace<T>, max_curvature: T) -> Self {
        pace.check();
        assert!(
            max_curvature > T::zero() && FloatCore::is_finite(max_curvature),
            "the highest curvature must be above 0 and finite"
        );
        Self {
            path,
            pace,
            max_curvature,
            along: T::zero(),
        }
    }

    /// Begins at the point of the path that is closest to this place, and leaves out what is before it. See [where it begins](Self#where-it-begins).
    #[must_use]
    pub fn joining(mut self, place: &Vector2<T>) -> Self {
        self.along = self.path.closest(place).along;
        self
    }

    /// The path that it follows.
    #[must_use]
    pub const fn path(&self) -> &Path<T, K> {
        &self.path
    }
}

impl<T: Real, const K: usize> Controller for PathFollower<T, K> {
    type Scalar = T;
    type Input = PlanarPose<T>;
    /// The speed is 0 at the end, and after it.
    type Output = Drive<T>;
    /// How far it is along the path, in m.
    type State = T;

    fn step(&mut self, input: &PlanarPose<T>, time: Elapsed<T>) -> Option<Drive<T>> {
        let Pace {
            speed,
            lookahead,
            braking,
        } = self.pace;
        if !(time.is_valid() && all_finite(&input.position)) {
            return None;
        }
        let (from, to) = (self.along - lookahead, self.along + lookahead);
        let nearest = self.path.closest_between(&input.position, from, to);
        let seen = seen_from(&nearest.pose, &input.position);
        let left = self.path.length - nearest.along;
        // Before the start and after the end, the path goes straight on.
        let is_outside = left <= T::zero() || (nearest.along <= T::zero() && seen[0] < T::zero());
        let bend = if is_outside {
            T::zero()
        } else {
            nearest.curvature
        };

        let error = seen[1];
        let direction = (nearest.pose.heading.inverse() * input.heading).direction();
        let (cos, sin) = (direction[0], direction[1]);
        let aim = Vector2::new(lookahead, -error);
        let off = aim.perp(&direction).atan2(aim.dot(&direction));
        // How fast the direction of the path and that of the aim turn while it moves.
        let room = RealField::max(T::one() - bend * error, real(0.1));
        let path_turns = bend * cos / room;
        let aim_turns = -lookahead * sin / aim.norm_squared();
        let curvature = path_turns + aim_turns - off / lookahead;
        if !FloatCore::is_finite(curvature) {
            return None;
        }
        self.along = nearest.along;
        let limit = self.max_curvature;
        Some(Drive {
            speed: RealField::min(speed, (real::<T>(2.0) * braking * left).sqrt()),
            curvature: RealField::max(RealField::min(curvature, limit), -limit),
        })
    }

    fn state(&self) -> T {
        self.along
    }

    fn restore(&mut self, state: T) {
        self.along = state;
    }
}

/// Follows a straight leg in 3D to its end and stays there, for anything that can move in every direction, such as a drone or a gripper.
///
/// (It has nothing to do with a [`Line`](crate::trajectory::Line), which says when to be where. This one makes no schedule, and only looks at where it
/// is.)
///
/// Its input is the position in m, and its output the velocity in m/s, both along the axes of the world.
///
/// It aims at a point on the line that is a lookahead distance ahead of the closest one, but never behind the end. So the error shrinks from any distance, and does so
/// to a third over each lookahead distance once it is small. (The error `e` shrinks by `e / √(e² + L²)` per meter.)
///
/// Close to the end, the speed is in proportion to the distance that is left: `braking / speed` per second. That is gentle enough to hover there,
/// but it never quite arrives.
///
/// Wind that pushes it to the side leaves an error, unless what is below it takes care of the velocity over the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegFollower<T> {
    from: Vector3<T>,
    to: Vector3<T>,
    pace: Pace<T>,
}

impl<T: Real> LegFollower<T> {
    /// Follows the line between these two places. If they are the same, it goes straight there.
    ///
    /// # Panics
    ///
    /// If a number of the pace is not above 0, or if anything is not finite.
    #[must_use]
    pub fn new(from: Vector3<T>, to: Vector3<T>, pace: Pace<T>) -> Self {
        pace.check();
        assert!(
            all_finite(&from) && all_finite(&to),
            "a line needs finite ends"
        );
        Self { from, to, pace }
    }
}

impl<T: Real> Controller for LegFollower<T> {
    type Scalar = T;
    type Input = Vector3<T>;
    type Output = Vector3<T>;
    /// It remembers nothing.
    type State = ();

    fn step(&mut self, input: &Vector3<T>, time: Elapsed<T>) -> Option<Vector3<T>> {
        let Pace {
            speed,
            lookahead,
            braking,
        } = self.pace;
        let left = self.to - input;
        let distance = left.norm();
        if !(time.is_valid() && FloatCore::is_finite(distance)) {
            return None;
        }
        let way = self.to - self.from;
        let length = way.norm();
        // How far before the end the closest point is.
        let before = if length > T::zero() {
            left.dot(&way) / length
        } else {
            T::zero()
        };
        let before = RealField::max(RealField::min(before, length), T::zero());
        let aim = if before > lookahead {
            left - way * ((before - lookahead) / length)
        } else {
            left
        };
        let size = aim.norm();
        if size <= T::zero() {
            return Some(Vector3::zeros());
        }
        let speed = RealField::min(speed, braking * distance / speed);
        Some(aim * (speed / size))
    }

    fn state(&self) {}

    fn restore(&mut self, (): ()) {}
}
