//! Finding a way around obstacles. Needs a heap (feature `alloc`).
//!
//! ```
//! use trimline::skeg::{Controller, Elapsed};
//! use trimline::{guidance::Path, nalgebra::Vector2};
//! use trimline::planning::{AStar, Grid, Query, shorten};
//!
//! // A room of 4 m by 3 m in cells of 10 cm, with a wall that has a gap at one end.
//! let room = Grid::from_fn(40, 30, 0.1_f32, Vector2::zeros(), |column, row| column == 20 && row < 20);
//! // For a robot with a radius of 0.25 m, the planner only has to look at its middle.
//! let mut planner = AStar::new(room.inflated(0.25));
//!
//! let query = Query { from: Vector2::new(1.0, 1.0), to: Vector2::new(3.0, 1.0) };
//! let Some(route) = planner.step(&query, Elapsed::seconds(0.0)) else {
//!     // The start or the goal is blocked, or nothing connects them.
//!     panic!("{:?}", planner.problem());
//! };
//! assert!(route.is_complete);
//!
//! // Fewer and longer legs, and then something that a robot can follow.
//! let points = shorten(planner.grid(), &route.points);
//! let path = Path::<_, 16>::through(&points, 0.1)?;
//! assert!(path.length() < route.length);
//! # Ok::<(), trimline::guidance::PathError>(())
//! ```
//!
//! # Which one
//!
//! - [`AStar`] finds the shortest way on a [`Grid`], and knows when there is none. Its time and memory grow with the number of cells, so it is
//!   for flat ground.
//! - [`RrtStar`] works in any [`Space`], such as that of the joints of an arm. It tries random points, so its way gets better the longer it runs, and it can
//!   never tell that there is none.
//!
//! # In portions
//!
//! Both are [`Anytime`](skeg::Anytime): each call of `advance` does a limited amount of work, so that something urgent can have a turn in between. `step` does everything at
//! once. If time is up before they get to the goal, the [`Route`] leads to the place closest to it that they know how to reach.
//!
//! Obstacles stay where they are while they plan. If something moves, plan again.

mod astar;
mod grid;
mod rrt;

use alloc::vec::Vec;

use num_traits::float::FloatCore;

pub use astar::AStar;
pub use grid::Grid;
pub use rrt::RrtStar;
use skeg::real::{Real, real};

/// From where to where.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Query<X> {
    /// Where it is now.
    pub from: X,
    /// Where it should go.
    pub to: X,
}

/// A way through a space, in straight legs.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Route<X, T> {
    /// From the start to the end.
    pub points: Vec<X>,
    /// All legs together.
    pub length: T,
    /// Whether it leads to the goal. If not, it ends at the closest place that was found so far.
    pub is_complete: bool,
}

/// Why a planner has no [`Route`]. Ask [`AStar::problem`] or [`RrtStar::problem`].
#[derive(thiserror::Error, Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum NoWay {
    /// The start is blocked or outside. On an [inflated](Grid::inflated) grid, that happens to a robot that got a bit too close to a wall. Move it away first.
    #[error("the start is blocked or outside")]
    StartBlocked,
    /// The goal is blocked or outside.
    #[error("the goal is blocked or outside")]
    GoalBlocked,
    /// Both are free, but no way connects them.
    #[error("no way leads to the goal")]
    Unreachable,
    /// The time or a distance is not a number.
    #[error("a number makes no sense")]
    Nonsense,
}

/// Something that a planner can look for a way in.
///
/// [`Grid`] is one. For others, say what the distances are and where the obstacles are.
pub trait Space {
    /// What it computes with, such as `f32`.
    type Scalar: Real;
    /// A place in it.
    type State: Clone;

    /// How long the leg from one place to another is. Never negative.
    ///
    /// It may depend on the direction. The way over a third place must not be shorter, or else a planner misses the best one.
    fn distance(&self, from: &Self::State, to: &Self::State) -> Self::Scalar;

    /// The place on this leg after a part of its length, from 0 for the start to 1 for the end.
    fn between(&self, from: &Self::State, to: &Self::State, part: Self::Scalar) -> Self::State;

    /// Whether nothing is in the way on this leg, including both ends.
    ///
    /// Look at the whole leg, and not only at a few places on it. Otherwise it can jump over something thin.
    fn is_clear(&self, from: &Self::State, to: &Self::State) -> bool;

    /// Any place, blocked ones too. `random` gives numbers from 0 up to, but without, 1.
    ///
    /// Every region has to come up now and then.
    fn sample(&self, random: impl FnMut() -> Self::Scalar) -> Self::State;
}

/// Leaves out points of a way where nothing blocks the direct leg.
///
/// It is the shortest way that uses only points of the old one, in their order. It does not look at the old legs again, and trusts that they are clear.
/// The time grows with the square of the number of points.
pub fn shorten<P: Space>(space: &P, points: &[P::State]) -> Vec<P::State> {
    let Some(last) = points.len().checked_sub(1) else {
        return Vec::new();
    };
    // Points on a straight line should drop out, although their legs may add up to a bit less because of rounding.
    let rounding = <P::Scalar as FloatCore>::epsilon() * real(64.0);
    let one = real::<P::Scalar>(1.0);
    // For each point: the shortest way to it, and the point before it on that way.
    let mut best = Vec::with_capacity(points.len());
    best.push((real::<P::Scalar>(0.0), 0));
    for (i, point) in points.iter().enumerate().skip(1) {
        let through = |k: usize| best[k].0 + space.distance(&points[k], point);
        let (mut least, mut before) = (through(i - 1) * (one + rounding * real(2.0)), i - 1);
        for (k, start) in points.iter().enumerate().take(i - 1) {
            let length = through(k);
            if length < least * (one - rounding) && space.is_clear(start, point) {
                (least, before) = (length, k);
            }
        }
        best.push((through(before), before));
    }
    let way = core::iter::successors(Some(last), |i| (*i > 0).then(|| best[*i].1));
    let mut kept: Vec<_> = way.map(|i| points[i].clone()).collect();
    kept.reverse();
    kept
}
