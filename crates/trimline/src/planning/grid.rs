use alloc::{vec, vec::Vec};

use nalgebra::{RealField, Vector2};
use num_traits::float::FloatCore;
use skeg::real::{Real, all_finite, real};

use super::Space;

/// A map of flat ground in square cells, each of which is free or blocked.
///
/// Columns count along the x axis, and rows along the y axis. Everything outside is blocked. A cell takes one byte.
#[derive(Clone, Debug, PartialEq)]
#[doc(alias = "occupancy")]
pub struct Grid<T> {
    /// Row by row.
    blocked: Vec<bool>,
    columns: usize,
    rows: usize,
    size: T,
    corner: Vector2<T>,
}

impl<T: Real> Grid<T> {
    /// The highest number of cells, so that the lengths of all ways fit into 32 bits.
    pub const MAX_CELLS: usize = 8_000_000;

    /// A map with cells of `size` m, whose lowest corner is at `corner` in the world. `is_blocked` gets the column and the row.
    ///
    /// # Panics
    ///
    /// If the size is not above 0, if a number is not finite, or if it has more than [`MAX_CELLS`](Self::MAX_CELLS).
    #[must_use]
    pub fn from_fn(
        columns: usize,
        rows: usize,
        size: T,
        corner: Vector2<T>,
        mut is_blocked: impl FnMut(usize, usize) -> bool,
    ) -> Self {
        assert!(
            size > T::zero() && FloatCore::is_finite(size) && all_finite(&corner),
            "the size of a cell must be above 0, and its place finite"
        );
        let count = columns.checked_mul(rows);
        let count = count.filter(|count| *count <= Self::MAX_CELLS);
        let mut blocked = Vec::with_capacity(count.expect("a grid must not have too many cells"));
        for row in 0..rows {
            blocked.extend((0..columns).map(|column| is_blocked(column, row)));
        }
        Self {
            blocked,
            columns,
            rows,
            size,
            corner,
        }
    }

    /// How many columns and rows it has.
    #[must_use]
    pub const fn shape(&self) -> [usize; 2] {
        [self.columns, self.rows]
    }

    /// How long the side of a cell is, in m.
    #[must_use]
    pub const fn size(&self) -> T {
        self.size
    }

    /// Column and row of the cell that a point is in. `None` if it is outside.
    #[must_use]
    pub fn cell(&self, point: &Vector2<T>) -> Option<[usize; 2]> {
        let place = (point - self.corner) / self.size;
        let index = |x: T, count: usize| {
            let index = (x >= T::zero()).then(|| x.to_usize())??;
            (index < count).then_some(index)
        };
        Some([index(place[0], self.columns)?, index(place[1], self.rows)?])
    }

    /// The middle of a cell, given as column and row.
    #[must_use]
    pub fn center(&self, cell: [usize; 2]) -> Vector2<T> {
        let middle = |index: usize| real::<T>(index as f64 + 0.5) * self.size;
        self.corner + Vector2::new(middle(cell[0]), middle(cell[1]))
    }

    /// Whether a cell is in the map and nothing is there. Give column and row.
    #[must_use]
    pub fn is_free(&self, [column, row]: [usize; 2]) -> bool {
        column < self.columns && self.blocked.get(row * self.columns + column) == Some(&false)
    }

    /// The same map for something round with this radius in m: its middle can be anywhere in a free cell, and it touches no blocked one.
    ///
    /// It is on the safe side by up to the diagonal of a cell. The edge of the map does not count as an obstacle here, so something round can stick out there.
    /// Block the outer cells first if it must not.
    ///
    /// # Panics
    ///
    /// If the radius is negative or not finite.
    #[must_use]
    pub fn inflated(&self, radius: T) -> Self {
        assert!(
            radius >= T::zero() && FloatCore::is_finite(radius),
            "a radius must be finite and not negative"
        );
        let radius = radius / self.size;
        // Cells that are `n` apart have `n - 1` others in between.
        let gap = |apart: usize| real::<T>(apart.saturating_sub(1) as f64);
        // How far a blocked cell reaches in a row that is so many rows away. Up to the next whole cell, because touching is not allowed.
        let most = real::<T>(self.columns as f64);
        let reach = |rows: usize| {
            let square = radius * radius - gap(rows) * gap(rows);
            if square > T::zero() {
                let cells = RealField::min(FloatCore::ceil(square.sqrt()), most);
                cells.to_usize().unwrap_or(self.columns)
            } else {
                0
            }
        };
        let far = usize::MAX;
        // How far the closest blocked cell in the same row is.
        let mut apart = vec![far; self.blocked.len()];
        let in_rows = apart.chunks_mut(self.columns.max(1));
        for (apart, blocked) in in_rows.zip(self.blocked.chunks(self.columns.max(1))) {
            let mut last = far;
            for (apart, is_blocked) in apart.iter_mut().zip(blocked) {
                last = if *is_blocked {
                    0
                } else {
                    last.saturating_add(1)
                };
                *apart = last;
            }
            last = far;
            for (apart, is_blocked) in apart.iter_mut().zip(blocked).rev() {
                last = if *is_blocked {
                    0
                } else {
                    last.saturating_add(1)
                };
                *apart = last.min(*apart);
            }
        }
        let mut blocked = self.blocked.clone();
        let mut rows = 0;
        while rows < self.rows && reach(rows) > 0 {
            let reach = reach(rows);
            for row in 0..self.rows - rows {
                let (low, high) = (row * self.columns, (row + rows) * self.columns);
                for column in 0..self.columns {
                    blocked[low + column] |= apart[high + column] <= reach;
                    blocked[high + column] |= apart[low + column] <= reach;
                }
            }
            rows += 1;
        }
        Self {
            blocked,
            corner: self.corner,
            ..*self
        }
    }
}

/// Points on the ground, with straight legs.
impl<T: Real> Space for Grid<T> {
    type Scalar = T;
    type State = Vector2<T>;

    fn distance(&self, from: &Vector2<T>, to: &Vector2<T>) -> T {
        (to - from).norm()
    }

    fn between(&self, from: &Vector2<T>, to: &Vector2<T>, part: T) -> Vector2<T> {
        from + (to - from) * part
    }

    /// Looks at every cell that the leg touches, so it cannot slip through between two of them.
    fn is_clear(&self, from: &Vector2<T>, to: &Vector2<T>) -> bool {
        if self.cell(from).is_none() || self.cell(to).is_none() {
            return false;
        }
        let (from, to) = (
            (from - self.corner) / self.size,
            (to - self.corner) / self.size,
        );
        // Rounding must not hide a cell that it touches.
        let margin = T::epsilon() * real((8 * (self.columns + self.rows)) as f64);
        let cells = |a: T, b: T, count: usize| {
            let (low, high) = (RealField::min(a, b) - margin, RealField::max(a, b) + margin);
            let first = RealField::max(low, T::zero()).to_usize().unwrap_or(0);
            let last = high.to_usize().unwrap_or(0);
            first..=last.min(count - 1)
        };
        let way = to - from;
        cells(from[1], to[1], self.rows).all(|row| {
            // The part of the leg that is in this row.
            let (low, high) = (
                real::<T>(row as f64) - margin,
                real::<T>(row as f64 + 1.0) + margin,
            );
            let part = |y: T| {
                let part = (y - from[1]) / way[1];
                RealField::max(RealField::min(part, T::one()), T::zero())
            };
            let (a, b) = if way[1] == T::zero() {
                (T::zero(), T::one())
            } else {
                (part(low), part(high))
            };
            let (a, b) = (from[0] + way[0] * a, from[0] + way[0] * b);
            cells(a, b, self.columns).all(|column| self.is_free([column, row]))
        })
    }

    fn sample(&self, mut random: impl FnMut() -> T) -> Vector2<T> {
        let mut along = |count: usize| random() * real(count as f64) * self.size;
        let place = Vector2::new(along(self.columns), along(self.rows));
        self.corner + place
    }
}
