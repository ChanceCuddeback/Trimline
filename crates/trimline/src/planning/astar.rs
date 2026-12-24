use alloc::{collections::BinaryHeap, vec::Vec};
use core::{cmp::Reverse, task::Poll};

use nalgebra::Vector2;
use skeg::{Anytime, Controller, Elapsed, real::Real};

use super::{Grid, Query, Route, Space};

/// How long a step to a neighbor and a diagonal one are. The ratio is √2 up to 0.001 %, and whole numbers add up exactly.
const STRAIGHT: u32 = 169;
const DIAGONAL: u32 = 239;

/// How many cells one portion looks at.
const PORTION: usize = 32;

/// All neighbors, as columns and rows.
const MOVES: [(isize, isize); 8] = [
    (1, 0),
    (0, 1),
    (-1, 0),
    (0, -1),
    (1, 1),
    (-1, 1),
    (-1, -1),
    (1, -1),
];

/// Finds the shortest way on a [`Grid`].
///
/// It goes from cell to cell, to any of the 8 neighbors. It does not cut corners: a diagonal step needs both cells next to it to be free. So all legs stay in free
/// cells, and with an [inflated](Grid::inflated) grid, a round robot touches nothing.
///
/// The result is the shortest of these ways, to within 0.001 %. A way in any direction can be up to 8 % shorter, so [`shorten`](super::shorten) it.
///
/// [`begin`](Anytime::begin) says `false` if the start or the goal is blocked or outside. It clears a table of the size of the grid. Then each portion looks at up
/// to 32 cells, and in the end the answer is `None` if there is no way. The memory is 5 bytes per cell, and up to about 100 for each cell that it looks at.
#[derive(Clone, Debug)]
#[doc(alias = "Dijkstra")]
pub struct AStar<T> {
    grid: Grid<T>,
    /// How far each cell is from the start, as far as it is known.
    lengths: Vec<u32>,
    /// The move that led to each cell.
    moves: Vec<u8>,
    /// What to look at next: the length over this cell, what is left of it, and the cell.
    open: BinaryHeap<Reverse<(u32, u32, usize)>>,
    search: Option<Search<T>>,
}

#[derive(Clone, Debug)]
struct Search<T> {
    query: Query<Vector2<T>>,
    start: usize,
    goal: usize,
    /// The cell that is closest to the goal so far: what is left at least, its length, and the cell.
    nearest: (u32, u32, usize),
    is_late: bool,
}

impl<T: Real> AStar<T> {
    /// Looks for ways on this map. For another map, make a new one.
    #[must_use]
    pub const fn new(grid: Grid<T>) -> Self {
        Self {
            grid,
            lengths: Vec::new(),
            moves: Vec::new(),
            open: BinaryHeap::new(),
            search: None,
        }
    }

    /// The map.
    #[must_use]
    pub const fn grid(&self) -> &Grid<T> {
        &self.grid
    }

    /// The length to another cell if nothing was in the way.
    fn at_least(&self, from: usize, to: usize) -> u32 {
        let [columns, _] = self.grid.shape();
        let apart = |a: usize, b: usize| a.abs_diff(b) as u32;
        let (x, y) = (
            apart(from % columns, to % columns),
            apart(from / columns, to / columns),
        );
        x.min(y) * DIAGONAL + (x.max(y) - x.min(y)) * STRAIGHT
    }

    /// The cell that this move leads to, if it is allowed.
    fn neighbor(&self, cell: usize, (right, up): (isize, isize)) -> Option<usize> {
        let [columns, _] = self.grid.shape();
        let (column, row) = (cell % columns, cell / columns);
        let to = |right, up| {
            let to = [
                column.checked_add_signed(right)?,
                row.checked_add_signed(up)?,
            ];
            self.grid.is_free(to).then_some(to[1] * columns + to[0])
        };
        let there = to(right, up)?;
        if right != 0 && up != 0 {
            // Not across a corner.
            to(right, 0)?;
            to(0, up)?;
        }
        Some(there)
    }

    /// The way that led to a cell.
    fn route(&self, search: &Search<T>, end: usize) -> Route<Vector2<T>, T> {
        let [columns, _] = self.grid.shape();
        let is_complete = end == search.goal;
        let mut points = Vec::new();
        if is_complete {
            points.push(search.query.to);
        } else if end != search.start {
            points.push(self.grid.center([end % columns, end / columns]));
        }
        let mut cell = end;
        while cell != search.start {
            let (right, up) = MOVES[usize::from(self.moves[cell])];
            cell = cell
                .wrapping_add_signed(-right)
                .wrapping_sub(columns.wrapping_mul(up.cast_unsigned()));
            if cell != search.start {
                points.push(self.grid.center([cell % columns, cell / columns]));
            }
        }
        points.push(search.query.from);
        points.reverse();
        let legs = points.windows(2);
        let length = legs.fold(T::zero(), |sum, leg| {
            sum + self.grid.distance(&leg[0], &leg[1])
        });
        Route {
            points,
            length,
            is_complete,
        }
    }
}

impl<T: Real> Controller for AStar<T> {
    type Scalar = T;
    type Input = Query<Vector2<T>>;
    type Output = Route<Vector2<T>, T>;
    /// It remembers nothing from one search to the next.
    type State = ();

    fn step(&mut self, input: &Self::Input, time: Elapsed<T>) -> Option<Self::Output> {
        self.begin(input, time).then(|| self.finish()).flatten()
    }

    fn state(&self) {}

    fn restore(&mut self, (): ()) {}
}

impl<T: Real> Anytime for AStar<T> {
    fn begin(&mut self, input: &Self::Input, time: Elapsed<T>) -> bool {
        let [columns, rows] = self.grid.shape();
        let free = |point| {
            let cell = self
                .grid
                .cell(point)
                .filter(|cell| self.grid.is_free(*cell));
            cell.map(|[column, row]| row * columns + column)
        };
        let (Some(start), Some(goal)) = (free(&input.from), free(&input.to)) else {
            return false;
        };
        if !time.is_valid() {
            return false;
        }
        self.lengths.clear();
        self.lengths.resize(columns * rows, u32::MAX);
        self.moves.resize(columns * rows, 0);
        self.open.clear();

        let left = self.at_least(start, goal);
        self.lengths[start] = 0;
        self.open.push(Reverse((left, left, start)));
        self.search = Some(Search {
            query: *input,
            start,
            goal,
            nearest: (left, 0, start),
            is_late: false,
        });
        true
    }

    fn advance(&mut self) -> Poll<Option<Self::Output>> {
        let Some(mut search) = self.search.take() else {
            return Poll::Ready(None);
        };
        if search.is_late {
            return Poll::Ready(Some(self.route(&search, search.nearest.2)));
        }
        for _ in 0..PORTION {
            let Some(Reverse((total, left, cell))) = self.open.pop() else {
                return Poll::Ready(None);
            };
            let length = self.lengths[cell];
            // A shorter way to it was found in the meantime.
            if total > length + left {
                continue;
            }
            search.nearest = search.nearest.min((left, length, cell));
            if cell == search.goal {
                return Poll::Ready(Some(self.route(&search, cell)));
            }
            for (number, direction) in (0..).zip(MOVES) {
                let Some(next) = self.neighbor(cell, direction) else {
                    continue;
                };
                let is_straight = direction.0 == 0 || direction.1 == 0;
                let length = length + if is_straight { STRAIGHT } else { DIAGONAL };
                if length < self.lengths[next] {
                    self.lengths[next] = length;
                    self.moves[next] = number;
                    let left = self.at_least(next, search.goal);
                    self.open.push(Reverse((length + left, left, next)));
                }
            }
        }
        self.search = Some(search);
        Poll::Pending
    }

    fn wrap_up(&mut self) {
        if let Some(search) = &mut self.search {
            search.is_late = true;
        }
    }
}
