use alloc::{collections::BinaryHeap, vec::Vec};
use core::{cmp::Reverse, task::Poll};

use nalgebra::Vector2;
use num_traits::float::FloatCore;
use skeg::{
    Anytime, Controller, Elapsed,
    real::{Real, real},
};

use super::{Grid, NoWay, Query, Route, Space};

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
/// It goes from the middle of a cell to that of any of the 8 neighbors, and starts and ends exactly at the points that you give. It does not cut corners: a diagonal step needs both cells next to it to be free. So all legs stay in free
/// cells, and with an [inflated](Grid::inflated) grid, a round robot touches nothing.
///
/// The result is the shortest of these ways, to within 0.001 % and 2 % of the size of a cell. A long way in any direction can be up to 8 % shorter, and between points
/// that are only a few cells apart it can be more. So [`shorten`](super::shorten) it.
///
/// [`begin`](Anytime::begin) says `false` if the start or the goal is blocked or outside, and [`problem`](Self::problem) which one. It clears a table of the size of the grid. Then each portion looks at up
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
    problem: Option<NoWay>,
}

#[derive(Clone, Debug)]
struct Search<T> {
    query: Query<Vector2<T>>,
    start: usize,
    goal: usize,
    /// How much shorter a way to the goal can be than one to the middle of its cell.
    saved: u32,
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
            problem: None,
        }
    }

    /// Why the last search found nothing. `None` if it found a way, or is not done yet.
    #[must_use]
    pub const fn problem(&self) -> Option<NoWay> {
        self.problem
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

    /// The length of a step from one cell to a neighbor. The first and the last one do not go from middle to middle.
    fn leg(&self, search: &Search<T>, from: usize, to: usize, is_straight: bool) -> u32 {
        if from == search.start || to == search.goal {
            let distance = self
                .grid
                .distance(&self.place(search, from), &self.place(search, to));
            let cells = distance / self.grid.size();
            // It is less than 3 cells, so it fits.
            let length = FloatCore::round(cells * real(f64::from(STRAIGHT)));
            length.to_u32().unwrap_or(DIAGONAL)
        } else if is_straight {
            STRAIGHT
        } else {
            DIAGONAL
        }
    }

    /// Where a way goes through a cell.
    fn place(&self, search: &Search<T>, cell: usize) -> Vector2<T> {
        let [columns, _] = self.grid.shape();
        if cell == search.start {
            search.query.from
        } else if cell == search.goal {
            search.query.to
        } else {
            self.grid.center([cell % columns, cell / columns])
        }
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
        if end == search.start && is_complete {
            points.push(search.query.to);
        }
        let mut cell = end;
        while cell != search.start {
            points.push(self.place(search, cell));
            let (right, up) = MOVES[usize::from(self.moves[cell])];
            cell = cell
                .wrapping_add_signed(-right)
                .wrapping_sub(columns.wrapping_mul(up.cast_unsigned()));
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
        self.search = None;
        self.problem = None;
        let [columns, rows] = self.grid.shape();
        let free = |point| {
            let cell = self
                .grid
                .cell(point)
                .filter(|cell| self.grid.is_free(*cell));
            cell.map(|[column, row]| row * columns + column)
        };
        let ends = if time.is_valid() {
            let start = free(&input.from).ok_or(NoWay::StartBlocked);
            start.and_then(|start| Ok((start, free(&input.to).ok_or(NoWay::GoalBlocked)?)))
        } else {
            Err(NoWay::Nonsense)
        };
        let (start, goal) = match ends {
            Ok(ends) => ends,
            Err(problem) => {
                self.problem = Some(problem);
                return false;
            }
        };
        self.lengths.clear();
        self.lengths.resize(columns * rows, u32::MAX);
        self.moves.resize(columns * rows, 0);
        self.open.clear();

        let left = self.at_least(start, goal);
        self.lengths[start] = 0;
        self.open.push(Reverse((left, left, start)));
        // All ways end with a step from a neighbor to the goal. Compared to one that ends in the middle of the cell, it is at most so much shorter.
        let middle = self.grid.center([goal % columns, goal / columns]);
        let off = (input.to - middle) / self.grid.size();
        let saved = MOVES.iter().map(|(right, up)| {
            let (x, y) = (real::<T>(*right as f64), real::<T>(*up as f64));
            let leg = (off - Vector2::new(x, y)).norm() * real(f64::from(STRAIGHT));
            let step = if *right == 0 || *up == 0 {
                STRAIGHT
            } else {
                DIAGONAL
            };
            step.saturating_sub(FloatCore::round(leg).to_u32().unwrap_or(0))
        });
        let saved = saved.max().unwrap_or(0);
        self.search = Some(Search {
            query: *input,
            start,
            goal,
            saved,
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
                self.problem = Some(NoWay::Unreachable);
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
                let length = length + self.leg(&search, cell, next, is_straight);
                if length < self.lengths[next] {
                    self.lengths[next] = length;
                    self.moves[next] = number;
                    // The ways to all other cells could still save something, so the goal has to wait for them. (The same number for each of them would not
                    // change their order, so it is enough to add it here.)
                    let left = if next == search.goal {
                        search.saved
                    } else {
                        self.at_least(next, search.goal)
                    };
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
