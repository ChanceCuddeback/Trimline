//! Planners against brute force and geometry.
#![cfg(feature = "alloc")]

mod common;

use std::f64::consts::SQRT_2;
use std::task::Poll;

use common::Rng;
use skeg::{
    Anytime, Controller, Elapsed,
    real::{Real, real},
};
use trimline::{
    Heading, PlanarPose,
    guidance::Path,
    nalgebra::Vector2,
    planning::{AStar, Grid, NoWay, Query, Route, RrtStar, Space, shorten},
};

const NOW: Elapsed<f64> = Elapsed {
    since_last: 0.0,
    give_or_take: 0.0,
};

fn some_grid<T: Real>(rng: &mut Rng, columns: usize, rows: usize, blocked: f64) -> Grid<T> {
    let corner = Vector2::new(real(-1.0), real(2.0));
    Grid::from_fn(columns, rows, real(0.25), corner, |_, _| {
        rng.uniform() < blocked
    })
}

/// The shortest way from one cell to all others, in cells. It tries all steps until nothing gets shorter.
fn brute_force<T: Real>(grid: &Grid<T>, start: [usize; 2]) -> Vec<Vec<f64>> {
    let [columns, rows] = grid.shape();
    let mut lengths = vec![vec![f64::INFINITY; columns]; rows];
    lengths[start[1]][start[0]] = 0.0;
    loop {
        let mut is_done = true;
        for (row, column) in (0..rows).flat_map(|row| (0..columns).map(move |c| (row, c))) {
            let near = |at: usize, count: usize| at.saturating_sub(1)..(at + 2).min(count);
            let next = near(row, rows).flat_map(|r| near(column, columns).map(move |c| (r, c)));
            for (r, c) in next {
                // All four around the corner, or both of a straight step.
                let around = [[column, row], [c, r], [column, r], [c, row]];
                if !around.iter().all(|cell| grid.is_free(*cell)) {
                    continue;
                }
                let step = if r != row && c != column { SQRT_2 } else { 1.0 };
                let length = lengths[r][c] + step;
                if length < lengths[row][column] - 1e-9 {
                    lengths[row][column] = length;
                    is_done = false;
                }
            }
        }
        if is_done {
            return lengths;
        }
    }
}

fn check_a_star<T: Real + Into<f64>>(digits: f64) {
    let mut rng = Rng(41);
    let (mut found, mut none) = (0, 0);
    for i in 0..600 {
        let grid = some_grid::<T>(&mut rng, 24, 17, 0.1 + 0.0006 * f64::from(i));
        let mut any = || {
            let cell = [
                (rng.uniform() * 24.0) as usize,
                (rng.uniform() * 17.0) as usize,
            ];
            (cell, grid.center(cell))
        };
        let ((start, from), (goal, to)) = (any(), any());
        let mut planner = AStar::new(grid.clone());
        let route = planner.step(&Query { from, to }, Elapsed::seconds(real(0.0)));
        if !grid.is_free(start) || !grid.is_free(goal) {
            assert_eq!(route, None);
            let expected = if grid.is_free(start) {
                NoWay::GoalBlocked
            } else {
                NoWay::StartBlocked
            };
            assert_eq!(planner.problem(), Some(expected));
            continue;
        }
        let right = brute_force(&grid, start)[goal[1]][goal[0]];
        let Some(route) = route else {
            assert!(right.is_infinite());
            none += 1;
            continue;
        };
        found += 1;
        assert!(route.is_complete);
        let length: f64 = route.length.into();
        assert!((length / 0.25 - right).abs() < digits, "{length} {right}");
        let ends = (route.points[0], *route.points.last().unwrap());
        assert_eq!(ends, (from, to));
        let is_clear = |leg: &[Vector2<T>]| grid.is_clear(&leg[0], &leg[1]);
        assert!(route.points.windows(2).all(is_clear));
    }
    assert!(found > 150 && none > 30, "{found} {none}");
}

#[test]
fn a_star_is_as_short_as_brute_force_and_finds_nothing_where_nothing_is() {
    check_a_star::<f64>(1e-9);
    check_a_star::<f32>(1e-4);
}

/// The shortest way over middles of cells between any two points, not only between middles.
fn shortest_between(grid: &Grid<f64>, from: Vector2<f64>, to: Vector2<f64>) -> f64 {
    let (start, goal) = (grid.cell(&from).unwrap(), grid.cell(&to).unwrap());
    // All four around the corner, or both of a straight step.
    let is_step = |a: [usize; 2], b: [usize; 2]| {
        let is_next = a[0].abs_diff(b[0]) <= 1 && a[1].abs_diff(b[1]) <= 1;
        is_next
            && [a, b, [a[0], b[1]], [b[0], a[1]]]
                .iter()
                .all(|cell| grid.is_free(*cell))
    };
    if is_step(start, goal) {
        return (to - from).norm();
    }
    let [columns, rows] = grid.shape();
    let mut best = f64::INFINITY;
    for first in (0..rows).flat_map(|row| (0..columns).map(move |column| [column, row])) {
        if !is_step(start, first) {
            continue;
        }
        let lengths = brute_force(grid, first);
        for last in (0..rows).flat_map(|row| (0..columns).map(move |column| [column, row])) {
            if is_step(last, goal) {
                let legs = (grid.center(first) - from).norm() + (to - grid.center(last)).norm();
                best = best.min(legs + lengths[last[1]][last[0]] * 0.25);
            }
        }
    }
    best
}

#[test]
fn a_star_counts_the_first_and_the_last_leg_as_they_are() {
    let mut rng = Rng(46);
    let mut found = 0;
    for i in 0..1500 {
        let grid = some_grid::<f64>(&mut rng, 9, 7, 0.1 + 0.0002 * f64::from(i));
        let mut any = || grid.sample(|| rng.uniform());
        let (from, to) = (any(), any());
        let Some(route) = AStar::new(grid.clone()).step(&Query { from, to }, NOW) else {
            continue;
        };
        found += 1;
        let right = shortest_between(&grid, from, to);
        // Up to 2 % of a cell, because it rounds these two.
        let off = route.length - right;
        assert!(
            off > -1e-9 && off < 0.25 * 0.02 + right * 1e-5,
            "{off} {right}"
        );
    }
    assert!(found > 700, "{found}");

    // Close to the upper edge of its cell, the way over the block is shorter than the one below it.
    let block = Grid::from_fn(7, 5, 0.5, Vector2::zeros(), |x, y| {
        x == 3 && (1..=3).contains(&y)
    });
    let (from, to) = (Vector2::new(0.25, 1.49), Vector2::new(3.25, 1.49));
    let route = AStar::new(block).step(&Query { from, to }, NOW).unwrap();
    assert!((route.length - 3.541).abs() < 1e-3, "{}", route.length);
}

#[test]
fn a_star_starts_and_ends_exactly_where_it_should() {
    let mut rng = Rng(42);
    for _ in 0..300 {
        let grid = some_grid::<f64>(&mut rng, 20, 20, 0.2);
        let mut any = || grid.sample(|| rng.uniform());
        let query = Query {
            from: any(),
            to: any(),
        };
        let mut planner = AStar::new(grid.clone());
        let Some(route) = planner.step(&query, NOW) else {
            continue;
        };
        assert_eq!(route.points[0], query.from);
        assert_eq!(*route.points.last().unwrap(), query.to);
        for leg in route.points.windows(2) {
            assert!((0..=50).all(|i| {
                let place = grid.between(&leg[0], &leg[1], f64::from(i) / 50.0);
                grid.cell(&place).is_some_and(|cell| grid.is_free(cell))
            }));
        }
    }
}

#[test]
fn a_star_stops_early_with_what_it_has() {
    // A long wall with a gap at its far end.
    let grid = Grid::from_fn(100, 100, 1.0, Vector2::zeros(), |x, y| x == 50 && y < 99);
    let mut planner = AStar::new(grid);
    let query = Query {
        from: Vector2::new(2.5, 2.5),
        to: Vector2::new(97.5, 2.5),
    };
    assert!(planner.begin(&query, NOW));
    for _ in 0..10 {
        assert_eq!(planner.advance(), Poll::Pending);
    }
    let mut late = planner.clone();
    late.wrap_up();
    let Poll::Ready(Some(route)) = late.advance() else {
        panic!("it should be ready");
    };
    // It got to the wall, which is the closest that it can be.
    assert!(!route.is_complete);
    assert_eq!(route.points.last(), Some(&Vector2::new(49.5, 2.5)));
    assert!((route.length - 47.0).abs() < 1e-12);
    // In portions it finds the same as at once.
    let all = planner.finish();
    assert!(all.as_ref().is_some_and(|route| route.is_complete));
    assert_eq!(all, planner.step(&query, NOW));
    assert_eq!(planner.problem(), None);
    assert_eq!(planner.advance(), Poll::Ready(None));
    // Stopped before it began to look.
    assert!(planner.begin(&query, NOW));
    planner.wrap_up();
    let route = planner.finish().unwrap();
    assert_eq!((route.points, route.length), (vec![query.from], 0.0));
}

/// A refused question must not get the answer to an older one.
fn forgets<X: Clone, P>(mut planner: P, good: &Query<X>, bad: &[Query<X>])
where
    P: Anytime<Scalar = f64, Input = Query<X>, Output = Route<X, f64>>,
{
    let never = Elapsed::seconds(-1.0);
    let bad = bad.iter().map(|query| (query, NOW));
    for (query, time) in bad.chain([(good, never)]) {
        assert!(planner.begin(good, NOW));
        assert!(planner.advance().is_pending());
        assert!(!planner.begin(query, time));
        assert!(planner.finish().is_none());
    }
}

#[test]
fn a_refused_question_ends_the_last_search() {
    let wall = Grid::from_fn(60, 60, 1.0, Vector2::zeros(), |x, y| x == 30 && y < 59);
    let to = |x, y| Query {
        from: Vector2::new(1.5, 1.5),
        to: Vector2::new(x, y),
    };
    let bad = [to(30.5, 2.5), to(100.0, 1.0), to(f64::NAN, 1.0)];
    forgets(AStar::new(wall.clone()), &to(50.5, 1.5), &bad);
    forgets(RrtStar::new(wall, 5.0, 50, 1), &to(50.5, 1.5), &bad);
}

/// The distance between two cells, in cells.
fn gap(a: [usize; 2], b: [usize; 2]) -> f64 {
    let gap = |i: usize| (a[i].abs_diff(b[i]) as f64 - 1.0).max(0.0);
    gap(0).hypot(gap(1))
}

#[test]
fn a_wider_map_keeps_exactly_the_distance() {
    let mut rng = Rng(43);
    for radius in [0.0, 0.01, 0.25, 0.3, 0.5, 0.6, 0.8, 1.3] {
        let grid = some_grid::<f64>(&mut rng, 25, 18, 0.02);
        let wide = grid.inflated(radius);
        assert_eq!(
            (wide.shape(), wide.center([0, 0])),
            ([25, 18], grid.center([0, 0]))
        );
        let cells = || (0..25).flat_map(|column| (0..18).map(move |row| [column, row]));
        for cell in cells() {
            let too_close = cells()
                .filter(|other| !grid.is_free(*other))
                .any(|other| other == cell || gap(cell, other) * 0.25 < radius);
            assert_eq!(wide.is_free(cell), !too_close, "{radius} {cell:?}");
        }
    }
}

#[test]
fn a_robot_larger_than_the_room_fits_nowhere() {
    let room = Grid::from_fn(8, 5, 0.1_f32, Vector2::zeros(), |x, y| (x, y) == (0, 0));
    for radius in [2.0, 1e9, 1e18, f32::MAX] {
        let wide = room.inflated(radius);
        assert!((0..40).all(|i| !wide.is_free([i % 8, i / 8])), "{radius}");
    }
    let empty = Grid::from_fn(8, 5, 0.1_f32, Vector2::zeros(), |_, _| false);
    assert_eq!(empty.inflated(0.3), empty);
}

/// Whether a leg touches a square, by clipping it at all four sides.
fn touches(from: Vector2<f64>, to: Vector2<f64>, middle: Vector2<f64>, half: f64) -> bool {
    let (mut first, mut last) = (0.0_f64, 1.0_f64);
    for i in 0..2 {
        let (start, way) = (from[i] - middle[i], to[i] - from[i]);
        if way == 0.0 {
            if start.abs() > half {
                return false;
            }
        } else {
            let (a, b) = ((-half - start) / way, (half - start) / way);
            first = first.max(a.min(b));
            last = last.min(a.max(b));
        }
    }
    first <= last
}

fn check_legs<T: Real + Into<f64>>(slack: f64) {
    let mut rng = Rng(44);
    let mut clear = 0;
    for i in 0..4000 {
        let grid = some_grid::<T>(&mut rng, 9, 12, 0.06);
        let mut end = || {
            let place = grid.sample(|| real(rng.uniform()));
            // Some legs go through corners, or along edges.
            let round = |x: T| real::<T>((x.into() * 4.0).round() / 4.0);
            if i % 2 == 0 { place } else { place.map(round) }
        };
        let (from, to) = (end(), end());
        if grid.cell(&from).is_none() || grid.cell(&to).is_none() {
            assert!(!grid.is_clear(&from, &to));
            continue;
        }
        let (a, b) = (from.map(Into::into), to.map(Into::into));
        let blocked = |half: f64| {
            (0..9)
                .flat_map(|column| (0..12).map(move |row| [column, row]))
                .filter(|cell| !grid.is_free(*cell))
                .any(|cell| touches(a, b, grid.center(cell).map(Into::into), half))
        };
        let is_clear = grid.is_clear(&from, &to);
        // Only rounding may make a difference, and only to the safe side.
        if is_clear {
            assert!(!blocked(0.125 - 1e-9), "{a} {b}");
            clear += 1;
        } else {
            assert!(blocked(0.125 + slack), "{a} {b}");
        }
    }
    assert!(clear > 1000 && clear < 3500, "{clear}");
}

#[test]
fn a_leg_is_clear_if_it_touches_no_blocked_cell() {
    check_legs::<f64>(1e-9);
    check_legs::<f32>(1e-4);
}

/// A leg through the corner of a blocked cell touches it, wherever rounding puts that corner.
#[test]
fn a_corner_counts_as_touched() {
    fn check<T: Real>(size: f64) {
        let corner = Vector2::new(real(-3.3), real(0.7));
        for k in 0..60 {
            let one = |x: usize, y: usize| x == k + k % 2 && y == k + 1 - k % 2;
            let grid = Grid::<T>::from_fn(62, 62, real(size), corner, one);
            for reach in 0..=k.min(60 - k) {
                let (a, b) = ([k - reach; 2], [k + 1 + reach; 2]);
                assert!(
                    !grid.is_clear(&grid.center(a), &grid.center(b)),
                    "{k} {reach}"
                );
            }
        }
    }
    for size in [0.1, 0.07, 1.0 / 3.0] {
        check::<f32>(size);
        check::<f64>(size);
    }
}

/// A square of 10 by 10 around a disk with radius 2 in its middle.
#[derive(Clone, Debug)]
struct Disk;

impl Space for Disk {
    type Scalar = f64;
    type State = Vector2<f64>;

    fn distance(&self, from: &Vector2<f64>, to: &Vector2<f64>) -> f64 {
        (to - from).norm()
    }

    fn between(&self, from: &Vector2<f64>, to: &Vector2<f64>, part: f64) -> Vector2<f64> {
        from.lerp(to, part)
    }

    fn is_clear(&self, from: &Vector2<f64>, to: &Vector2<f64>) -> bool {
        let way = to - from;
        let part = -from.dot(&way) / way.norm_squared().max(1e-300);
        (from + way * part.clamp(0.0, 1.0)).norm() >= 2.0
    }

    fn sample(&self, mut random: impl FnMut() -> f64) -> Vector2<f64> {
        Vector2::new(random() * 10.0 - 5.0, random() * 10.0 - 5.0)
    }
}

/// Along two tangents and a part of the circle.
fn around_the_disk() -> f64 {
    let tangent = (4.0_f64 * 4.0 - 2.0 * 2.0).sqrt();
    let arc = std::f64::consts::PI - 2.0 * (2.0_f64 / 4.0).acos();
    2.0 * tangent + 2.0 * arc
}

fn legs<P: Space<Scalar = f64>>(space: &P, points: &[P::State]) -> f64 {
    points
        .windows(2)
        .map(|leg| {
            assert!(space.is_clear(&leg[0], &leg[1]));
            space.distance(&leg[0], &leg[1])
        })
        .sum()
}

#[test]
fn random_places_lead_to_the_shortest_way_around_a_disk() {
    let right = around_the_disk();
    let query = Query {
        from: Vector2::new(-4.0, 0.0),
        to: Vector2::new(4.0, 0.0),
    };
    let mut mean = [0.0; 3];
    for seed in 0..5 {
        for (mean, tries) in mean.iter_mut().zip([200, 1000, 5000]) {
            let mut planner = RrtStar::new(Disk, 1.0, tries, seed);
            let route = planner.step(&query, NOW).unwrap();
            assert!(route.is_complete);
            let ends = (route.points[0], *route.points.last().unwrap());
            assert_eq!(ends, (query.from, query.to));
            assert!((legs(&Disk, &route.points) - route.length).abs() < 1e-9);
            assert!(route.length > right);
            *mean += route.length / right / 5.0;
            let short = shorten(&Disk, &route.points);
            assert!(legs(&Disk, &short) <= route.length * (1.0 + 1e-12));
        }
    }
    println!("longer than the shortest way: {mean:?}");
    assert!(
        mean[0] < 1.05 && mean[1] < 1.015 && mean[2] < 1.006,
        "{mean:?}"
    );
    assert!(mean[0] > mean[1] && mean[1] > mean[2]);
}

#[test]
fn the_same_seed_gives_the_same_way() {
    let query = Query {
        from: Vector2::new(-4.0, 1.0),
        to: Vector2::new(4.0, -1.0),
    };
    let mut planner = RrtStar::new(Disk, 1.0, 500, 7);
    let first = planner.step(&query, NOW);
    assert!(planner.begin(&query, NOW));
    let mut portions = 0;
    let second = loop {
        match planner.advance() {
            Poll::Ready(route) => break route,
            Poll::Pending => portions += 1,
        }
    };
    assert_eq!((portions, &second), (500, &first));
    let other = RrtStar::new(Disk, 1.0, 500, 8).step(&query, NOW);
    assert_ne!(other, first);
}

#[test]
fn random_places_find_no_way_where_none_is() {
    let wall = Grid::from_fn(20, 10, 0.5, Vector2::zeros(), |column, _| column == 10);
    let mut planner = RrtStar::new(wall, 1.0, 1000, 1);
    let (from, to) = (Vector2::new(1.0, 2.0), Vector2::new(9.0, 2.0));
    let route = planner.step(&Query { from, to }, NOW).unwrap();
    assert!(!route.is_complete);
    // As close as it can get, up to the last bit.
    let end = route.points.last().unwrap();
    assert!((end - Vector2::new(5.0, 2.0)).norm() < 0.3, "{end}");
    legs(planner.space(), &route.points);
    // Out of the wall there is nothing to begin with.
    let inside = Vector2::new(5.2, 2.0);
    let nowhere = Vector2::new(f64::NAN, 0.0);
    for (from, to, problem) in [
        (inside, to, NoWay::StartBlocked),
        (from, inside, NoWay::GoalBlocked),
        (nowhere, to, NoWay::Nonsense),
    ] {
        assert_eq!(planner.step(&Query { from, to }, NOW), None);
        assert_eq!(planner.problem(), Some(problem));
    }
    // And straight on if nothing is in the way.
    let to = Vector2::new(2.5, 4.0);
    let route = planner.step(&Query { from, to }, NOW).unwrap();
    assert_eq!((route.points, route.length), (vec![from, to], 2.5));
    assert_eq!(planner.problem(), None);
}

/// A car that cannot drive backward, among the same obstacles. The way there is not as long as the way back.
#[derive(Debug)]
struct Car;

impl Car {
    fn path(from: &PlanarPose<f64>, to: &PlanarPose<f64>) -> Path<f64, 3> {
        Path::dubins(from, to, 0.5).unwrap()
    }
}

impl Space for Car {
    type Scalar = f64;
    type State = PlanarPose<f64>;

    fn distance(&self, from: &PlanarPose<f64>, to: &PlanarPose<f64>) -> f64 {
        Self::path(from, to).length()
    }

    fn between(&self, from: &PlanarPose<f64>, to: &PlanarPose<f64>, part: f64) -> PlanarPose<f64> {
        let path = Self::path(from, to);
        path.pose_at(path.length() * part)
    }

    fn is_clear(&self, from: &PlanarPose<f64>, to: &PlanarPose<f64>) -> bool {
        Self::path(from, to).closest(&Vector2::zeros()).distance >= 2.0
    }

    fn sample(&self, mut random: impl FnMut() -> f64) -> PlanarPose<f64> {
        let place = Vector2::new(random() * 10.0 - 5.0, random() * 10.0 - 5.0);
        PlanarPose::new(place, Heading::exp(random() * std::f64::consts::TAU))
    }
}

#[test]
fn a_car_finds_a_way_that_it_can_drive() {
    let query = Query {
        from: PlanarPose::new(Vector2::new(-4.0, 0.0), Heading::identity()),
        to: PlanarPose::new(Vector2::new(4.0, 0.0), Heading::identity()),
    };
    let route = RrtStar::new(Car, 2.0, 1500, 3).step(&query, NOW).unwrap();
    assert!(route.is_complete);
    assert!((legs(&Car, &route.points) - route.length).abs() < 1e-9);
    // It cannot be shorter than for something that turns on the spot.
    let ratio = route.length / around_the_disk();
    println!("a car needs {ratio} times as much");
    assert!(ratio > 1.0 && ratio < 1.25, "{ratio}");
}

/// Distances that cannot be: everything to the left is less than nothing away.
struct Nonsense;

impl Space for Nonsense {
    type Scalar = f64;
    type State = Vector2<f64>;

    fn distance(&self, from: &Vector2<f64>, to: &Vector2<f64>) -> f64 {
        if to[0] < from[0] {
            -1.0
        } else {
            (to - from).norm()
        }
    }

    fn between(&self, from: &Vector2<f64>, to: &Vector2<f64>, part: f64) -> Vector2<f64> {
        from.lerp(to, part)
    }

    fn is_clear(&self, from: &Vector2<f64>, to: &Vector2<f64>) -> bool {
        Disk.is_clear(from, to)
    }

    fn sample(&self, random: impl FnMut() -> f64) -> Vector2<f64> {
        Disk.sample(random)
    }
}

#[test]
fn a_wrong_distance_does_not_make_it_run_in_circles() {
    let (from, to) = (Vector2::new(-4.0, 0.0), Vector2::new(4.0, 0.0));
    let mut planner = RrtStar::new(Nonsense, 1.0, 1000, 1);
    let route = planner.step(&Query { from, to }, NOW).unwrap();
    legs(&Disk, &route.points);
}

/// The shortest of all ways that leave out some points.
fn all_choices(grid: &Grid<f64>, points: &[Vector2<f64>]) -> f64 {
    let inner = points.len() - 2;
    (0..1_u32 << inner)
        .filter_map(|choice| {
            let is_kept = |i: usize| i == 0 || i == inner + 1 || choice >> (i - 1) & 1 == 1;
            let kept: Vec<usize> = (0..points.len()).filter(|i| is_kept(*i)).collect();
            kept.windows(2).try_fold(0.0, |sum, leg| {
                let (a, b) = (&points[leg[0]], &points[leg[1]]);
                (leg[1] == leg[0] + 1 || grid.is_clear(a, b)).then(|| sum + (b - a).norm())
            })
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_shortened_way_is_the_best_choice_of_points() {
    let mut rng = Rng(45);
    let mut checked = 0;
    while checked < 100 {
        let grid = some_grid::<f64>(&mut rng, 10, 10, 0.25);
        let mut any = || grid.sample(|| rng.uniform());
        let (from, to) = (any(), any());
        let Some(Route { points, .. }) = AStar::new(grid.clone()).step(&Query { from, to }, NOW)
        else {
            continue;
        };
        if points.len() < 4 || points.len() > 12 {
            continue;
        }
        checked += 1;
        let short = shorten(&grid, &points);
        assert_eq!((short[0], *short.last().unwrap()), (from, to));
        let length = short
            .windows(2)
            .map(|leg| (leg[1] - leg[0]).norm())
            .sum::<f64>();
        assert!((length - all_choices(&grid, &points)).abs() < 1e-9);
    }
    // Points on a line are not needed, in single precision too.
    let empty = Grid::from_fn(50, 50, 0.1_f32, Vector2::zeros(), |_, _| false);
    let line: Vec<_> = (0..50).map(|i| empty.center([i, i])).collect();
    assert_eq!(shorten(&empty, &line), [line[0], line[49]]);
    assert_eq!(shorten(&empty, &line[..1]), line[..1]);
    assert_eq!(shorten(&empty, &[]).len(), 0);
}
