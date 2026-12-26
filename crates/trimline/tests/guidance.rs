//! Paths against geometry, and followers in a simulated world.

mod common;

use std::f64::consts::{FRAC_PI_2, PI, SQRT_2, TAU};

use common::Rng;
use skeg::{
    Controller, Elapsed,
    real::{Real, real},
};
use trimline::{
    Heading, Manifold, PlanarPose,
    guidance::{Drive, LegFollower, Pace, Path, PathError, PathFollower},
    nalgebra::{Vector2, Vector3},
};

fn pose(x: f64, y: f64, angle: f64) -> PlanarPose<f64> {
    PlanarPose::new(Vector2::new(x, y), Heading::exp(angle))
}

fn anywhere(rng: &mut Rng, size: f64) -> PlanarPose<f64> {
    let mut within = |size: f64| size * (2.0 * rng.uniform() - 1.0);
    pose(within(size), within(size), within(PI))
}

fn off(a: &PlanarPose<f64>, b: &PlanarPose<f64>) -> f64 {
    let turn: f64 = (a.heading.inverse() * b.heading).log();
    (a.position - b.position).norm() + turn.abs()
}

/// Up to four parts of any kind, some of them almost straight or almost a circle.
fn some_path(rng: &mut Rng) -> Path<f64, 4> {
    let mut path = Path::new(anywhere(rng, 3.0));
    for _ in 0..=(rng.uniform() * 4.0) as usize {
        let curvature = match (rng.uniform() * 5.0) as u32 {
            0 => 0.0,
            1 => 1e-7 * rng.normal(),
            _ => rng.normal(),
        };
        let length = if curvature.abs() > 0.1 {
            rng.uniform() * TAU / curvature.abs()
        } else {
            3.0 * rng.uniform()
        };
        path.push(length, curvature).unwrap();
    }
    path
}

#[test]
fn the_closest_point_is_the_closest_of_many() {
    let mut rng = Rng(31);
    for _ in 0..400 {
        let (path, point) = (some_path(&mut rng), anywhere(&mut rng, 6.0).position);
        let (a, b) = (rng.uniform(), rng.uniform());
        let window = (path.length() * a.min(b), path.length() * a.max(b));
        for (from, to) in [(0.0, path.length()), window] {
            let nearest = path.closest_between(&point, from, to);
            assert!(nearest.along >= from - 1e-12 && nearest.along <= to + 1e-12);
            let there = path.pose_at(nearest.along);
            assert!(off(&there, &nearest.pose) < 1e-9);
            assert!(((point - there.position).norm() - nearest.distance).abs() < 1e-12);
            let step = (to - from) / 2000.0;
            let least = (0..=2000)
                .map(|i| path.pose_at(from + f64::from(i) * step).position)
                .map(|place| (place - point).norm())
                .fold(f64::INFINITY, f64::min);
            assert!(nearest.distance < least + 1e-9);
            assert!(nearest.distance > least - step);
        }
    }
}

#[test]
fn corners_become_parts_of_circles() {
    let points = [(0.0, 0.0), (3.0, 0.0), (3.0, 0.0), (3.0, 4.0)];
    let points = points.map(|(x, y)| Vector2::new(x, y));
    let path = Path::<f64, 3>::through(&points, 1.0).unwrap();
    assert!((path.length() - (2.0 + FRAC_PI_2 + 3.0)).abs() < 1e-12);
    assert!(off(&path.end(), &pose(3.0, 4.0, FRAC_PI_2)) < 1e-12);
    let corner = path.closest(&points[1]);
    assert!((corner.distance - (SQRT_2 - 1.0)).abs() < 1e-12);
    assert!((corner.curvature - 1.0).abs() < 1e-12);
    // To the right it is the same in a mirror.
    let mirrored = points.map(|p| Vector2::new(p[0], -p[1]));
    let mirrored = Path::<f64, 3>::through(&mirrored, 1.0).unwrap();
    assert!(off(&mirrored.end(), &pose(3.0, -4.0, -FRAC_PI_2)) < 1e-12);

    // Two corners share the line in between.
    let stairs = [(0.0, 0.0), (2.0, 0.0), (2.0, 5.0), (9.0, 5.0)];
    let stairs = stairs.map(|(x, y)| Vector2::new(x, y));
    let path = Path::<f64, 5>::through(&stairs, 1.5).unwrap();
    assert!((path.length() - (14.0 - 4.0 * 1.5 + 1.5 * PI)).abs() < 1e-12);
    assert!(off(&path.end(), &pose(9.0, 5.0, 0.0)) < 1e-12);

    // As much room as there is, and a bit less.
    assert!(Path::<f64, 3>::through(&points, 3.0).is_ok());
    let no_room = |point| Err(PathError::NoRoom { point });
    assert_eq!(Path::<f64, 3>::through(&points, 3.001), no_room(2));
    // Only what comes after the second corner is too short.
    let hook = [(0.0, 0.0), (9.0, 0.0), (9.0, 9.0), (8.0, 9.0)];
    let hook = hook.map(|(x, y)| Vector2::new(x, y));
    assert_eq!(
        Path::<f64, 5>::through(&hook, 2.0),
        Err(PathError::NoRoom { point: 2 })
    );
    assert_eq!(
        Path::<f64, 5>::through(&hook, 5.0),
        Err(PathError::NoRoom { point: 2 })
    );
    assert_eq!(
        Path::<f64, 5>::through(&hook, 9.5),
        Err(PathError::NoRoom { point: 1 })
    );
    // Not enough parts, only one point, and turning around on the spot.
    assert_eq!(
        Path::<f64, 2>::through(&points, 1.0),
        Err(PathError::TooManyParts)
    );
    assert_eq!(
        Path::<f64, 3>::through(&points[1..3], 1.0),
        Err(PathError::TooFewPoints)
    );
    assert_eq!(
        Path::<f64, 3>::through(&points, f64::INFINITY),
        Err(PathError::Nonsense)
    );
    let back = [points[0], points[1], points[0]];
    assert_eq!(Path::<f64, 3>::through(&back, 0.1), no_room(1));
}

#[test]
fn a_path_takes_no_nonsense() {
    let mut path = Path::<f64, 1>::new(pose(1.0, 2.0, 0.0));
    let empty = path;
    for (length, curvature) in [(-1.0, 0.0), (f64::NAN, 0.0), (1.0, f64::NAN), (7.0, 1.0)] {
        assert_eq!(path.push(length, curvature), Err(PathError::Nonsense));
    }
    path.push(0.0, 1.0).unwrap();
    assert_eq!(path, empty);
    let nearest = path.closest(&Vector2::new(1.0, 5.0));
    assert!((nearest.distance - 3.0).abs() < 1e-15);
    path.push(TAU, 1.0).unwrap();
    assert_eq!(path.push(1.0, 0.0), Err(PathError::TooManyParts));
}

/// Some way that a car can drive, with bends of radius 1: its length, and where it ends.
fn some_drive(rng: &mut Rng) -> (f64, PlanarPose<f64>) {
    let (mut length, mut place) = (0.0, PlanarPose::identity());
    for i in 0..3 {
        let bend = f64::from((rng.uniform() * 3.0) as i32 - 1);
        // Short bends at the ends, and longer ones in the middle, because these are often the best way.
        let part = rng.uniform() * if i == 1 { TAU } else { 2.0 };
        length += part;
        place = place.plus(&Vector3::new(part, 0.0, part * bend));
    }
    (length, place)
}

#[test]
fn no_drive_is_shorter_than_that_of_dubins() {
    let mut rng = Rng(32);
    let mut equal = 0;
    for _ in 0..50_000 {
        let (length, seen) = some_drive(&mut rng);
        let (start, radius) = (anywhere(&mut rng, 5.0), 0.2 + 2.0 * rng.uniform());
        let goal = start * PlanarPose::new(seen.position * radius, seen.heading);
        let path = Path::dubins(&start, &goal, radius).unwrap();
        assert!(off(&path.end(), &goal) < 1e-9, "{seen:?} {path:?}");
        let ours = path.length() / radius;
        assert!(ours < length + 1e-6, "{ours} {length} {seen:?}");
        equal += u32::from((ours - length).abs() < 1e-6);
        for i in 0..=10 {
            let place = path.pose_at(path.length() * f64::from(i) / 10.0);
            let bend = path.closest(&place.position).curvature.abs();
            assert!(bend == 0.0 || (bend * radius - 1.0).abs() < 1e-12);
        }
    }
    // Many of the random ones are the best way, so the test is sharp.
    assert!(equal > 10_000, "{equal}");
}

#[test]
fn dubins_agrees_with_geometry() {
    let start = pose(0.0, 0.0, 0.0);
    for (x, y, angle, length) in [
        (0.0, 0.0, 0.0, 0.0),
        (5.0, 0.0, 0.0, 5.0),
        // One circle, half of one, and a way around.
        (0.0, 2.0, PI, PI),
        (1.0, 1.0, FRAC_PI_2, FRAC_PI_2),
        (0.0, 6.0, PI, PI + 4.0),
        // Turning around on the spot: 60° to one side, 300° to the other, and 60° again.
        (0.0, 0.0, PI, 7.0 * PI / 3.0),
        // Back by a bit. It has to go all the way around.
        (-0.01, 0.0, 0.0, TAU + 0.01),
    ] {
        let path = Path::dubins(&start, &pose(x, y, angle), 1.0).unwrap();
        let off = (path.length() - length).abs();
        assert!(off < 1e-9, "{x} {y} {angle}: {}", path.length());
    }
    // The same place in single precision, far away from the middle of the world.
    let here = PlanarPose::new(Vector2::new(123.4_f32, -567.8), Heading::exp(0.7));
    assert!(Path::dubins(&here, &here, 1.0).unwrap().length() < 1e-5);
    assert_eq!(Path::dubins(&here, &here, 0.0), Err(PathError::Nonsense));
    assert_eq!(
        Path::dubins(&here, &here, f32::NAN),
        Err(PathError::Nonsense)
    );
}

#[test]
fn dubins_works_in_single_precision() {
    let mut rng = Rng(33);
    let single = |x: &PlanarPose<f64>| {
        let angle: f64 = x.heading.log();
        PlanarPose::new(x.position.map(|x| x as f32), Heading::exp(angle as f32))
    };
    for _ in 0..20_000 {
        let (start, goal) = (anywhere(&mut rng, 10.0), anywhere(&mut rng, 10.0));
        let path = Path::dubins(&single(&start), &single(&goal), 1.5).unwrap();
        let end = path.end();
        assert!((end.position - single(&goal).position).norm() < 1e-4);
        let right = Path::dubins(&start, &goal, 1.5).unwrap().length();
        assert!((f64::from(path.length()) - right).abs() < 1e-3);

        // Ways where some parts have no length are the hardest, because rounding must not make a circle of them.
        let (length, goal) = some_drive(&mut rng);
        let start = single(&anywhere(&mut rng, 5.0));
        let path = Path::dubins(&start, &(start * single(&goal)), 1.0).unwrap();
        assert!(f64::from(path.length()) < length + 0.02, "{goal:?}");
    }
}

const PACE: Pace<f64> = Pace {
    speed: 1.0,
    lookahead: 0.8,
    braking: 0.5,
};

/// Drives for so many seconds. Its wheels take `delay` seconds to follow.
fn drive<const K: usize>(
    follower: &mut PathFollower<f64, K>,
    mut at: PlanarPose<f64>,
    seconds: f64,
    delay: f64,
    mut watch: impl FnMut(&PlanarPose<f64>, Drive<f64>),
) -> PlanarPose<f64> {
    let dt = 0.02;
    let (mut speed, mut turning) = (0.0, 0.0);
    for _ in 0..(seconds / dt) as usize {
        let drive = follower.step(&at, Elapsed::seconds(dt)).unwrap();
        watch(&at, drive);
        let keep = if delay > 0.0 {
            (-dt / delay).exp()
        } else {
            0.0
        };
        speed = keep * speed + (1.0 - keep) * drive.speed;
        turning = keep * turning + (1.0 - keep) * drive.turning_rate();
        at = at.plus(&(Vector3::new(speed, 0.0, turning) * dt));
    }
    at
}

#[test]
fn it_gets_to_a_line_from_everywhere() {
    let mut line = Path::<f64, 1>::new(pose(0.0, 0.0, 0.3));
    line.push(200.0, 0.0).unwrap();
    let mut rng = Rng(34);
    for _ in 0..300 {
        let start = anywhere(&mut rng, 30.0);
        let mut follower = PathFollower::new(line, PACE, 1.6);
        let end = drive(&mut follower, start, 90.0, 0.0, |_, drive| {
            assert!(drive.curvature.abs() <= 1.6 && drive.speed <= 1.0);
        });
        let nearest = line.closest(&end.position);
        assert!(nearest.distance < 1e-6 && off(&end, &nearest.pose) < 1e-5);
    }
}

#[test]
fn it_stays_on_a_circle_without_an_error() {
    let mut rng = Rng(35);
    for side in [1.0, -1.0] {
        let mut circles = Path::<f64, 8>::new(pose(0.0, 0.0, 0.0));
        while circles.push(TAU * 3.0, side / 3.0).is_ok() {}
        for _ in 0..100 {
            let mut start = anywhere(&mut rng, 10.0);
            // Not in the middle, where all points of the circle are equally close.
            if (start.position - Vector2::new(0.0, 3.0 * side)).norm() < 1.0 {
                start.position[0] += 5.0;
            }
            let mut follower = PathFollower::new(circles, PACE, 2.0);
            let end = drive(&mut follower, start, 60.0, 0.0, |_, _| {});
            let from_center = (end.position - Vector2::new(0.0, 3.0 * side)).norm();
            assert!(
                (from_center - 3.0).abs() < 1e-6,
                "{from_center} {start:?} {:?}",
                follower.state()
            );
        }
    }
}

/// How fast a small error shrinks: as `(1 + s / L) exp(-s / L)` after `s` meters.
#[test]
fn a_small_error_shrinks_as_the_theory_says() {
    let mut line = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    line.push(100.0, 0.0).unwrap();
    let mut follower = PathFollower::new(line, PACE, 2.0);
    drive(&mut follower, pose(0.0, 1e-3, 0.0), 8.0, 0.0, |at, _| {
        let s = at.position[0] / PACE.lookahead;
        let right = 1e-3 * (1.0 + s) * (-s).exp();
        assert!((at.position[1] - right).abs() < 2e-5, "{s}");
    });
}

/// The angle to the aim shrinks as `exp(-s / L)`, also in a bend and with a large error.
#[test]
fn the_angle_to_the_aim_shrinks_as_the_docs_say() {
    let mut circle = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    circle.push(TAU * 3.0, 1.0 / 3.0).unwrap();
    for (y, angle) in [(1.0, 0.0), (-2.0, 0.4), (0.5, -0.5)] {
        let mut at = pose(0.0, y, angle);
        let mut follower = PathFollower::new(circle, PACE, 100.0);
        // Seen from the center, which is at (0, 3).
        let to_aim = |at: &PlanarPose<f64>| {
            let from_center = at.position - Vector2::new(0.0, 3.0);
            let error = 3.0 - from_center.norm();
            let along = from_center[1].atan2(from_center[0]) + FRAC_PI_2;
            let aim = Heading::exp(along - (error / PACE.lookahead).atan());
            let angle: f64 = (aim.inverse() * at.heading).log();
            angle
        };
        let first = to_aim(&at);
        let step = 1e-3;
        for i in 0..2000 {
            let right = first * (-f64::from(i) * step / PACE.lookahead).exp();
            assert!((to_aim(&at) - right).abs() < 2e-3, "{i} {right}");
            let drive = follower.step(&at, Elapsed::seconds(0.0)).unwrap();
            at = at.plus(&(Vector3::new(1.0, 0.0, drive.curvature) * step));
        }
    }
}

#[test]
fn it_does_not_jump_to_the_way_back() {
    // There, a sharp turn, and back beside it, 0.6 m apart. The robot is closer to the way back, because something pushed it there.
    let mut hairpin = Path::<f64, 3>::new(pose(0.0, 0.0, 0.0));
    hairpin.push(5.0, 0.0).unwrap();
    hairpin.push(PI * 0.3, 1.0 / 0.3).unwrap();
    hairpin.push(5.0, 0.0).unwrap();
    let pace = Pace {
        lookahead: 0.5,
        ..PACE
    };
    let mut follower = PathFollower::new(hairpin, pace, 5.0);
    follower.restore(4.8);
    let drive = follower.step(&pose(4.8, 0.5, 0.0), Elapsed::seconds(0.01));
    // It goes on ahead, and back to the right.
    assert!(
        (follower.state() - 4.8).abs() < 1e-9,
        "{}",
        follower.state()
    );
    assert!(drive.unwrap().curvature < 0.0);
}

#[test]
fn a_path_goes_straight_on_before_its_start_and_after_its_end() {
    let mut bend = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    bend.push(FRAC_PI_2, 1.0).unwrap();
    let ahead = Vector3::new(2.0, 0.0, 0.0);
    for at in [pose(-2.0, 0.0, 0.0), bend.end().plus(&ahead)] {
        let mut follower = PathFollower::new(bend, PACE, 3.0).joining(&at.position);
        let drive = follower.step(&at, Elapsed::seconds(0.0)).unwrap();
        assert!(drive.curvature.abs() < 1e-12, "{drive:?}");
    }
    let mut follower = PathFollower::new(bend, PACE, 3.0);
    let start = follower.step(&pose(0.0, 0.0, 0.0), Elapsed::seconds(0.0));
    assert!((start.unwrap().curvature - 1.0).abs() < 1e-12);
}

#[test]
fn it_follows_a_path_that_crosses_itself_to_its_end() {
    // An eight, with the crossing in the middle.
    let mut eight = Path::<f64, 3>::new(pose(0.0, 0.0, 0.0));
    eight.push(PI, 1.0).unwrap();
    eight.push(TAU, -1.0).unwrap();
    eight.push(PI, 1.0).unwrap();
    for delay in [0.0, 0.1] {
        let mut follower = PathFollower::new(eight, Pace { speed: 0.5, ..PACE }, 3.0);
        let (mut along, mut worst) = (0.0, 0.0_f64);
        let end = drive(&mut follower, eight.pose_at(0.0), 40.0, delay, |at, _| {
            worst = worst.max(eight.closest(&at.position).distance);
        });
        let now = follower.state();
        assert!(now > along);
        along = now;
        assert!((along - eight.length()).abs() < 1e-12);
        let limit = if delay > 0.0 { 0.05 } else { 5e-3 };
        assert!(worst < limit, "{worst}");
        assert!(off(&end, &eight.end()) < 4.0 * limit, "{end:?}");
        let last = follower.step(&end, Elapsed::seconds(0.0)).unwrap();
        assert!(last.speed.abs() < 1e-300);
    }
}

/// On a closed path, the end is as close as the start. Noise must not decide which one it is.
#[test]
fn it_goes_all_the_way_around_a_closed_path() {
    let mut circle = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    circle.push(TAU * 2.0, 0.5).unwrap();
    for (x, y) in [(0.0, 0.0), (-0.01, 0.0), (-0.3, 0.1), (0.01, -0.01)] {
        let mut follower = PathFollower::new(circle, PACE, 3.0);
        let mut way = 0.0;
        let end = drive(&mut follower, pose(x, y, 0.0), 20.0, 0.0, |_, drive| {
            way += drive.speed * 0.02;
        });
        assert!(way > 12.0, "only {way} m from {x} {y}");
        assert!(end.position.norm() < 0.02, "{end:?}");
    }
}

/// Rounding must not leave a bit of the way at the end, because then it would creep on for ever.
#[test]
fn it_stands_still_at_the_end_in_single_precision() {
    let mut rng = Rng(37);
    let pace = Pace {
        speed: 1.0,
        lookahead: 0.5,
        braking: 1.0,
    };
    for _ in 0..20_000 {
        let mut path = Path::<f32, 4>::new(PlanarPose::identity());
        for _ in 0..4 {
            let length = 20.0 * rng.uniform() + 0.01;
            path.push(length as f32, (rng.normal() / length) as f32)
                .unwrap();
        }
        let beyond = path.end().plus(&Vector3::new(0.05, 0.0, 0.0));
        let mut follower = PathFollower::new(path, pace, 3.0);
        follower.restore(path.length());
        let drive = follower.step(&beyond, Elapsed::seconds(0.01)).unwrap();
        assert!(drive.speed.abs() < 1e-30, "{drive:?}");
    }
}

/// A road that comes back next to itself: 10 m there, and 10 m back at a distance of 2 m.
#[test]
fn it_joins_a_path_in_the_middle_only_if_told() {
    let mut road = Path::<f64, 3>::new(pose(0.0, 0.0, 0.0));
    road.push(10.0, 0.0).unwrap();
    road.push(PI, 1.0).unwrap();
    road.push(10.0, 0.0).unwrap();
    let now = Elapsed::seconds(0.0);
    // On the way back, 4 m before the end.
    let at = pose(4.0, 1.9, PI);
    let new = PathFollower::new(road, PACE, 3.0);

    let mut joined = new.joining(&at.position);
    assert!((joined.state() - (16.0 + PI)).abs() < 1e-12);
    assert!(joined.step(&at, now).unwrap().curvature.abs() < 0.5);
    // What it remembered before a restart does the same.
    let mut restored = new;
    restored.restore(joined.state());
    assert_eq!(restored, joined);

    // Without that, it begins at the start, and finds the closest place on the first part.
    let mut begun = new;
    for _ in 0..20 {
        begun.step(&at, now).unwrap();
    }
    assert!((begun.state() - 4.0).abs() < 1e-12, "{}", begun.state());
}

#[test]
fn it_brakes_no_harder_than_told() {
    let mut line = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    line.push(5.0, 0.0).unwrap();
    let mut follower = PathFollower::new(line, PACE, 2.0);
    let mut before: Option<f64> = None;
    let end = drive(
        &mut follower,
        pose(0.0, 0.0, 0.0),
        12.0,
        0.0,
        |at, drive| {
            if 5.0 - at.position[0] > 0.01 {
                let braking = before.map_or(0.0, |before| before - drive.speed) / 0.02;
                assert!(braking < 0.5 * 1.1, "{braking}");
            }
            before = Some(drive.speed);
        },
    );
    assert!((end.position[0] - 5.0).abs() < 1e-3, "{end:?}");
}

#[test]
fn nonsense_changes_nothing() {
    let mut path = Path::<f64, 1>::new(pose(0.0, 0.0, 0.0));
    path.push(5.0, 0.0).unwrap();
    let mut follower = PathFollower::new(path, PACE, 2.0);
    let now = Elapsed::seconds(0.1);
    let first = follower.step(&pose(1.0, 0.1, 0.0), now).unwrap();
    let copy = follower;
    assert_eq!(follower.step(&pose(f64::NAN, 0.0, 0.0), now), None);
    assert_eq!(follower.step(&pose(1.0, 0.0, f64::NAN), now), None);
    let never = Elapsed::seconds(-1.0);
    assert_eq!(follower.step(&pose(1.0, 0.0, 0.0), never), None);
    assert_eq!(follower, copy);
    let mut other = PathFollower::new(path, PACE, 2.0);
    other.restore(follower.state());
    assert_eq!(other.step(&pose(1.0, 0.1, 0.0), now), Some(first));

    let mut line = LegFollower::new(Vector3::zeros(), Vector3::x(), PACE);
    assert_eq!(line.step(&Vector3::new(0.0, f64::NAN, 0.0), now), None);
    assert_eq!(line.step(&Vector3::zeros(), never), None);
}

fn flies<T: Real + Into<f64>>(digits: f64) {
    let mut rng = Rng(36);
    let to = |v: Vector3<f64>| v.map(real::<T>);
    let pace = Pace {
        speed: real(2.0),
        lookahead: real(1.0),
        braking: real(1.5),
    };
    let dt = real::<T>(0.02);
    for i in 0..200 {
        let (from, end) = (rng.vector::<3>(10.0), rng.vector::<3>(10.0));
        // Some lines have no length.
        let end = if i % 10 == 0 { from } else { end };
        let way = (end - from).try_normalize(1e-9).unwrap_or_default();
        let mut follower = LegFollower::new(to(from), to(end), pace);
        let mut at = to(rng.vector::<3>(20.0));
        let aside = |at: Vector3<T>| {
            let seen = at.map(Into::into) - from;
            (seen - way * seen.dot(&way)).norm()
        };
        let (mut error, mut speed) = (aside(at), 2.0);
        for _ in 0..3000 {
            let velocity = follower.step(&at, Elapsed::seconds(dt)).unwrap();
            let now: f64 = velocity.norm().into();
            assert!(now < 2.0 + 1e-5 && now > speed - 1.5 * 0.02 - 1e-5);
            speed = now;
            at += velocity * dt;
            // Always closer to the line.
            assert!(aside(at) < error + digits);
            error = aside(at);
        }
        assert!((at.map(Into::into) - end).norm() < digits);
    }
}

#[test]
fn a_drone_gets_to_the_line_and_to_its_end() {
    // At the end, its steps get smaller than the last digit of the position.
    flies::<f32>(1e-4);
    flies::<f64>(1e-10);
}

/// The error against the formula from the docs: it shrinks by `e / √(e² + L²)` for each meter.
#[test]
fn a_drone_gets_closer_as_the_docs_say() {
    let mut follower = LegFollower::new(Vector3::zeros(), Vector3::x() * 100.0, PACE);
    let (mut at, mut error) = (Vector3::new(0.0, 3.0, 4.0), 5.0_f64);
    let dt = 1e-3;
    for _ in 0..8000 {
        at += follower.step(&at, Elapsed::seconds(dt)).unwrap() * dt;
        error -= error / error.hypot(PACE.lookahead) * dt;
        assert!((at.yz().norm() - error).abs() < 1e-9);
    }
    assert!(error < 0.05);
}
