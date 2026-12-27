# trimline

Robotics math for bodies that move through space, in Rust. `no_std`, no heap, no `unsafe`.

```rust
use core::f32::consts::FRAC_PI_2;
use trimline::{Manifold, Pose, Rotation, nalgebra::Vector3};

// A robot 2 m ahead that looks to the left, and a target that it should reach.
let left = Rotation::exp(&Vector3::new(0.0, 0.0, FRAC_PI_2));
let robot = Pose::new(Vector3::new(2.0, 0.0, 0.0), left);
let target = Pose::new(Vector3::new(2.0, 1.0, 0.0), left);

// How it gets there, as the robot sees it: 1 m ahead, without a turn.
let step = target.minus(&robot);
assert!((step[0] - 1.0).abs() < 1e-6 && step.fixed_rows::<3>(3).norm() < 1e-6);
```

It adds to [Skeg](https://github.com/ChanceCuddeback/Skeg), which has filters and controllers for any system.
[Surf](https://github.com/ChanceCuddeback/Surf) runs both on real hardware.

> **Status:** just begun. The API will change.

## What is in it

| Type | What | A step of it |
|---|---|---|
| `Rotation` | how something is turned in 3D | 3 numbers |
| `Pose` | where it is and how it is turned | 6 numbers |
| `Heading` | a direction on flat ground | 1 number |
| `PlanarPose` | a place and a direction on flat ground | 3 numbers |

These four are states for Skeg's filters and controllers (`Manifold`), and have the exponential, the logarithm and the Jacobians that those need. They
work with `f32`, `f64`, and the numbers with slopes that Skeg's planners use.

Then there are modules:

| Module | What |
|---|---|
| `imu` | a reading of a motion sensor, and a calibration that somebody does by hand, without tools |
| `attitude` | which way is up, from a gyroscope and an accelerometer, and parts for filters with a compass, a sun sensor or a camera |
| `navigation` | where something is on the Earth, from a motion sensor and a satellite receiver, with a Kalman filter of 27 errors. It can learn by itself how far to trust each sensor (`LearningNavigator`), and use the resistance of the air and a barometer when there are no satellites (`feel_air`, `feel_pressure`) |
| `body` | a rigid body: how forces and torques move something with a mass and an inertia, for simulations, planners and filters |
| `pointing` | control of how a body is turned (`Pointing`), where one of its axes points (`aim`), and smooth large turns (`Slew`) |
| `flight` | control of where a drone is: how much it has to push and lean (`Flight`) |
| `rotors` | what rotors and the air do to a body, and what each motor should do (`Mixer`) |
| `trajectory` | where to be at which time: straight lines with limits for speed, acceleration and jerk, and smooth ways between two motions |
| `guidance` | paths of straight lines and arcs, the shortest path for a car, and followers for robots on the ground (`PathFollower`) and in the air (`LegFollower`) |
| `planning` | ways around obstacles, on a map (`AStar`) or in any space (`RrtStar`). It needs a heap, so turn on the feature `alloc`. |

The followers and planners are controllers of Skeg. So Surf can run them, and a planner can work in small portions next to something urgent.

```rust
use skeg::{Controller, Elapsed};
use trimline::{attitude::{AttitudeFilter, Noise}, imu::Imu};

let mut filter = AttitudeFilter::new(Noise::default());

// Lying on its side: gravity is felt along y and not along z.
let reading = Imu::from_dps_and_g([0.0_f32, 0.0, 0.0], [0.0, 1.0, 0.0]);
let attitude = filter.step(&reading, Elapsed::START).expect("gravity can be felt");
assert!((attitude.roll().to_degrees() - 90.0).abs() < 0.01);
```

## Why not just angles or matrices?

Three angles have positions in which they stop working, and jump after a full turn. Two rotations cannot be added or averaged by their numbers. The types in here
avoid that: you move them by small steps, which are plain vectors. (Mathematicians call them Lie groups, `SO(3)`, `SE(3)`, `SO(2)` and `SE(2)`. The C++
library `manif` has the same ideas and conventions.)

## Features

| Feature | What it adds |
|---|---|
| `alloc` | `planning`, for computers and chips with a heap |
| `serde` | save and restore |
| `postcard-schema` | describes the data types, so that a viewer such as that of Surf can show them |
