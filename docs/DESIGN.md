# Decisions

What was decided, when, and why.

## Rotations and poses are our own (December 2026)

There are several Rust libraries for Lie groups. The question was whether to use one.

- **`helicoid`** fits best: no heap, no `unsafe`, very careful numerics. But in `f32` it computes sines and angles in `f64`, which a Cortex-M4F does in
  software. And a planner of Skeg cannot take slopes through it without an adapter, because it has a number type of its own.
- **`lie-geometry`** is closest to the C++ library `manif`, but it needs a heap, and only exists as a repository.
- **`nalgebra`** has rotations, but no Jacobians.

Instructions on an emulated Cortex-M4F, in `f32`, for a first version of ours:

| | ours | `helicoid` 0.0.17 | `nalgebra` 0.35 |
|---|---|---|---|
| exponential | 151 | 422 | 2 596 |
| logarithm | 156 | 2 114 | 234 |
| right Jacobian | 211 | 101 | |
| product | 42 | 37 | 37 |

So we wrote the few functions that we need. `helicoid` checks them in the tests: 20 000 random rotations and poses agree to within 2e-14, and mostly to the last
digit or two.

## The conventions of `manif`

Rotations lead from the body to the world. Steps are along the axes of the body and get multiplied from the right. The step of a pose has the
movement first. `manif` does all of this too, and the paper behind it is a good introduction: Solà et al., "A micro Lie theory for state estimation in robotics",
[arXiv 1812.01537](https://arxiv.org/abs/1812.01537).

Two differences: a [`Pose`](../crates/trimline/src/pose.rs) keeps its public parts `position` and `rotation`, and there is no `+`. It is called `plus`, because it is not
the sum of anything.

## Guidance aims at a point ahead (December 2026)

Both followers steer towards a point that is a lookahead distance ahead of the closest one, along the direction of the path. That is one idea with one number to choose
for the ground and for the air, and it comes with a proof that it gets to the path from any distance.

- **Pure pursuit** looks for the point where a circle around the robot meets the path. There is none if the robot is too far away, and it cuts bends.
- **A feedback in proportion to the distance** (Samson, Kanayama) has a proof too, but only without a limit for the curvature. From far away it asks for more than the
  robot can do, and drives circles.

On the ground, the curvature of the path and the turning of the aim get added in advance, so no error remains on a circle.

## Planners count in whole numbers, and with a seed (December 2026)

`AStar` measures lengths in whole numbers, with 239 / 169 in place of √2. So the order of the search is the same everywhere, and the result is
within 0.001 % of the shortest way over middles of cells. Only the first and the last leg get rounded, because they go to the real start and goal: by up to 2 % of a cell for both. `RrtStar` has its own random numbers from a seed, so that a recording gives the same result again. Its neighbors are the closest ones by
count and not by distance, because then it does not have to know the volume or the number of dimensions of the space.
## A body steps in the turn vector of each step (December 2026)

`Body::step` uses the `rk4` of Skeg for the position, the velocity, the turning rate, and the turn vector since the start of the step. Only at the end, that vector
becomes a rotation. So the result always is one, the error has fourth order, and there is no second solver to test. A quaternion as four plain numbers would have to be
corrected after each step.

Velocity is along the axes of the world, because then gravity and flying straight on are simple. Force is along those of the body, because that is where motors are.

## Pointing works with turn vectors, and gets its target with each input (December 2026)

- **The error is the turn vector to the target,** and not the vector part of a quaternion, or of a matrix. Both grow more slowly than the angle, and the
  one of a matrix shrinks beyond a quarter turn. With a turn vector, the angle follows the same spring and damper for any size of the turn, so the bandwidth is what was asked for.
- **It is not a `StateFeedback` of Skeg,** although the gains are the same. The limits have to come after the torque that the inertia and the target add, and the rate of the
  target has to be turned to the axes of the body.
- **The target is part of the input,** as for the `Pid` of Skeg. A recording of the inputs is enough to repeat everything. That is also why `Pointing` is no `Policy`: it would
  need to have a target inside.
- **There is no integral.** Together with torque limits and large turns, it would need a rule for when to stop. A filter that estimates the torque from outside is the better place.

## The simulator is a package of its own (December 2026)

`sim` uses [MuJoCo](https://mujoco.org), which many robotics projects use, with contacts, joints and motors. Its bindings `mujoco-rs` need no `unsafe` in our code. It stays outside of
the workspace for two reasons: it needs a library in C, which nobody who only wants the math should have to install, and Surf's simulated clock must never get into a program with
a real one.

What it found at once: the attitude filter needs 5 s at rest for its best accuracy, and not 1 s, as its docs said. Our own simulated worlds had rested for 5 s, so nobody noticed.
