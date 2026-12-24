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
