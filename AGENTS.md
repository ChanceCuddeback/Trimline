# Working on this repository

`trimline` is a Rust library of robotics math for bodies that move through space. Its core is `no_std`, has no heap and
no `unsafe`, and builds on [Skeg](https://github.com/ChanceCuddeback/Skeg).

## What belongs in here

Everything that knows that it is about a body in space: rotations and poses, motion sensors, attitude and navigation, rigid
bodies, pointing, guidance and planning.

- **Math that fits any system goes into Skeg:** filters, controllers, solvers. Trimline gives them states and models.
- **Moving data goes into [Surf](https://github.com/ChanceCuddeback/Surf).** Nothing in here looks at a clock or does I/O. Elapsed time is an
  argument. The core does not depend on Surf.
- **Kinds of sensors and vehicles, not products.** A model of a gyroscope belongs in here, a driver for one does not. Numbers of a particular
  machine are for its own project.
- **Computers get more, chips never pay for it.** `alloc` and `std` are features that add things and never change a result. What needs large
  dependencies, such as a simulator, is a crate of its own: `sim`. The library never depends on it.

## Rules

Before writing or reviewing Rust, read `.claude/skills/rust-skills/SKILL.md`. It is an index of rules, and tells which ones to open.

- Never use `unsafe`. Never allocate without the feature `alloc`.
- Models are written for any kind of number (`Scalar`, or `Number` of Skeg), so that a planner can take slopes through them.
- What is sent or stored has a fixed format. A change of it needs a new version number, and tests that spell out its bytes guard that.
- Steps are along the axes of the body, movements before turns, in m and rad. Rotations lead from the body to the world. Say so where it matters.
- Comments and docs are in plain, short English for people who are new to the topic. State units, limits and what does not work.
- Test against something that is known to be true: a formula, a simulated world, another library. Not against what the code happens to return.
  Break the code on purpose to see the test fail.
- A change to navigation has to prove itself on recorded flights. `crates/trimline-lab/README.md` says how. Update its table if the figures change.
- Measure what something costs on a chip in `boards/emulated`, and keep its table up to date.

## Checks

CI runs these. Run them before every push.

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo clippy -p trimline --all-targets -- -D warnings
cargo test --workspace --all-features
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --all-features --no-deps
```

CI also builds for four kinds of chips, runs `boards/emulated` in an emulator, and tests `sim`, which needs MuJoCo. See its README.

## Branches

Work on a branch of its own and open a pull request into `dev`. `main` only gets what has proven itself on `dev`. Nobody pushes to either of
them directly.
