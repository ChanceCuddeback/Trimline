# What it costs on a chip

Counts the instructions of the math on a Cortex-M4F, which [QEMU](https://www.qemu.org) emulates. CI runs it for every change and prints the present
figures.

```sh
rustup target add thumbv7em-none-eabihf
# QEMU is in the package `qemu-system-arm` on Debian and Ubuntu, and `qemu` in Homebrew.
cargo run --release --target thumbv7em-none-eabihf
```

Counted in December 2026 with Rust 1.101, in `f32`, optimized for speed. Averages over 64 inputs from small to large.

| | `Rotation` | `Pose` |
|---|---|---|
| `exp` | 155 | 323 |
| `log` | 161 | 330 |
| `right_jacobian` | 205 | 747 |
| `right_jacobian_inverse` | 201 | 809 |
| `a * b` | 49 | 83 |
| `act` on a vector | 43 | 50 |
| `plus` | 187 | 400 |
| `minus` | 192 | 408 |
| `between` two directions | 295 | |

`AttitudeFilter::step` takes about 6500. At 200 readings per second and 64 MHz, that is 2 to 4 % of the chip's time.

Bodies and pointing, with an inertia that has numbers outside of the diagonal:

| | Instructions |
|---|---|
| `Body::step`, with a constant wrench | 1878 |
| `Pointing::command` | 386 |
| `aim` | 380 |
| `Slew::new` | 397 |
| `Slew::at` | 220 |

The emulator counts instructions, not clock cycles. A Cortex-M4F needs one cycle for most of them and up to 14 for some, and slow flash adds to that. Expect one to two
times as many cycles. A chip without a floating point unit needs many times more.

## Guidance

Counted in the same way.

| | Instructions |
|---|---|
| `Line::new`, with a limit for the jerk | 315 |
| `Line::sample` | 74 |
| `Quintic::new` | 346 |
| `Quintic::sample` | 116 |
| `Path::dubins` | 6740 |
| `Path::closest`, 3 parts, from anywhere | 1607 |
| `PathFollower::step`, 3 parts, near the path | 963 |
| `LineFollower::step` | 233 |

Trajectories are in 3D. A longer path costs much more only for the first step of a follower, because later it looks just around where it was. The planners need a heap and are not
measured here.
