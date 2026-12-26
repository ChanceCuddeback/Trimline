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
| `exp` | 128 | 220 |
| `log` | 165 | 304 |
| `right_jacobian` | 178 | 613 |
| `right_jacobian_inverse` | 172 | 674 |
| `a * b` | 47 | 86 |
| `act` on a vector | 41 | 51 |
| `plus` | 161 | 299 |
| `minus` | 201 | 378 |
| `between` two directions | 350 | |

`AttitudeFilter::step` takes about 8100 on average. At 200 readings per second and 64 MHz, that is 3 to 5 % of the chip's time. Ten times per second, when it corrects itself, it takes up
to 22 000. That is 0.3 to 0.7 ms, so do not call it from something that has to be faster than that.

Bodies and pointing, with an inertia that has numbers outside of the diagonal:

| | Instructions |
|---|---|
| `Body::step`, with a constant wrench | 1693 |
| `Pointing::command` | 389 |
| `aim` | 426 |
| `Slew::new` | 394 |
| `Slew::at` | 204 |

The emulator counts instructions, not clock cycles. A Cortex-M4F needs one cycle for most of them and up to 14 for some, and slow flash adds to that. Expect one to two
times as many cycles. A chip without a floating point unit needs many times more.

## Guidance

Counted in the same way.

| | Instructions |
|---|---|
| `Line::new`, with a limit for the jerk | 317 |
| `Line::sample` | 73 |
| `Quintic::new` | 346 |
| `Quintic::sample` | 115 |
| `Path::dubins` | 6744 |
| `Path::closest`, 3 parts, from anywhere | 1603 |
| `PathFollower::step`, 3 parts, near the path | 937 |
| `LegFollower::step` | 234 |

Trajectories are in 3D. A longer path costs much more only for the first step of a follower, because later it looks just around where it was. The planners need a heap and are not
measured here.
