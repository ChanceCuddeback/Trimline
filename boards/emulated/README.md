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

## Navigation

`Navigator` with 1000 readings per second. Every 20th of them comes with a large step.

| Errors | A reading | A large step | A fix that is 0.1 s late | Bytes kept |
|---|---|---|---|---|
| 15 | 1 300 | 73 000 | 215 000 | 3 344 |
| 21 | 1 300 | 170 000 | 340 000 | 5 072 |
| 27 | 1 300 | 340 000 | 551 000 | 7 376 |

With 27 errors, 50 large steps and 5 fixes per second, that is 21 million instructions per second: 13 to 25 % of a chip with 168 MHz. A large step takes 2 to 4 ms there, so **it must not run in the loop that keeps the drone
level.** Run it next to that, with a lower priority. Its matrices need stack
on top of the bytes that it keeps. Nobody has measured how much, but it runs in the 128 KB of this chip.

`LearningNavigator`, which finds out the noise by itself:

| Errors | A reading | A large step | A fix that is 0.1 s late | Bytes kept |
|---|---|---|---|---|
| 15 | 1 300 | 92 000 | 772 000, at most 877 000 | 12 624 |
| 18, with the air | 1 300 | 140 000 | 1 030 000, at most 1 190 000 | 16 776 |
| 19, with the air and a barometer | 1 300 | 159 000 | 1 310 000, at most 1 540 000 | 21 552 |
| 27 | 1 300 | 371 000 | 2 340 000, at most 2 860 000 | 33 600 |

With 15 errors, that is 9 million instructions per second in total: 6 to 11 % of a chip with 168 MHz. With 27, it is 30 million, 18 to 36 %. Then a fix takes 14 to 34 ms, so readings that arrive meanwhile have to wait in a queue.

With 18 errors, `feel_air` takes 784 000 on top, five times per second. Altogether, that is 17 million instructions per second, 10 to 20 % of the same chip.

With 19 errors, `feel_pressure` takes 100 instructions for each reading of the barometer, and 1 030 000 five times per second, when it corrects itself. With all of it, that is 24 million instructions per second, 15 to 29 % of the chip. Both fit into 128 KB.

**With 27 errors, it does not fit into 128 KB,** because of its
stack. It is measured with 256 KB: `cargo run --release --target thumbv7em-none-eabihf --features large`.

Before that, `Aligner` finds the first orientation. It takes about 500 instructions for a reading, 960 at most, and 220 000 for a fix, because it computes with `f64` there. It keeps 2 448 bytes, and is not needed any more
afterwards.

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

## Flight

| | Usually | At most |
|---|---|---|
| `Flight::step` | 990 | 990 |
| `Mixer::mix`, 4 rotors | 2 000 | 3 900 at their limits |
| the same, 8 rotors | 5 500 | 31 000 at their limits |

With `Pointing` and four rotors, a drone that decides 1000 times per second about its motors, and 200 times about where to go, needs 3 million instructions per second. That is about 2 to 4 % of a chip with 168 MHz.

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
