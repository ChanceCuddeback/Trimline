# trimline

Robotics math for bodies that move through space, in Rust: where they are, how they are turned, where they should
go, and how to get there.

It belongs to a family of libraries:

- **[Skeg](https://github.com/ChanceCuddeback/Skeg)** has the math of control and estimation, for any system.
- **Trimline** adds what is special about a body in space: rotations and poses, motion sensors, attitude, pointing,
  guidance and planning.
- **[Surf](https://github.com/ChanceCuddeback/Surf)** runs both on real hardware, and moves the data.

> **Status:** just begun. The API will change, and it has not run on real hardware yet.

## Where things are

| Path | What |
|---|---|
| [`crates/trimline`](crates/trimline) | the library, for chips and computers |
| [`boards/emulated`](boards/emulated) | what it costs on a chip |
| [`sim`](sim) | `trimline-sim`: simulated bodies and sensors with the physics engine MuJoCo, for computers |
| [`docs/DESIGN.md`](docs/DESIGN.md) | what was decided, and why |

New work goes to the `dev` branch through pull requests, see [`AGENTS.md`](AGENTS.md).

## License

Either of the [Apache License 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT), as you like.
