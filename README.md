# trimline

Robotics math for bodies that move through space, in Rust: where they are, how they are turned, where they should
go, and how to get there.

It belongs to a family of libraries:

- **[Skeg](https://github.com/ChanceCuddeback/Skeg)** has the math of control and estimation, for any system.
- **Trimline** adds what is special about a body in space: rotations and poses, motion sensors, attitude, pointing,
  guidance and planning.
- **[Surf](https://github.com/ChanceCuddeback/Surf)** runs both on real hardware, and moves the data.

> **Status:** just begun. The API will change, and it has not run on real hardware yet. Navigation is still missing: it knows how something is
> turned, but nothing in here works out where it is from satellites, wheels or cameras.

## Where things are

| Path | What |
|---|---|
| [`crates/trimline`](crates/trimline) | the library, for chips and computers |
| [`boards/emulated`](boards/emulated) | what it costs on a chip |
| [`sim`](sim) | `trimline-sim`: simulated bodies and sensors with the physics engine MuJoCo, for computers |
| [`docs/DESIGN.md`](docs/DESIGN.md) | what was decided, and why |

## Using it

```toml
[dependencies]
# There is no version yet, so this is the latest one.
trimline = { git = "https://github.com/ChanceCuddeback/Trimline" }
# Filters and controllers for any system. It is also in Trimline, as `trimline::skeg`.
skeg = { git = "https://github.com/ChanceCuddeback/Skeg", rev = "8c535e1b6752038e348a633656eb6875377916c4" }
# To run it on hardware. You import it as `surf`.
crabsurf = { git = "https://github.com/ChanceCuddeback/Surf", rev = "8eda9dc63ff7c96d585bb2624e3b5182d7c828e3" }
```

Take exactly these versions of Skeg and Surf, until their 0.1.1 has a tag. With others, Rust sees two different versions of Skeg, and the libraries do not recognize each other's types.

The simulator goes into a package of its own, because of its [clock](sim/README.md#what-to-look-out-for):

```toml
[dependencies]
trimline-sim = { git = "https://github.com/ChanceCuddeback/Trimline", features = ["surf"] }
```

New work goes to the `dev` branch through pull requests, see [`AGENTS.md`](AGENTS.md).

## License

Either of the [Apache License 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT), as you like.
