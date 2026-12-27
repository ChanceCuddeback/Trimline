# trimline-sim

Simulated bodies and sensors for [Trimline](https://github.com/ChanceCuddeback/Trimline), to try a robot's software before there is a robot. The physics engine
[MuJoCo](https://mujoco.org) computes the world: contacts, joints, motors, springs and friction. For computers.

```rust
use trimline_sim::{ImuErrors, RealImu, Simulation};
use trimline_sim::trimline::{
    attitude::{AttitudeFilter, Noise},
    skeg::{Controller, Elapsed},
};

// A box that falls onto a floor from 10 cm.
let mut world = Simulation::from_xml(r#"
<mujoco>
  <worldbody>
    <geom type="plane" size="1 1 1"/>
    <body name="box" pos="0 0 0.2" euler="20 0 0">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="0.5"/>
      <site name="chip"/>
    </body>
  </worldbody>
  <sensor>
    <gyro name="gyro" site="chip"/>
    <accelerometer name="accel" site="chip"/>
  </sensor>
</mujoco>"#)?;
let (body, chip) = (world.body("box")?, world.motion_sensor("gyro", "accel")?);

// Its sensor is a cheap one: it scatters, and is a little off.
let mut sensor = RealImu::new(ImuErrors::cheap(1), 1);
let mut filter = AttitudeFilter::new(Noise::default());
let mut seen = None;
for _ in 0..1000 {
    world.step();
    let reading = sensor.read(&world.imu(chip), world.time_step());
    seen = filter.step(&reading, Elapsed::seconds(world.time_step()));
}

// Now it lies flat, and the filter knows that. What is left are mostly the sensor's errors.
let up = seen.ok_or("no reading")?.up();
assert!(world.pose(body).position.z < 0.051);
assert!(up.z.acos().to_degrees() < 5.0);
# Ok::<(), Box<dyn std::error::Error>>(())
```

- **`Simulation`** has bodies, joints, motors and sensors by their name, with the types and conventions of Trimline. For everything else, `Simulation::mujoco` gives you MuJoCo itself.
- **`RealImu`** adds what is wrong with a real sensor: noise, offsets that wander, scales that are off, limits and steps.

## With riders

With the feature `surf`, a `Simulation` is a world for [Surf](https://github.com/ChanceCuddeback/Surf)'s simulated clock. The riders are the same as on a chip. Only the drivers get
replaced. [`examples/gimbal`](examples/gimbal) keeps a platform level while its base sways by up to 20 degrees:

```sh
cargo run --release --features surf,download --example gimbal
```

A simulated second takes a few milliseconds, and each run gives the same result.

## A drone

[`examples/drone`](examples/drone) rests on the ground, finds out how it is turned, takes off, flies through three gates with up to 6 m/s, and lands. It only knows what its own cheap sensors tell. Its motors are slow, its fixes are late, and there is gusty wind.

```sh
cargo run --release --features download --example drone
```

The tests fly it with ten different sets of sensor errors for each condition. How far it is from where it should be, on average (RMS) and at the worst:

| Conditions | RMS | Worst | Landed upright |
|---|---|---|---|
| no wind, precise receiver (RTK) | 0.08 m | 0.17 m | 10 of 10 |
| wind of 3.6 m/s and gusts | 0.12 m | 0.34 m | 10 of 10 |
| the same, and 5 s without satellites | 1.2 m | 5.1 m | 10 of 10 |
| the same wind, cheap receiver | 2.8 m | 5.3 m | 10 of 10 |

With the cheap receiver, it keeps within 0.4 m of where it believes to be. The rest are the lasting errors of the receiver.

Without satellites, two things help. The resistance of its rotors is a hint of how fast it is (`LearningNavigator::feel_air`), and a barometer holds the height (`feel_pressure`). After 10 s without satellites, in wind of 3.6 m/s, over 200 drones for each row:

| Wind | It uses | Half are within, on the map | 95 % | Height, half | 95 % | Hit the ground on the way | Landed upright |
|---|---|---|---|---|---|---|---|
| steady | nothing | 8.1 m | 19 m | 2.9 m | 9.8 m | 54 | 170 |
| steady | the air | 2.0 m | 4.5 m | 2.6 m | 9.7 m | 51 | 186 |
| steady | both | 2.7 m | 6.7 m | 0.35 m | 0.72 m | **0** | **200** |
| gusts of 1 m/s | nothing | 8.1 m | 19 m | 2.8 m | 10 m | 54 | 173 |
| gusts of 1 m/s | the air | 6.5 m | 12 m | 2.1 m | 9.3 m | 68 | 179 |
| gusts of 1 m/s | both | 6.2 m | 13 m | 0.32 m | 0.79 m | **0** | **200** |

**The barometer decides whether it comes back.** Without it, a quarter to a third of the drones believe to be so much too high that they fly into the ground. Those do not count for how far they are off. On the map, the barometer does not help, and in steady wind it is a bit worse.
No drone can tell a gust from its own velocity. After 5 s without satellites, all 200 landed, with and without a barometer.

## MuJoCo

You need version 3.17.0 of it. There are two ways:

- **The official one.** Download it from [its releases](https://github.com/google-deepmind/mujoco/releases/tag/3.17.0), unpack it, and set two variables. On a Mac, the second one is
  `DYLD_LIBRARY_PATH`.

  ```sh
  export MUJOCO_DYNAMIC_LINK_DIR=/path/to/mujoco-3.17.0/lib
  export LD_LIBRARY_PATH=/path/to/mujoco-3.17.0/lib
  ```

- **The feature `download`** needs no setup. But it is a build of the people who make the bindings `mujoco-rs`, and not of MuJoCo's own.

## What to look out for

- **Never use the feature `surf` in a program for a real robot.** Its clock only moves when the simulation says so.
- **It can break down,** if a spring or a gain is too strong for the time step. MuJoCo by itself would start over then. Here, `step` panics, and `try_step` gives an error.
- **Computing takes no time here,** although it does on a chip. State it in the driver of your motors, as the example does.
- **A simulation is not a robot.** Motors have delays and play, structures bend, and contacts are only roughly right. If it works here, it can still fail out there. If it fails here, it will
  hardly work out there.
