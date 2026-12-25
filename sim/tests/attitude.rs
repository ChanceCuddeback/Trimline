//! Trimline's attitude filter in a world that somebody else computes.

use trimline_sim::{
    ImuErrors, RealImu, Simulation,
    trimline::{
        attitude::{AttitudeFilter, Noise},
        nalgebra::Vector3,
        skeg::{Controller, Elapsed},
    },
};

/// A device at the end of a hand of 20 cm, which turns around a wrist.
const HAND: &str = r#"
<mujoco>
  <option timestep="0.001" gravity="0 0 -9.80665" integrator="implicitfast"/>
  <worldbody>
    <body name="hand" pos="0 0 1">
      <joint name="x" type="hinge" axis="1 0 0"/>
      <joint name="y" type="hinge" axis="0 1 0"/>
      <joint name="z" type="hinge" axis="0 0 1"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="0.4"/>
      <site name="device" pos="0.2 0 0" euler="20 -30 45"/>
      <body name="device" pos="0.2 0 0" euler="20 -30 45"/>
    </body>
  </worldbody>
  <actuator>
    <position name="x" joint="x" kp="50" dampratio="1"/>
    <position name="y" joint="y" kp="50" dampratio="1"/>
    <position name="z" joint="z" kp="50" dampratio="1"/>
  </actuator>
  <sensor>
    <gyro name="gyro" site="device"/>
    <accelerometer name="accel" site="device"/>
  </sensor>
</mujoco>"#;

#[test]
fn it_knows_up_as_exactly_as_its_docs_say() {
    // Hanging down, and to the side.
    for arm in ["0 0 -0.2", "0.2 0 0"] {
        let hand = HAND.replace("0.2 0 0", arm);
        let (typical, most, ratio) = judge(&hand);
        println!("{arm}: typical {typical:.2}°, 95 % below {most:.2}°, ratio {ratio:.2}");
        assert!(typical < 0.65 && most < 1.35, "{typical} {most}");
        assert!(ratio < 1.0, "{ratio}");
    }
}

/// The error of the tilt in degrees, typically and in 95 % of all cases, and its square compared to what the filter claims.
fn judge(hand: &str) -> (f64, f64, f64) {
    let mut errors = vec![];
    let mut surprises = 0.0;
    for seed in 1..=20 {
        let mut world = Simulation::from_xml(hand).unwrap();
        let place = world.motion_sensor("gyro", "accel").unwrap();
        let device = world.body("device").unwrap();
        let muscles = ["x", "y", "z"].map(|name| world.motor(name).unwrap());
        let mut wrong = ImuErrors::cheap(seed);
        // The docs promise nothing for an accelerometer that is off.
        wrong.accel.offset.fill(0.0);
        wrong.accel.matrix.fill_with_identity();
        let mut sensor = RealImu::new(wrong, seed);
        let mut filter = AttitudeFilter::new(Noise::default());

        let dt = 0.005;
        for i in 0..6000 {
            let time = f64::from(i) * dt;
            // In small steps. If the hand jerked with each reading, all readings would show the same jerk.
            while world.time() + 0.5 * world.time_step() < time {
                let now = world.time();
                // Still for 5 s, and then it swings by 15 degrees around each axis.
                let swing = (now - 5.0).clamp(0.0, 1.0) * 15_f64.to_radians();
                for (k, muscle) in (0_u8..).map(f64::from).zip(muscles) {
                    let tempo = 2.0 + 0.7 * k + 0.05 * seed as f64;
                    world.command(muscle, swing * (tempo * now + k).sin());
                }
                world.step();
            }
            let read = sensor.read(&world.imu(place), dt);
            let seen = filter.step(&read, Elapsed::seconds(dt)).unwrap();
            if time > 6.0 {
                let up = world.pose(device).rotation.inverse().act(&Vector3::z());
                let off = up.angle(&seen.up());
                errors.push(off.to_degrees());
                surprises += (off / seen.tilt_sigma()).powi(2) / 2.0;
            }
        }
    }
    let count = errors.len();
    errors.sort_by(f64::total_cmp);
    (
        errors[count / 2],
        errors[count * 95 / 100],
        surprises / count as f64,
    )
}
