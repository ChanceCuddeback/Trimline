//! The simulation against formulas from school, so that nobody mixes up axes, units or signs.

use std::f64::consts::TAU;

use trimline_sim::{
    Error, Errors, ImuErrors, RealImu, Simulation,
    trimline::{
        Manifold, Pose, Rotation,
        body::Wrench,
        imu::{GRAVITY, Imu},
        nalgebra::Vector3,
    },
};

/// A brick that flies, with a sensor in one corner, and a pendulum of 1 m whose motor turns it.
const WORLD: &str = r#"
<mujoco>
  <option timestep="0.001" gravity="0 0 -9.80665" integrator="RK4"/>
  <worldbody>
    <body name="brick" pos="0 0 10">
      <freejoint/>
      <geom type="box" size="0.1 0.2 0.05" mass="2" contype="0" conaffinity="0"/>
      <site name="corner" pos="0.1 0.2 0"/>
    </body>
    <body name="pendulum" pos="5 0 2">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="sphere" size="0.001" pos="0 0 -1" mass="1" contype="0" conaffinity="0"/>
      <site name="bob" pos="0 0 -1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor" joint="hinge"/>
  </actuator>
  <sensor>
    <gyro name="gyro" site="corner"/>
    <accelerometer name="accel" site="corner"/>
    <gyro name="bob gyro" site="bob"/>
    <accelerometer name="bob accel" site="bob"/>
  </sensor>
</mujoco>"#;

fn world() -> Simulation {
    Simulation::from_xml(WORLD).unwrap()
}

#[test]
fn a_thrown_brick_flies_a_parabola_and_goes_on_turning() {
    let mut world = world();
    let brick = world.body("brick").unwrap();
    let turned = Rotation::exp(&Vector3::new(0.4, -1.0, 0.7));
    let start = Pose::new(Vector3::new(1.0, 2.0, 3.0), turned);
    // About a main axis, so it does not tumble.
    let (thrown, rate) = (Vector3::new(3.0, -1.0, 8.0), Vector3::new(0.0, 0.0, 2.0));
    world.place(brick, &start, &thrown, &rate).unwrap();
    assert!(world.pose(brick).minus(&start).norm() < 1e-12);
    assert!((world.velocity(brick) - thrown).norm() < 1e-12);

    world.run_until(1.5);
    assert!((world.time() - 1.5).abs() < 1e-9);
    let fall = Vector3::z() * GRAVITY;
    let pose = world.pose(brick);
    let expected = start.position + thrown * 1.5 - fall * (1.5 * 1.5 / 2.0);
    assert!((pose.position - expected).norm() < 1e-6);
    assert!((world.velocity(brick) - (thrown - fall * 1.5)).norm() < 1e-9);
    assert!(
        pose.rotation
            .minus(&(turned * Rotation::exp(&(rate * 1.5))))
            .norm()
            < 1e-9
    );
    assert!((world.rate(brick) - rate).norm() < 1e-9);
}

#[test]
fn a_push_is_along_the_axes_of_the_body() {
    let mut world = world();
    let brick = world.body("brick").unwrap();
    let turned = Rotation::exp(&(Vector3::x() * TAU / 4.0));
    let zero = Vector3::zeros();
    let start = Pose::new(zero, turned);
    world.place(brick, &start, &zero, &zero).unwrap();
    // Carries the brick, and turns it about the vertical axis, which is its y axis now.
    world.push(
        brick,
        &Wrench {
            force: Vector3::y() * 2.0 * GRAVITY + Vector3::x(),
            torque: Vector3::y() * 0.1,
        },
    );
    world.run_until(0.5);
    assert!((world.velocity(brick) - Vector3::x() * 0.25).norm() < 1e-9);
    // A box of 0.2 x 0.4 x 0.1 m. About y, only x and z count.
    let inertia = 2.0 / 12.0 * (0.2 * 0.2 + 0.1 * 0.1);
    let expected = Vector3::y() * (0.1 / inertia * 0.5);
    assert!((world.rate(brick) - expected).norm() < 1e-6);
}

#[test]
fn a_motion_sensor_feels_what_pushes_it() {
    let mut world = world();
    let brick = world.body("brick").unwrap();
    let sensor = world.motion_sensor("gyro", "accel").unwrap();
    let turned = Rotation::exp(&Vector3::new(0.3, 0.8, -0.2));
    let zero = Vector3::zeros();
    let start = Pose::new(zero, turned);

    // Nothing in free fall, but the turn pulls the corner inwards.
    let rate = Vector3::new(0.0, 0.0, 3.0);
    world.place(brick, &start, &zero, &rate).unwrap();
    let read = world.imu(sensor);
    assert!((read.gyro - rate).norm() < 1e-9);
    assert!((read.accel + Vector3::new(0.1, 0.2, 0.0) * 9.0).norm() < 1e-9);

    // Something carries it, so it feels that, as if the table pushed.
    world.place(brick, &start, &zero, &zero).unwrap();
    let up = turned.inverse().act(&Vector3::z());
    let force = up * 2.0 * GRAVITY;
    world.push(
        brick,
        &Wrench {
            force,
            torque: zero,
        },
    );
    assert!((world.imu(sensor).accel - up * GRAVITY).norm() < 1e-9);
}

#[test]
fn a_pendulum_swings_as_its_length_says() {
    let mut world = world();
    let hinge = world.joint("hinge").unwrap();
    world.set_joint(hinge, 0.01, 0.0);
    // Down to the lowest point takes a quarter of a period.
    let quarter = TAU * (1.0 / GRAVITY).sqrt() / 4.0;
    while world.position(hinge) > 0.0 {
        world.step();
    }
    assert!((world.time() - quarter).abs() < 0.002, "{}", world.time());
    let fastest = 0.01 * GRAVITY.sqrt();
    assert!((world.speed(hinge) + fastest).abs() < 1e-5);

    // A motor holds it at 30 degrees.
    let motor = world.motor("motor").unwrap();
    let angle = TAU / 12.0;
    world.set_joint(hinge, angle, 0.0);
    world.command(motor, GRAVITY * angle.sin());
    world.run_until(world.time() + 0.2);
    assert!((world.position(hinge) - angle).abs() < 1e-5);
}

#[test]
fn looking_changes_nothing_and_shows_the_present() {
    let (mut seen, mut unseen) = (world(), world());
    let brick = seen.body("brick").unwrap();
    let mut before = seen.pose(brick);
    for _ in 0..500 {
        seen.step();
        unseen.step();
        // Half a step ahead would show as half of the way.
        let now = seen.pose(brick);
        let middle = (now.position.z - before.position.z) / 0.001;
        assert!((middle - (seen.velocity(brick).z + GRAVITY * 0.0005)).abs() < 1e-9);
        before = now;
    }
    assert_eq!(seen.pose(brick), unseen.pose(brick));
    seen.reset();
    assert_eq!((seen.time(), seen.pose(brick).position.z), (0.0, 10.0));
}

#[test]
fn it_says_what_is_wrong() {
    assert!(matches!(
        Simulation::from_xml("<nonsense/>"),
        Err(Error::World(_))
    ));
    let mut world = world();
    assert!(matches!(
        world.body("cat"),
        Err(Error::Unknown { kind: "body", .. })
    ));
    assert!(matches!(
        world.motion_sensor("accel", "gyro"),
        Err(Error::Different { .. })
    ));
    let pendulum = world.body("pendulum").unwrap();
    let zero = Vector3::zeros();
    let there = Pose::identity();
    assert!(matches!(
        world.place(pendulum, &there, &zero, &zero),
        Err(Error::NotFree)
    ));
}

#[test]
fn a_real_sensor_is_as_wrong_as_it_was_told() {
    let still = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, 0.0, 100.0),
    };
    let dt = 0.01;
    let gyro = Errors {
        noise: 0.02,
        offset: Vector3::new(0.1, 0.2, 0.3),
        drift: 0.003,
        ..Errors::default()
    };
    let accel = Errors {
        limit: 80.0,
        ..Errors::default()
    };
    let (runs, count) = (2000, 100);
    let (mut noise, mut drift) = (0.0, 0.0);
    for seed in 0..runs {
        let mut sensor = RealImu::new(ImuErrors { gyro, accel }, seed);
        let mut sum = Vector3::zeros();
        for _ in 0..count {
            let read = sensor.read(&still, dt);
            assert_eq!(read.accel.z.to_bits(), 80_f64.to_bits());
            sum += read.gyro - sensor.errors().gyro.offset;
        }
        // After one second.
        noise += (sum / f64::from(count)).norm_squared() / 3.0;
        drift += (sensor.errors().gyro.offset - gyro.offset).norm_squared() / 3.0;
    }
    let sigma = |sum: f64| (sum / runs as f64).sqrt();
    assert!((sigma(noise) / 0.02 - 1.0).abs() < 0.04);
    assert!((sigma(drift) / 0.003 - 1.0).abs() < 0.04);
}

#[test]
fn a_real_sensor_reads_in_steps() {
    let errors = Errors {
        resolution: 0.5,
        ..Errors::default()
    };
    let exact = Imu {
        gyro: Vector3::new(0.2, 0.3, -1.3),
        accel: Vector3::zeros(),
    };
    let errors = ImuErrors {
        gyro: errors,
        accel: errors,
    };
    let read = RealImu::new(errors, 1).read(&exact, 0.1);
    assert_eq!(read.gyro, Vector3::new(0.0, 0.5, -1.5));
}

/// A spring that is too stiff for the time step.
const STIFF: &str = r#"
<mujoco>
  <option timestep="0.01"/>
  <worldbody>
    <body pos="0 0 1">
      <joint name="spring" type="slide" axis="0 0 1" stiffness="100000"/>
      <geom type="sphere" size="0.05" mass="1"/>
    </body>
  </worldbody>
</mujoco>"#;

#[test]
fn it_says_when_it_breaks_down() {
    let mut world = Simulation::from_xml(STIFF).unwrap();
    // Each time that it does, and not only the first time.
    for _ in 0..2 {
        let steps = (0..100).take_while(|_| world.try_step().is_ok()).count();
        assert!((1..20).contains(&steps), "{steps}");
    }

    let nan = Vector3::x() * f64::NAN;
    let zero = Vector3::zeros();
    let mut world = self::world();
    let brick = world.body("brick").unwrap();
    let there = Pose::new(nan, Rotation::identity());
    world.place(brick, &there, &zero, &zero).unwrap();
    // Also in the very first step.
    assert!(matches!(
        world.try_step(),
        Err(Error::BrokeDown { time: 0.0 })
    ));
    assert!(world.try_step().is_ok());
    world.push(
        brick,
        &Wrench {
            force: nan,
            torque: zero,
        },
    );
    assert!(world.try_step().is_err());

    let mut world = self::world();
    let motor = world.motor("motor").unwrap();
    world.command(motor, f64::NAN);
    assert!(world.try_step().is_err());
    world.command(motor, 0.0);
    assert!(world.try_step().is_ok());
}

#[test]
#[should_panic(expected = "the simulation broke down")]
fn waiting_for_a_time_that_never_comes_ends() {
    Simulation::from_xml(STIFF).unwrap().run_until(1.0);
}
