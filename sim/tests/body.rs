//! Trimline's rigid body and pointing against MuJoCo, which computes the same in another way.

use trimline_sim::{
    Body, Simulation,
    trimline::{
        Manifold, Pose, Rotation,
        body::{self, Motion, Wrench},
        imu::GRAVITY,
        nalgebra::{Matrix3, Vector3},
        pointing::{Pointing, Slew, Tracking},
    },
};

/// A body that is different about each axis, and whose main axes are not its own.
const WORLD: &str = r#"
<mujoco>
  <option timestep="0.0005" gravity="0 0 -9.80665" integrator="RK4"/>
  <worldbody>
    <body name="body">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.5" fullinertia="0.03 0.02 0.045 0.001 0 0.002"/>
    </body>
  </worldbody>
</mujoco>"#;

fn inertia() -> Matrix3<f64> {
    Matrix3::new(
        0.03, 0.001, 0.0, //
        0.001, 0.02, 0.002, //
        0.0, 0.002, 0.045,
    )
}

fn motion(world: &mut Simulation, body: Body) -> Motion<f64> {
    Motion {
        pose: world.pose(body),
        velocity: world.velocity(body),
        rate: world.rate(body),
    }
}

/// Along the axes of the body, which is how Trimline has it.
fn push(world: &mut Simulation, body: Body, wrench: &Wrench<f64>) {
    let turned = world.pose(body).rotation;
    world.push(
        body,
        &turned.act(&wrench.force),
        &turned.act(&wrench.torque),
    );
}

#[test]
fn both_agree_on_how_a_body_tumbles() {
    let mut world = Simulation::from_xml(WORLD).unwrap();
    let there = world.body("body").unwrap();
    let here = body::Body::new(1.5, inertia()).with_gravity(Vector3::new(0.0, 0.0, -GRAVITY));
    let start = Motion {
        pose: Pose::new(
            Vector3::new(1.0, 2.0, 3.0),
            Rotation::exp(&Vector3::new(0.5, -1.0, 0.2)),
        ),
        velocity: Vector3::new(1.0, 0.0, 6.0),
        rate: Vector3::new(1.0, 4.0, -2.0),
    };
    world
        .place(there, &start.pose, &start.velocity, &start.rate)
        .unwrap();

    let mut mine = start;
    let mut furthest = 0.0_f64;
    for i in 0..4000 {
        let time = f64::from(i) * world.time_step();
        // The same at the beginning of the step in both, and then fixed to the world, as MuJoCo has it.
        let wrench = Wrench {
            force: Vector3::new(time.sin(), 0.5, 2.0),
            torque: Vector3::new(0.02, 0.03 * (3.0 * time).cos(), -0.01),
        };
        push(&mut world, there, &wrench);
        world.step();
        let turned = mine.pose.rotation;
        mine = here.step(&mine, world.time_step(), |motion| {
            let back = motion.pose.rotation.inverse() * turned;
            Wrench {
                force: back.act(&wrench.force),
                torque: back.act(&wrench.torque),
            }
        });
        let theirs = motion(&mut world, there);
        furthest = furthest.max(mine.minus(&theirs).norm());
    }
    // After 2 s in which it turned several times.
    assert!(furthest < 1e-6, "{furthest}");
    assert!(mine.minus(&start).norm() > 1.0);
}

#[test]
fn pointing_turns_a_simulated_body_along_a_slew() {
    let mut world = Simulation::from_xml(WORLD).unwrap();
    let body = world.body("body").unwrap();
    let from = Rotation::exp(&Vector3::new(0.3, 0.2, -0.5));
    // Almost all the way round.
    let to = from * Rotation::exp(&(Vector3::new(1.0, -2.0, 0.5).normalize() * 3.0));
    let zero = Vector3::zeros();
    world
        .place(body, &Pose::new(zero, from), &zero, &zero)
        .unwrap();

    let pointing = Pointing::new(inertia(), 20.0, 1.0);
    let slew = Slew::new(&from, &to, 2.0, 5.0).unwrap();
    let mut worst = 0.0_f64;
    let mut time = 0.0;
    while time < slew.duration() + 0.5 {
        let now = motion(&mut world, body);
        let target = slew.at(time);
        worst = worst.max(target.rotation.minus(&now.pose.rotation).norm());
        let torque = pointing
            .command(&Tracking {
                target,
                rotation: now.pose.rotation,
                rate: now.rate,
            })
            .unwrap();
        let force = zero;
        push(&mut world, body, &Wrench { force, torque });
        world.step();
        time = world.time();
    }
    assert!(worst < 1e-3, "{worst}");
    let end = motion(&mut world, body);
    assert!(to.minus(&end.pose.rotation).norm() < 1e-4 && end.rate.norm() < 1e-3);
}
