use std::path::Path;

use mujoco_rs::prelude::{MjData, MjModel, MjtJoint, MjtObjBase, MjtSensor, MjtWarning};
use trimline::{
    Pose, Rotation,
    body::Wrench,
    imu::Imu,
    nalgebra::{Quaternion, UnitQuaternion, Vector3},
};

/// Why something cannot be simulated.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// MuJoCo does not understand the description of the world. It says why.
    #[error("not a valid world: {0}")]
    World(String),
    /// Nothing of this kind has this name.
    #[error("there is no {kind} with the name {name:?}")]
    Unknown {
        /// What was looked for.
        kind: &'static str,
        /// Its name.
        name: String,
    },
    /// It has this name, but it is something else.
    #[error("{name:?} is not {wanted}")]
    Different {
        /// Its name.
        name: String,
        /// What it should be.
        wanted: &'static str,
    },
    /// Numbers grew without limit, or somebody put in something that is no number.
    #[error(
        "the simulation broke down {time} s after its start. Is a gain, a spring or the time step too large, \
         or was something put in that is not a number?"
    )]
    BrokeDown {
        /// When that happened, in seconds since the start.
        time: f64,
    },
    /// The body hangs on a joint or is fixed, so it cannot be put anywhere.
    #[error("the body cannot be moved freely")]
    NotFree,
}

/// A body of the world. See [`Simulation::body`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Body(usize);

/// A joint with one angle or one distance. See [`Simulation::joint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Joint {
    position: usize,
    speed: usize,
}

/// Something that pushes when it is told to. See [`Simulation::motor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Motor(usize);

/// A sensor. See [`Simulation::sensor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sensor {
    first: usize,
    count: usize,
}

/// A gyroscope and an accelerometer in the same place. See [`Simulation::motion_sensor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotionSensor {
    gyro: Sensor,
    accel: Sensor,
}

/// A simulated world. See the [crate docs](crate).
///
/// Look up bodies, joints, motors and sensors by their name once, and use what you get from then on. It only fits this
/// world.
///
/// Whatever you read shows the world as it is now. (MuJoCo by itself would show most of it as it was before the last step.)
pub struct Simulation {
    data: MjData<Box<MjModel>>,
    /// Whether something has moved since MuJoCo last computed the places and sensors.
    stale: bool,
}

impl std::fmt::Debug for Simulation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Simulation")
            .field("time", &self.time())
            .finish_non_exhaustive()
    }
}

impl Simulation {
    /// A world that is described in [MuJoCo's language](https://mujoco.readthedocs.io/en/stable/XMLreference.html).
    pub fn from_xml(xml: &str) -> Result<Self, Error> {
        MjModel::from_xml_string(xml)
            .map(Self::new)
            .map_err(|e| Error::World(e.to_string()))
    }

    /// Reads that description from a file. Files with meshes and textures are searched next to it. It can also be a URDF
    /// file.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, Error> {
        MjModel::from_xml(path)
            .map(Self::new)
            .map_err(|e| Error::World(e.to_string()))
    }

    fn new(model: MjModel) -> Self {
        Self {
            data: MjData::new(Box::new(model)),
            stale: true,
        }
    }

    /// Seconds since the start.
    pub fn time(&self) -> f64 {
        self.data.time()
    }

    /// How long a [step](Self::step) is, in seconds. The description says so, as `timestep`.
    pub fn time_step(&self) -> f64 {
        self.data.model().opt().timestep
    }

    /// Lets one step of time pass.
    ///
    /// # Panics
    ///
    /// If the simulation breaks down. See [`try_step`](Self::try_step).
    pub fn step(&mut self) {
        if let Err(error) = self.try_step() {
            panic!("{error}");
        }
    }

    /// Lets one step of time pass, for programs that go on if that fails, such as a search for good gains.
    ///
    /// # Errors
    ///
    /// If numbers grow without limit, for instance because a spring is too stiff for the [time step](Self::time_step), or if
    /// something is not a number. The world is back at its start then, or without the command that was no number.
    pub fn try_step(&mut self) -> Result<(), Error> {
        let time = self.time();
        self.data.step();
        self.stale = true;
        // MuJoCo itself would only write a warning to a file, and start over.
        let mut broken = false;
        for kind in [
            MjtWarning::mjWARN_BADQPOS,
            MjtWarning::mjWARN_BADQVEL,
            MjtWarning::mjWARN_BADQACC,
            MjtWarning::mjWARN_BADCTRL,
        ] {
            let warning = &mut self.data.warning_mut()[kind as usize];
            broken |= warning.number > 0;
            warning.number = 0;
        }
        if broken {
            return Err(Error::BrokeDown { time });
        }
        Ok(())
    }

    /// Lets time pass until `time`, in seconds since the start, to the nearest step.
    ///
    /// # Panics
    ///
    /// If the simulation breaks down. See [`try_step`](Self::try_step).
    pub fn run_until(&mut self, time: f64) {
        while self.time() + 0.5 * self.time_step() < time {
            self.step();
        }
    }

    /// Goes back to the start.
    pub fn reset(&mut self) {
        self.data.reset();
        self.stale = true;
    }

    /// What MuJoCo itself knows, for everything that is not in here.
    pub fn mujoco(&mut self) -> &mut MjData<Box<MjModel>> {
        // Whoever has this can change anything.
        self.stale = true;
        &mut self.data
    }

    fn fresh(&mut self) -> &MjData<Box<MjModel>> {
        if self.stale {
            self.data.forward();
            self.stale = false;
        }
        &self.data
    }

    fn find(&self, object: MjtObjBase, kind: &'static str, name: &str) -> Result<usize, Error> {
        self.data
            .model()
            .name_to_id(object, name)
            .ok_or_else(|| Error::Unknown {
                kind,
                name: name.into(),
            })
    }

    /// The body with this name.
    pub fn body(&self, name: &str) -> Result<Body, Error> {
        self.find(MjtObjBase::mjOBJ_BODY, "body", name).map(Body)
    }

    /// The joint with this name. It has to be a hinge or a slide.
    pub fn joint(&self, name: &str) -> Result<Joint, Error> {
        let id = self.find(MjtObjBase::mjOBJ_JOINT, "joint", name)?;
        let model = self.data.model();
        if !matches!(
            model.jnt_type()[id],
            MjtJoint::mjJNT_HINGE | MjtJoint::mjJNT_SLIDE
        ) {
            return Err(Error::Different {
                name: name.into(),
                wanted: "a hinge or a slide",
            });
        }
        Ok(Joint {
            position: index(model.jnt_qposadr()[id]),
            speed: index(model.jnt_dofadr()[id]),
        })
    }

    /// The motor with this name. (MuJoCo calls it an actuator.)
    pub fn motor(&self, name: &str) -> Result<Motor, Error> {
        self.find(MjtObjBase::mjOBJ_ACTUATOR, "motor", name)
            .map(Motor)
    }

    /// The sensor with this name.
    pub fn sensor(&self, name: &str) -> Result<Sensor, Error> {
        let id = self.find(MjtObjBase::mjOBJ_SENSOR, "sensor", name)?;
        let model = self.data.model();
        Ok(Sensor {
            first: index(model.sensor_adr()[id]),
            count: index(model.sensor_dim()[id]),
        })
    }

    /// The sensors with these names, of the kinds `gyro` and `accelerometer`. They should be at the same site.
    pub fn motion_sensor(&self, gyro: &str, accel: &str) -> Result<MotionSensor, Error> {
        let of_type = |name: &str, kind, wanted| {
            let id = self.find(MjtObjBase::mjOBJ_SENSOR, "sensor", name)?;
            if self.data.model().sensor_type()[id] != kind {
                return Err(Error::Different {
                    name: name.into(),
                    wanted,
                });
            }
            self.sensor(name)
        };
        Ok(MotionSensor {
            gyro: of_type(gyro, MjtSensor::mjSENS_GYRO, "a gyroscope")?,
            accel: of_type(accel, MjtSensor::mjSENS_ACCELEROMETER, "an accelerometer")?,
        })
    }

    /// Where a body is, and how it is turned. The position is that of its frame, which need not be its center of mass.
    pub fn pose(&mut self, body: Body) -> Pose<f64> {
        let data = self.fresh();
        pose(data.xpos()[body.0], data.xquat()[body.0])
    }

    /// How fast the frame of a body moves, in m/s along the axes of the world.
    pub fn velocity(&mut self, body: Body) -> Vector3<f64> {
        let [.., x, y, z] = self
            .fresh()
            .object_velocity(MjtObjBase::mjOBJ_XBODY, body.0, false);
        Vector3::new(x, y, z)
    }

    /// How fast a body turns about its own axes, in rad/s.
    pub fn rate(&mut self, body: Body) -> Vector3<f64> {
        let [x, y, z, ..] = self
            .fresh()
            .object_velocity(MjtObjBase::mjOBJ_XBODY, body.0, true);
        Vector3::new(x, y, z)
    }

    /// Puts a free body somewhere and lets it go with this `velocity`, in m/s along the axes of the world, and this `rate`, in
    /// rad/s about the axes of the body.
    ///
    /// # Errors
    ///
    /// If it does not have a `<freejoint/>`.
    pub fn place(
        &mut self,
        body: Body,
        pose: &Pose<f64>,
        velocity: &Vector3<f64>,
        rate: &Vector3<f64>,
    ) -> Result<(), Error> {
        let model = self.data.model();
        let joint = usize::try_from(model.body_jntadr()[body.0]).map_err(|_| Error::NotFree)?;
        if model.jnt_type()[joint] != MjtJoint::mjJNT_FREE {
            return Err(Error::NotFree);
        }
        let (position, speed) = (
            index(model.jnt_qposadr()[joint]),
            index(model.jnt_dofadr()[joint]),
        );
        let (w, v) = pose.rotation.quaternion();
        let turned = [w, v.x, v.y, v.z];
        let place = self.data.qpos_mut();
        place[position..position + 3].copy_from_slice(pose.position.as_slice());
        place[position + 3..position + 7].copy_from_slice(&turned);
        let motion = self.data.qvel_mut();
        motion[speed..speed + 3].copy_from_slice(velocity.as_slice());
        motion[speed + 3..speed + 6].copy_from_slice(rate.as_slice());
        self.stale = true;
        Ok(())
    }

    /// Pushes a body at its center of mass from now on, until it is called again.
    ///
    /// A [`Wrench`] is along the axes of the **body**, as it is turned now. The push does not turn along with it afterwards, so call this before
    /// every step if it should. For a force along the axes of the world, turn it with the inverse of the rotation.
    pub fn push(&mut self, body: Body, wrench: &Wrench<f64>) {
        let turned = self.pose(body).rotation;
        let push = &mut self.data.xfrc_applied_mut()[body.0];
        push[..3].copy_from_slice(turned.act(&wrench.force).as_slice());
        push[3..].copy_from_slice(turned.act(&wrench.torque).as_slice());
        self.stale = true;
    }

    /// The angle of a hinge in rad, or how far a slide is out in m.
    pub fn position(&self, joint: Joint) -> f64 {
        self.data.qpos()[joint.position]
    }

    /// How fast that changes, in rad/s or m/s.
    pub fn speed(&self, joint: Joint) -> f64 {
        self.data.qvel()[joint.speed]
    }

    /// Puts a joint into a position by hand, with this speed.
    pub fn set_joint(&mut self, joint: Joint, position: f64, speed: f64) {
        self.data.qpos_mut()[joint.position] = position;
        self.data.qvel_mut()[joint.speed] = speed;
        self.stale = true;
    }

    /// Tells a motor what to do from now on. What the number means, and its limits, are up to the description.
    pub fn command(&mut self, motor: Motor, value: f64) {
        self.data.ctrl_mut()[motor.0] = value;
        self.stale = true;
    }

    /// What a sensor reads. It is perfect, so add [errors](crate::Errors) if you want to know what a real one would do.
    pub fn read(&mut self, sensor: Sensor) -> &[f64] {
        &self.fresh().sensordata()[sensor.first..sensor.first + sensor.count]
    }

    /// What a motion sensor reads. It is perfect, so add [errors](crate::RealImu) if you want to know what a real one
    /// would do.
    pub fn imu(&mut self, sensor: MotionSensor) -> Imu<f64> {
        Imu {
            gyro: Vector3::from_column_slice(self.read(sensor.gyro)),
            accel: Vector3::from_column_slice(self.read(sensor.accel)),
        }
    }
}

/// MuJoCo has `i32` everywhere, and -1 only for what does not exist.
fn index(address: i32) -> usize {
    usize::try_from(address).expect("it exists")
}

fn pose(position: [f64; 3], [w, x, y, z]: [f64; 4]) -> Pose<f64> {
    let turned = UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z));
    Pose::new(position.into(), Rotation::from(turned))
}

/// With this, riders of Surf can run in the simulation: `surf::sim::Sim::new(simulation, step)`.
#[cfg(feature = "surf")]
impl surf::sim::World for Simulation {
    /// # Panics
    ///
    /// If `time` is not a whole number of [steps](Simulation::time_step), or if the simulation breaks down.
    fn step(&mut self, time: embassy_time::Duration) {
        let seconds = time.as_micros() as f64 * 1e-6;
        let steps = seconds / self.time_step();
        assert!(
            (steps - steps.round()).abs() < 1e-6,
            "a step of the clock has to be a whole number of steps of the world, which are {} s",
            self.time_step()
        );
        for _ in 0..steps.round() as u64 {
            Self::step(self);
        }
    }
}
