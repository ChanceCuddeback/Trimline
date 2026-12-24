use embassy_futures::select::select;
use embassy_time::{Duration, Instant, Timer};
use surf::{
    RideExt, Rider, Sample, Sink,
    control::Timed,
    ops::map,
    sim::Sim,
    time::{Sampler, Sensor},
    wave::Latest,
};
use trimline::{
    attitude::{Attitude, AttitudeFilter, Brief, Noise},
    imu::Imu,
};
use trimline_sim::{Body, ImuErrors, MotionSensor, Motor, RealImu, Simulation};

const PERIOD: Duration = Duration::from_millis(5);

/// What a chip needs from the reading to the command.
const DELAY: Duration = Duration::from_millis(1);

/// The tilt of everything at some time, in degrees.
pub(crate) struct Moment {
    /// In seconds.
    pub(crate) time: f64,
    pub(crate) base: f64,
    pub(crate) platform: f64,
    /// What the filter thinks that the platform's tilt is.
    pub(crate) believed: f64,
}

/// Stands in for the driver of a sensor.
struct Board {
    world: Sim<Simulation>,
    place: MotionSensor,
    sensor: RealImu,
}

impl Sensor for Board {
    type Value = Imu<f32>;

    async fn read(&mut self) -> Imu<f32> {
        let exact = self.world.with(|world| world.imu(self.place));
        let read = self.sensor.read(&exact, PERIOD.as_micros() as f64 * 1e-6);
        Imu {
            gyro: read.gyro.cast(),
            accel: read.accel.cast(),
        }
    }
}

/// Stands in for the driver of the motors.
struct Motors {
    world: Sim<Simulation>,
    motors: [Motor; 2],
}

impl Sink<Sample<[f32; 2]>> for Motors {
    async fn put(&mut self, torques: Sample<[f32; 2]>) {
        Timer::after(DELAY).await;
        self.world.with(|world| {
            for (motor, torque) in self.motors.into_iter().zip(torques.value) {
                world.command(motor, f64::from(torque));
            }
        });
    }
}

/// Torques in Nm that turn the platform back, like a spring with a damper.
fn level(seen: &Brief<f32>) -> [f32; 2] {
    let up = seen.up();
    // Its axes to the left and right of up.
    [
        -0.6 * up.y - 0.03 * seen.rate.x,
        0.6 * up.x - 0.03 * seen.rate.y,
    ]
}

/// Runs for some seconds. After two of them, the base starts to sway by 15 degrees.
pub(crate) fn run(seconds: u64, motors_on: bool) -> Vec<Moment> {
    let mut world = Simulation::from_xml(include_str!("world.xml")).expect("a valid world");
    let known = "it is in the description";
    let bodies: [Body; 2] = ["base", "platform"].map(|name| world.body(name).expect(known));
    let hands = ["tilt roll", "tilt pitch"].map(|name| world.motor(name).expect(known));
    let motors = ["roll motor", "pitch motor"].map(|name| world.motor(name).expect(known));
    let place = world.motion_sensor("gyro", "accel").expect(known);
    let step = Duration::from_micros((world.time_step() * 1e6).round() as u64);
    world.step();

    let mut errors = ImuErrors::cheap(3);
    // Nobody can find these from the readings, so somebody has calibrated it.
    errors.accel.offset.fill(0.0);
    errors.accel.matrix.fill_with_identity();

    let sim = Sim::new(world, step);
    let world = sim.clone();
    sim.run(async move |_| {
        let attitude = Latest::<_, 2>::new();
        let board = Board {
            world: world.clone(),
            place,
            sensor: RealImu::new(errors, 5),
        };
        let filter = Timed::new(AttitudeFilter::new(Noise::default()));
        let brief = filter.then(map(|attitude: Attitude<f32>| attitude.brief()));
        let estimate = Rider::new(Sampler::every(PERIOD, board), brief, attitude.tx());
        let motors = Motors {
            world: world.clone(),
            motors,
        };
        let control = map(move |seen: Brief<f32>| if motors_on { level(&seen) } else { [0.0; 2] });
        let steer = Rider::new(attitude.rx(), control, motors);

        let mut moments = vec![];
        let mut watch = attitude.rx();
        let story = async {
            while Instant::now().as_secs() < seconds {
                let seen = surf::Source::next(&mut watch).await;
                let time = seen.at.as_micros() as f64 * 1e-6;
                let sway = (time - 2.0).clamp(0.0, 1.0) * 15_f64.to_radians();
                moments.push(world.with(|world| {
                    world.command(hands[0], sway * (2.0 * time).sin());
                    world.command(hands[1], sway * (1.3 * time).cos());
                    let [base, platform] = bodies.map(|body| tilt(world, body));
                    let believed = f64::from(seen.value.up().z.clamp(-1.0, 1.0).acos());
                    Moment {
                        time,
                        base,
                        platform,
                        believed: believed.to_degrees(),
                    }
                }));
            }
        };
        select(select(estimate.run(), steer.run()), story).await;
        moments
    })
}

fn tilt(world: &mut Simulation, body: Body) -> f64 {
    let up = world
        .pose(body)
        .rotation
        .act(&trimline::nalgebra::Vector3::z());
    up.z.clamp(-1.0, 1.0).acos().to_degrees()
}
