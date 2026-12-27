//! A drone flies a course, and only knows what its own sensors tell.
//!
//! `Autopilot` is what would run on the drone. It never sees anything but readings, fixes and the compass. The rest is the world.

use trimline_lab::{
    Random,
    barometer::{Barometer, Pressing},
    receiver::{Receiver, Running},
    recording::Moment as Truth,
};
use trimline_sim::{
    Body, Errors, ImuErrors, MotionSensor, RealImu, Simulation,
    trimline::{
        Rotation,
        attitude::{Attitude, AttitudeFilter, Noise},
        body::BodyState,
        flight::{Flight, Flying, Goal, Push},
        imu::Imu,
        nalgebra::{Matrix3, SVector, Vector3},
        navigation::{
            Aligned, Compass, Fix, Geodetic, LearningNavigator, Site, Uncertainty, gravity,
        },
        pointing::{Pointing, Tracking},
        rotors::{Drag, Mixer, Propeller, Rotors},
        skeg::{Controller, Elapsed},
        trajectory::{Chain, Moment, Quintic, Trajectory},
    },
};

const MASS: f64 = 0.8;
const FIELD: Geodetic = Geodetic {
    latitude: 0.584,
    longitude: -1.956,
    height: 340.0,
};
/// Seconds between two readings of the motion sensor.
const DT: f64 = 0.001;
/// How long it rests on the ground, to find out which way is up and where north is.
const REST: f64 = 8.0;
/// Seconds between two decisions about where to go.
const DECIDE: usize = 5;
/// Readings between two times that it uses the resistance of the air.
const FEEL: usize = 200;
/// Readings of the motion sensor between two of the barometer.
const PRESS: usize = 20;

/// What a flight has to cope with.
#[derive(Clone, Copy, Debug)]
pub struct Conditions {
    /// Its satellite receiver.
    pub receiver: Receiver,
    /// Steady wind in m/s, along x and y, and how much gusts add to that.
    pub wind: [f64; 2],
    /// Standard deviation of the gusts in m/s.
    pub gusts: f64,
    /// When the satellites are out of sight, in seconds since the start.
    pub hidden: Option<[f64; 2]>,
    /// Whether it uses the resistance of the air to know how fast it is.
    pub feels_air: bool,
    /// Whether it has a barometer.
    pub has_barometer: bool,
    /// Another number is another drone, with other errors of its sensors.
    pub seed: u64,
}

/// What happened, 100 times per second.
#[derive(Clone, Copy, Debug)]
pub struct Sight {
    /// In s since it was switched on.
    pub time: f64,
    /// Where it should have been, in m to the east, to the north and up.
    pub wanted: Vector3<f64>,
    /// Where it was.
    pub position: Vector3<f64>,
    /// Where it thought to be.
    pub believed: Vector3<f64>,
    /// How fast it was, in m/s.
    pub speed: f64,
    /// How far it leaned, in rad.
    pub lean: f64,
}

/// The way: up, through three gates, and back to where it began, 2 m above the ground.
pub fn course() -> Chain<Quintic<f32, 3>, 5> {
    let gate = |x: f32, y: f32, z: f32, vx: f32, vy: f32| Moment {
        position: Vector3::new(x, y, z),
        velocity: Vector3::new(vx, vy, 0.0),
        acceleration: Vector3::zeros(),
    };
    let gates = [
        (gate(0.0, 0.0, 0.06, 0.0, 0.0), 0.0),
        (gate(0.0, 0.0, 2.0, 0.0, 0.0), 3.0),
        (gate(12.0, 0.0, 3.0, 6.0, 3.0), 3.5),
        (gate(15.0, 10.0, 4.0, -3.0, 6.0), 2.2),
        (gate(2.0, 14.0, 3.0, -6.0, -2.0), 2.8),
        (gate(0.0, 0.0, 2.0, 0.0, 0.0), 4.0),
    ];
    let mut way = Chain::new();
    for pair in gates.windows(2) {
        let part = Quintic::new(&pair[0].0, &pair[1].0, pair[1].1).expect("numbers");
        way.push(part).expect("room for five");
    }
    way
}

/// All that runs on the drone.
struct Autopilot {
    attitude: AttitudeFilter<f32>,
    level: Option<Attitude<f32>>,
    navigator: Option<LearningNavigator<f32, 19, 10>>,
    site: Site,
    way: Chain<Quintic<f32, 3>, 5>,
    flight: Flight<f32>,
    pointing: Pointing<f32>,
    mixer: Mixer<f32, 4>,
    push: Option<Push<f32>>,
    /// For how long the ground seems to carry it, in s.
    carried: f32,
    has_landed: bool,
    feels_air: bool,
}

impl Autopilot {
    fn new(rotors: &Rotors<f32, 4>, inertia: Matrix3<f32>, drag: Drag<f32>) -> Self {
        Self {
            attitude: AttitudeFilter::new(Noise::default()),
            level: None,
            navigator: None,
            site: Site::new(&FIELD),
            way: course(),
            flight: Flight::new(MASS as f32, 2.0, 1.0)
                .with_limits([1.5, 15.0], 0.8)
                .with_integral(0.4, 4.0)
                .with_drag(drag),
            pointing: Pointing::new(inertia, 12.0, 1.0),
            mixer: Mixer::new(rotors),
            push: None,
            carried: 0.0,
            has_landed: false,
            feels_air: false,
        }
    }

    /// The compass is only good on the ground, because the motors disturb it.
    fn begin(&mut self, compass: &Compass<f32>) {
        let level = self.level.expect("it rested");
        let aligned = Aligned::on_ground(&FIELD, 0.5, &level, compass).expect("a field");
        let uncertainty: Uncertainty<f32> = aligned.uncertainty;
        self.navigator = Some(LearningNavigator::new(aligned.state, &uncertainty));
    }

    fn receive(&mut self, fix: &Fix<f32>, age: f32) {
        if let Some(navigator) = &mut self.navigator {
            navigator.receive(fix, age);
        }
    }

    /// A reading of the barometer in Pa.
    fn press(&mut self, pascals: f32) {
        if let Some(navigator) = &mut self.navigator {
            navigator.feel_pressure(pascals);
        }
    }

    fn located(&self) -> Option<BodyState<f32>> {
        let navigator = self.navigator.as_ref()?;
        Some(self.site.locate(&navigator.now()))
    }

    /// Sinks slowly until the ground carries it. How high it is, it only knows as well as its receiver does.
    fn land(&mut self, motion: &BodyState<f32>) -> Goal<f32> {
        let weight = MASS as f32 * 9.8;
        let is_light = self.push.is_some_and(|push| push.thrust < 0.6 * weight);
        if is_light && motion.velocity.z > -0.25 {
            self.carried += DT as f32 * DECIDE as f32;
        } else {
            self.carried = 0.0;
        }
        self.has_landed = self.carried > 0.5;
        let above = Vector3::new(0.0, 0.0, motion.pose.position.z);
        Goal {
            velocity: Vector3::new(0.0, 0.0, -0.5),
            ..Goal::hold(above, 0.0)
        }
    }

    /// The thrust of each rotor, after a reading. `None` as long as it stays on the ground.
    fn fly(&mut self, reading: &Imu<f32>, tick: usize, since: f32) -> Option<SVector<f32, 4>> {
        let elapsed = Elapsed::seconds(DT as f32);
        let Some(navigator) = &mut self.navigator else {
            self.level = self.attitude.step(reading, elapsed).or(self.level);
            return None;
        };
        navigator.step(reading, elapsed)?;
        // Not on the ground, because that pushes as well. The first second is take-off.
        if self.feels_air && tick.is_multiple_of(FEEL) && since > 1.0 && !self.has_landed {
            navigator.feel_air();
        }
        let motion = self.site.locate(&navigator.now());
        if since < 0.0 || self.has_landed {
            return None;
        }
        if tick.is_multiple_of(DECIDE) || self.push.is_none() {
            let goal = if since < self.way.duration() {
                Goal::along(&self.way, since, 0.0)?
            } else {
                self.land(&motion)
            };
            let elapsed = Elapsed::seconds(DT as f32 * DECIDE as f32);
            self.push = self.flight.step(&Flying { goal, motion }, elapsed);
        }
        let push = self.push?;
        let torque = self.pointing.command(&Tracking {
            target: push.target,
            rotation: motion.pose.rotation,
            rate: motion.rate,
        })?;
        Some(self.mixer.mix(push.thrust, &torque)?.thrusts)
    }
}

/// The parts of the world that MuJoCo does not know.
struct Surroundings {
    rotors: Rotors<f64, 4>,
    propeller: Propeller<f64>,
    /// In rad/s.
    speeds: SVector<f64, 4>,
    drag: Drag<f64>,
    gust: Vector3<f64>,
    random: Random,
    barometer: Pressing,
    /// Its own dice, so that the gusts are the same without it.
    dice: Random,
}

impl Surroundings {
    fn new(seed: u64) -> Self {
        let mut dice = Random::new(seed + 2000);
        Self {
            barometer: Barometer::USUAL.start(&mut dice),
            dice,
            rotors: Rotors::ring(0.13, 0.785, 0.015, [0.05, 5.0]),
            propeller: Propeller {
                lift: 1.5e-6,
                lag: 0.03,
            },
            speeds: SVector::zeros(),
            drag: Drag {
                across: 0.25,
                along: 0.0,
            },
            gust: Vector3::zeros(),
            random: Random::new(seed + 1000),
        }
    }

    /// How the air moves, in m/s.
    fn wind(&self, conditions: &Conditions) -> Vector3<f64> {
        let [x, y] = conditions.wind;
        Vector3::new(x, y, 0.0) + self.gust
    }

    /// What a barometer on the drone reads, in Pa. The wind gets into the case as well.
    fn pressure(&mut self, there: &Truth, site: &Site, conditions: &Conditions) -> f32 {
        let through = Truth {
            velocity: there.velocity - site.level().act(&self.wind(conditions)),
            ..*there
        };
        let height = Geodetic::from_ecef(&there.position).height;
        self.barometer.read(&through, height, &mut self.dice) as f32
    }

    /// Pushes the drone for the next step, with what the motors, the propellers and the air do.
    fn push(
        &mut self,
        world: &mut Simulation,
        drone: Body,
        thrusts: &SVector<f64, 4>,
        conditions: &Conditions,
    ) {
        for (speed, thrust) in self.speeds.iter_mut().zip(thrusts) {
            let wanted = self.propeller.speed(*thrust);
            *speed = self.propeller.follow(*speed, wanted, DT);
        }
        // Gusts last for about a second.
        let kept = (-DT).exp();
        let fresh = self.random.vector() * (conditions.gusts * (1.0 - kept * kept).sqrt());
        self.gust = self.gust * kept + fresh;
        let through = world.velocity(drone) - self.wind(conditions);
        let back = world.pose(drone).rotation.inverse();
        let mut push = self
            .rotors
            .wrench(&self.speeds.map(|speed| self.propeller.thrust(speed)));
        push.force += self.drag.force(&back.act(&through));
        world.push(drone, &push);
    }
}

/// Vibration makes both sensors scatter ten times more than their datasheets say.
fn shaken(seed: u64) -> ImuErrors {
    let cheap = ImuErrors::cheap(seed);
    let shaken = |errors: Errors| Errors {
        noise: errors.noise * 10.0,
        ..errors
    };
    ImuErrors {
        gyro: shaken(cheap.gyro),
        accel: shaken(cheap.accel),
    }
}

fn truth(world: &mut Simulation, drone: Body, site: &Site) -> Truth {
    let pose = world.pose(drone);
    Truth {
        position: site.to_ecef(&pose.position),
        velocity: site.level().act(&world.velocity(drone)),
        orientation: *site.level() * pose.rotation,
        rate: world.rate(drone),
    }
}

/// How it stood at the end.
#[derive(Clone, Copy, Debug)]
pub struct Landing {
    /// Whether it noticed the ground, and stopped its motors.
    pub is_noticed: bool,
    /// Where, in m.
    pub position: Vector3<f64>,
    /// How far it leans, in rad.
    pub lean: f64,
    /// How fast it still is, in m/s.
    pub speed: f64,
}

/// Rests, flies the course and lands. What happened on the course, and how it stood 2 s after it landed.
pub fn run(conditions: &Conditions) -> (Vec<Sight>, Landing) {
    // Gravity is as strong as at this place.
    let strength = gravity::<f64>(&FIELD.to_ecef()).norm();
    let description = include_str!("world.xml").replace("STRENGTH", &strength.to_string());
    let mut world = Simulation::from_xml(&description).expect("a world");
    let site = Site::new(&FIELD);
    let drone: Body = world.body("drone").expect("a drone");
    let chip: MotionSensor = world.motion_sensor("gyro", "accel").expect("a chip");
    let mut sensor = RealImu::new(shaken(conditions.seed), conditions.seed);
    let mut random = Random::new(conditions.seed);
    let mut receiver: Running = conditions.receiver.start(&mut random);

    let inertia = Matrix3::from_diagonal(&Vector3::new(0.0045, 0.005, 0.008));
    let mut surroundings = Surroundings::new(conditions.seed);
    let mut autopilot = Autopilot::new(
        &Rotors::ring(0.13, 0.785, 0.015, [0.05, 5.0]),
        inertia.map(|x| x as f32),
        Drag {
            across: 0.25,
            along: 0.0,
        },
    );
    autopilot.feels_air = conditions.feels_air;
    // It points down more than north, as in Arizona, and the compass is off by a few degrees.
    let field = Vector3::new(0.08, 0.48, -0.87);
    let off = Rotation::exp(&(random.vector() * 0.05));

    let mut waiting: Vec<(f64, Fix<f32>)> = vec![];
    let mut sights = vec![];
    let mut thrusts = SVector::zeros();
    let end = REST + 1.0 + f64::from(course().duration());
    let mut still = 0.0;
    for tick in 1.. {
        // Even with a height that is off by 10 m, it is down by then.
        if still > 2.0 || tick as f64 * DT > end + 40.0 {
            break;
        }
        if autopilot.has_landed {
            still += DT;
        }
        // The command of the last reading works during this step, so computing takes a whole one.
        surroundings.push(&mut world, drone, &thrusts, conditions);
        world.step();
        let time = tick as f64 * DT;

        let reading = sensor.read(&world.imu(chip), DT);
        let reading = Imu {
            gyro: reading.gyro.map(|x| x as f32),
            accel: reading.accel.map(|x| x as f32),
        };
        if tick == (REST / DT) as usize {
            let seen = off.act(&world.pose(drone).rotation.inverse().act(&field));
            autopilot.begin(&Compass {
                seen: seen.map(|x| x as f32),
                field: field.map(|x| x as f32),
                sigma: 0.05,
            });
        }
        let since = (time - REST - 1.0) as f32;
        let command = autopilot.fly(&reading, tick, since);
        thrusts = command.map_or_else(SVector::zeros, |thrusts| thrusts.map(f64::from));

        if conditions.has_barometer && tick.is_multiple_of(PRESS) {
            let there = truth(&mut world, drone, &site);
            autopilot.press(surroundings.pressure(&there, &site, conditions));
        }

        let is_hidden = conditions
            .hidden
            .is_some_and(|[from, to]| (from..to).contains(&time));
        if tick % ((1.0 / conditions.receiver.rate / DT) as usize) == 0 && !is_hidden {
            let there = truth(&mut world, drone, &site);
            waiting.push((time, receiver.fix(&there, &mut random)));
        }
        if let Some((taken, fix)) = waiting.first().copied()
            && time >= taken + conditions.receiver.late
        {
            autopilot.receive(&fix, (time - taken) as f32);
            waiting.remove(0);
        }

        if tick % 10 == 0
            && let Some(located) = autopilot.located()
            && (0.0..course().duration()).contains(&since)
            && let Some(wanted) = course().sample(since)
        {
            let pose = world.pose(drone);
            sights.push(Sight {
                time,
                wanted: wanted.position.map(f64::from),
                position: pose.position,
                believed: located.pose.position.map(f64::from),
                speed: world.velocity(drone).norm(),
                lean: pose.rotation.act(&Vector3::z()).z.acos(),
            });
        }
    }
    let pose = world.pose(drone);
    let landing = Landing {
        is_noticed: autopilot.has_landed,
        position: pose.position,
        lean: pose.rotation.act(&Vector3::z()).z.min(1.0).acos(),
        speed: world.velocity(drone).norm(),
    };
    (sights, landing)
}

/// The root of the mean square of a distance.
pub fn rms(distances: impl Iterator<Item = f64>) -> f64 {
    let (mut sum, mut count) = (0.0, 0.0);
    for distance in distances {
        sum += distance * distance;
        count += 1.0;
    }
    f64::sqrt(sum / count)
}
