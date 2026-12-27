# Decisions

What was decided, when, and why.

## Rotations and poses are our own (December 2026)

There are several Rust libraries for Lie groups. The question was whether to use one.

- **`helicoid`** fits best: no heap, no `unsafe`, very careful numerics. But in `f32` it computes sines and angles in `f64`, which a Cortex-M4F does in
  software. And a planner of Skeg cannot take slopes through it without an adapter, because it has a number type of its own.
- **`lie-geometry`** is closest to the C++ library `manif`, but it needs a heap, and only exists as a repository.
- **`nalgebra`** has rotations, but no Jacobians.

Instructions on an emulated Cortex-M4F, in `f32`, for a first version of ours:

| | ours | `helicoid` 0.0.17 | `nalgebra` 0.35 |
|---|---|---|---|
| exponential | 151 | 422 | 2 596 |
| logarithm | 156 | 2 114 | 234 |
| right Jacobian | 211 | 101 | |
| product | 42 | 37 | 37 |

So we wrote the few functions that we need. `helicoid` checks them in the tests: 20 000 random rotations and poses agree to within 2e-14, and mostly to the last
digit or two.

## The conventions of `manif`

Rotations lead from the body to the world. Steps are along the axes of the body and get multiplied from the right. The step of a pose has the
movement first. `manif` does all of this too, and the paper behind it is a good introduction: Solà et al., "A micro Lie theory for state estimation in robotics",
[arXiv 1812.01537](https://arxiv.org/abs/1812.01537).

Two differences: a [`Pose`](../crates/trimline/src/pose.rs) keeps its public parts `position` and `rotation`, and there is no `+`. It is called `plus`, because it is not
the sum of anything.

## Guidance aims at a point ahead (December 2026)

Both followers steer towards a point that is a lookahead distance ahead of the closest one, along the direction of the path. That is one idea with one number to choose
for the ground and for the air, and it comes with a proof that it gets to the path from any distance.

- **Pure pursuit** looks for the point where a circle around the robot meets the path. There is none if the robot is too far away, and it cuts bends.
- **A feedback in proportion to the distance** (Samson, Kanayama) has a proof too, but only without a limit for the curvature. From far away it asks for more than the
  robot can do, and drives circles.

On the ground, the curvature of the path and the turning of the aim get added in advance, so no error remains on a circle.

## Planners count in whole numbers, and with a seed (December 2026)

`AStar` measures lengths in whole numbers, with 239 / 169 in place of √2. So the order of the search is the same everywhere, and the result is
within 0.001 % of the shortest way over middles of cells. Only the first and the last leg get rounded, because they go to the real start and goal: by up to 2 % of a cell for both. `RrtStar` has its own random numbers from a seed, so that a recording gives the same result again. Its neighbors are the closest ones by
count and not by distance, because then it does not have to know the volume or the number of dimensions of the space.

## A body steps in the turn vector of each step (December 2026)

`Body::step` uses the `rk4` of Skeg for the position, the velocity, the turning rate, and the turn vector since the start of the step. Only at the end, that vector
becomes a rotation. So the result always is one, the error has fourth order, and there is no second solver to test. A quaternion as four plain numbers would have to be
corrected after each step.

Velocity is along the axes of the world, because then gravity and flying straight on are simple. Force is along those of the body, because that is where motors are.

## Pointing works with turn vectors, and gets its target with each input (December 2026)

- **The error is the turn vector to the target,** and not the vector part of a quaternion, or of a matrix. Both grow more slowly than the angle, and the
  one of a matrix shrinks beyond a quarter turn. With a turn vector, the angle follows the same spring and damper for any size of the turn, so the bandwidth is what was asked for.
- **It is not a `StateFeedback` of Skeg,** although the gains are the same. The limits have to come after the torque that the inertia and the target add, and the rate of the
  target has to be turned to the axes of the body.
- **The target is part of the input,** as for the `Pid` of Skeg. A recording of the inputs is enough to repeat everything. That is also why `Pointing` is no `Policy`: it would
  need to have a target inside.
- **There is no integral.** Together with torque limits and large turns, it would need a rule for when to stop. A filter that estimates the torque from outside is the better place.

## The simulator is a package of its own (December 2026)

`sim` uses [MuJoCo](https://mujoco.org), which many robotics projects use, with contacts, joints and motors. Its bindings `mujoco-rs` need no `unsafe` in our code. It stays outside of
the workspace for two reasons: it needs a library in C, which nobody who only wants the math should have to install, and Surf's simulated clock must never get into a program with
a real one.

What it found at once: the attitude filter needs 5 s at rest for its best accuracy, and not 1 s, as its docs said. Our own simulated worlds had rested for 5 s, so nobody noticed.

## The attitude filter averages before it corrects (December 2026)

A critical review found that the first version got lost in ordinary situations. Both versions in the same simulations, with the error of the tilt:

| Situation | Before | Now |
|---|---|---|
| lying still at a tilt for two minutes, in `f32`, at 200 readings per second | lost in 19 of 20 cases | 0.05° |
| vibration of 5 m/s² at about 100 Hz | 2.3°, and 7.7° at worst | 0.03°, and 0.15° at worst |
| at the end of a bend of 20 s with 2 m/s², after a minute of rest | 11.6° | 6.1° |
| what it takes for the gyroscope's offset after that bend | 10.9 °/s too much, for good | right |
| the offset has changed by 4 °/s, after 90 s of rest | 5.5° | 0.02° |

- **It carries the square root of its covariance,** as all filters of Skeg do since 0.1.1. The yaw becomes very uncertain, because nothing shows it. At a tilt, that is in the same
  numbers as the angles that are known well, and `f32` does not have enough digits for both.
- **It averages the accelerometer over 0.1 s,** turned along with the device, and corrects once with that. It used to correct with every reading and to count each for less. That does not
  let vibration cancel out, and it made a single reading decide whether the device is still.
- **Rest teaches the offsets of all three axes,** because something that lies still does not turn. The price is that something that turns steadily and slowly must not count as still.
  [`Noise::rest`](../crates/trimline/src/attitude.rs) says how sure that is, and infinity turns it off.
- **A minute of rest that contradicts what it knows makes it learn anew.** Shorter ones can be a bend.

What stays is what nobody can see from inside: a steady push looks like a tilt.

## The state of a body has its position along the world (December 2026)

A step of a `BodyState` moves the position along the axes of the world, although one of a `Pose` moves along those of the body. With steps of a pose, a filter that sees only positions
believes that these tell something about how the body is turned, and becomes sure of a heading that it cannot know. (That is a known weakness of extended Kalman filters for `SE(3)`:
their linear equations depend on the present guess.) A pose is right for what is measured from the body.

## Navigation is an error-state filter in the axes of the Earth (December 2026)

It is made for a small drone with cheap sensors. The equations are those of Groves for ECEF. What was decided on top of that:

- **27 errors.** Groves publishes filters with 15 states, and 17 for one that uses the distances to the satellites. The rest are the scales and skews of his model of a sensor. On his data with his cheap sensor,
  the typical error of the velocity falls from 0.15 m/s to 0.08 to 0.10 m/s with them. The size is a parameter, because a small chip cannot afford all.
- **Only what can be known.** Each sensor has three skews and not six. The other three say how it is turned in its case. Nothing shows that, so it ends up in the orientation, and has to be found at
  a workbench.
- **The error of the orientation is a step of our `Rotation`,** about the axes of the body. Groves has it along those of the Earth. With the same states, both give the same results.
- **The position is `f64`, all else can be `f32`.** An `f32` has steps of half a meter at the surface of the Earth. Ten minutes of flight in both differ by less than 2 cm.
- **Coning and sculling: small rotations instead of a sum of turn vectors.** Savage's sum is the usual way. In our test, it left 3.5 % of the drift that a wobble causes, and the product of rotations leaves 0.01 %, because
  it is exact in how the parts add up. It costs an exponential per reading.
- **A late fix is compared with where the body was,** and the equations tell how errors of today showed at that time. PX4 and ArduPilot run the whole filter in the past instead, and predict from there. That needs
  a second filter for the present, and is no more exact as long as the noise of the motion sensor in 0.2 s is small.

**Alignment comes in two steps,** as Groves has it: a coarse one, and then the filter itself. The coarse one does not have to be good, because the filter copes with 40°. In flight, `Aligner` solves Wahba's problem: the turn that makes the
velocities from the satellites fit to what the body felt. It takes the differences to the average, so that it needs no velocity to begin with, and it knows what offsets and scales do to the result.
The alternative was a set of filters that each believe in another heading. That costs many times more on a chip, and needs a rule to pick one. Finding north from the turn of the Earth does not work with cheap sensors: it
turns by 15° per hour, and they are off by more than 100° per hour.

**How it was checked.** The drives and the sizes of all errors come from the software for the book of Groves. They are motions, so the tests make the readings from them. The filter that it is compared with is
written anew from his equations. On the same readings, it agrees with his own program to 0.003 mm over four runs, and one of them is a test. Drones come from formulas, where everything is known. Over 20 flights, the squared error compared to what the filter claims is 0.97,
and 1 is perfect.

## Navigation is judged by recorded flights (December 2026)

Simulated sensors only have the errors that somebody thought of. So `trimline-lab` flies the algorithms through 36 recordings of a racing drone. [Its README](../crates/trimline-lab/README.md) has the method and the results.

- **The data is "Race Against the Machine" of the TII in Abu Dhabi.** It has a motion sensor with 500 readings per second in an ordinary flight controller, cameras that see the drone to within a millimeter, up to 21 m/s, and a license that allows to pass flights on (CC BY 4.0).
  The well-known sets from Zurich fit less. The one of a drone above the streets (Zurich Urban MAV) has a real receiver, but its motion sensor is listed with only 10 readings per second. EuRoC is slow, and has no receiver either.
- **The receiver is made up,** because the drone flies in a hall. Its errors last for minutes, as those of real ones. No filter can take them away, so the results with a cheap receiver say little about the filter. Those with a precise one, and above all those
  without satellites, say more.
- **CEP and RMS are both reported.** The CEP says what is usual, and the RMS and the CEP95 punish rare large errors. They are counted, and not worked out from each other.
- **Settings are chosen on the odd flights, and reported on the even ones.** Otherwise, the report would praise what it was tuned for.
- **Differences count over whole flights.** Samples of one flight are not independent. The interval comes from drawing flights anew, with both algorithms on the same flights.

What it showed at once: the default noise was that of a datasheet, and far too small. The filter was hundreds of times more certain than it should have been, its tilt was off by 5° instead of 1°, and its positions by twice as much. In the simulations, everything was fine.
Now the default is for real sensors, and the simulations say what theirs is.

The flight controller also filters its accelerometer at about 10 Hz, and so hides fast pushes. To undo that makes the velocity better, but whether the drift without satellites gets smaller is not proven with these flights. So it stays in `trimline-lab` for now.

## The noise is learned in flight (December 2026)

`LearningNavigator` finds out how much each sensor scatters and drifts, instead of a figure that somebody tuned. The math is in `skeg::learn`, because it fits any filter.

- **Maximum likelihood, one reading at a time.** The alternatives: comparing the size of the residuals with what was expected cannot tell whether the motion or the receiver is worse. Variational Bayes usually learns only the receiver. Several filters with different noise next to
  each other cost one filter each. Particle filters and factor graphs do not learn it at all, they need the same figures.
- **It learns the drifts of both sensors too.** Without that, it blamed nothing for slow errors of the accelerometer, and the squared error of the velocity was three times what it claimed. A drift shows slowly, so its first guess counts more.
- **It starts with too much noise.** With too little, it takes wrong offsets for certain in the first seconds.
- **If a sensor turns out to be worse, the filter gets less sure of the past. If it turns out to be better, it does not get surer.** Doing both diverged on recorded flights.
- **What a receiver claims and does not show is a lasting error.** The filter cannot find it, but `covariance` adds it.

Its own settings hardly matter: a memory of 100 to 1000 fixes and doubts of 3 to 100 gave about the same results on the flights for tuning.

## The air tells how fast a drone is (December 2026)

The rotors of a drone hold it back in proportion to its speed through the air, and its accelerometer feels that along x and y. `feel_air` compares this with what the navigator believes. So the error of the velocity stays bounded without satellites, and that of the position grows with time instead of its square and faster.

- **Wind and resistance are part of the state,** as the last three errors. Without them, wind would be taken for velocity, and somebody would have to measure the drag. With satellites, both show while the drone turns or changes its speed.
- **Only one figure for the drag,** the same as for control in `rotors::Drag`. On most of the 36 flights, a line through zero fits to 0.1 to 0.35 m/s² up to 10 m/s. At 20 m/s it gets rough, so the noise grows with the speed.
- **Averages instead of single readings,** five times per second. The vibration cancels out, and it takes three quarters of the time of a fix each time.
- **The learner does not learn from it.** It takes what is left over for random, but errors of a model last for seconds. When it did learn from it, it blamed the drifts of the sensors, and flights got lost. `NoiseLearner::correct_only` in Skeg came from that.
- **It ignores what a vertical draught could explain.** A body that leans feels air from above or below along x and y too. Without this, the height got worse on the flights for tuning, and the drag came out more than 20 % too large in a simulation with rising air.
- **The user says when it flies.** On the ground, the floor pushes instead of the air, and nothing in the readings tells that apart for certain.

## A barometer holds the height (December 2026)

Without satellites, the simulated drones came down because of their height, not because of their place on the map. `feel_pressure` takes the plain pressure in Pa.

- **One more error, for the offset.** It begins with 300 m of doubt, because of the weather and because maps and satellites count heights from different surfaces. So nobody has to set a barometer to zero.
- **No error for the speed.** Air that rushes past changes the pressure with the square of the speed. An error for that was tried and helped nothing with a usual case. With a case that leaks three times as much, the height got worse with it, because it is in truth another number for each side of the drone.
- **It only teaches about itself.** Gusts and propellers make errors that last for a second. When the learner was free to blame the motion for them, flights got lost. `NoiseLearner::correct_about` in Skeg came from that.
- **Averages of 0.2 s.** A correction costs the same for one reading as for ten.
- **The barometer of the trials is made up.** No public recording that could be reached has a drone with a barometer, a fast motion sensor and an exact truth. Its errors are larger than those that the navigator knows about, on purpose.

## Flying (December 2026)

From a goal to the motors in four steps: `Flight` (how much to push and how to lean), `Pointing` (the torque), `Mixer` (the thrust of each rotor), `Propeller` (its speed). Each one works alone, and can be replaced.

- **Which part went where.** To share out demands among actuators with limits fits any machine, so `Allocator` is in Skeg. What a rotor is, that yaw matters least, and that a drone has to lean are about bodies in space, so they are here.
- **Rotations and not angles.** The error is a turn between two rotations (geometric control, T. Lee and others, 2010), so there is no angle at which it stops working. Only the limit for leaning remains, and that is on purpose.
- **What is known beforehand is not left to the feedback.** The trajectory tells the acceleration, the jerk gives the turning rate, and the drag of the rotors is allowed for (M. Faessler and others, 2018). With the same drag in both directions across, that has an exact solution. In a test at 10 m/s,
  the error is below 2 cm with it, and above 30 cm without.
- **At the limits, height comes first, and the turn around z last.** `Flight` keeps the height and goes sideways with what is left. `Mixer` gives up the turn around z, then thrust, and roll and pitch last.
- **The integral waits while a limit holds.** It only learns from what the drone can do.
- **There is no feedforward for the angular acceleration.** It would need the snap of the trajectory, and motors take 30 ms anyway.
- **Incremental control (INDI) is not in here.** It would feel wind at once instead of seeing the error first. It fits any system, so it would go into Skeg.

`sim/examples/drone` flies all of it together, on sensors that err. After 10 s without satellites in steady wind, half of them are off by less than 2 m if they feel the air, and by less than 8 m if they do not. But the height drifts, and a quarter flew into the ground. With a barometer, all of 200 landed. It found one mistake that no single test could show: to switch off the motors at the height where the ground should be. With a cheap receiver, that is up to several meters off.
