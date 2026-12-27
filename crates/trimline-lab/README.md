# trimline-lab

Judges navigation algorithms on recordings of real flights: how far off they are, and whether they know it.

```sh
python3 crates/trimline-lab/data/fetch.py flights                 # 570 MB, once
cargo run --release -p trimline-lab --bin report -- flights       # a few minutes
```

This page is the method. Whoever says that a change makes navigation better has to show it like this.

## The data

**36 flights of a racing drone** in a hall, 18 with a pilot and 18 without, with up to 21 m/s, from "Race Against the Machine" (Bosello et al., 2024, [source and license](data/README.md)).

- **The motion sensor is real.** It is that of an ordinary flight controller, 500 readings per second, with vibration, unknown offsets and scales, and the filters of Betaflight.
- **The truth is real.** Cameras see the place and the orientation 275 times per second, to within about a millimeter.
- **The satellite receiver is made up,** because there are no satellites in a hall. Its errors are partly new for each fix, and partly last for minutes, as those of a real one. See `receiver::Receiver`.
- **The barometer is made up too,** because the recordings have none. Its scatter and drift are those of two real chips on a table, from logs of PX4. How much the wind gets into its case and what the propellers do is a guess, from advice of PX4, and it differs from what the navigator believes. See
  `barometer::Barometer`.

The hall is put at a place on the Earth, with the x axis of the cameras to the east. So the algorithms calculate with all that belongs to navigation on the Earth. Gravity there is that of the hall, but nothing
shows whether the turn of the Earth is handled right. The tests of `trimline` do that.

## The reference

Clocks and axes of sensor and cameras have to be brought together first, see `recording`. That uses no navigation algorithm, only what both must have in common: turns, gravity and accelerations. The report shows for each flight what is left over.
On the 18 flights that count, it is 0.05 to 0.23 rad/s and 0.14 to 0.85 m/s², and the strength of gravity comes out as 9.70 to 9.99 m/s², where 9.79 is right. The fit cannot tell a constant tilt of the sensor in its case from a slope of the floor,
so do not trust angles below about half a degree. Positions of the reference are good to about a centimeter, because the place of the sensor in the drone is only known that well.

## The conditions

| Scenario | Receiver | What it shows | What counts |
|---|---|---|---|
| cheap receiver | half of its fixes within 1.6 m, 5 per second, 0.12 s late | what a user gets | every 0.1 s |
| precise receiver | about 2 cm (RTK), as often and as late | errors of the filter and the sensor, which the cheap receiver hides | every 0.1 s |
| 5 s without satellites | the precise one, but away for 5 of every 9 s | how good the inertial part is. **The one to look at first** | the last moment of each gap |
| 15 s without satellites | the precise one, but away for 15 of every 25 s | what keeps the drift small for longer | the last moment of each gap |

Every algorithm starts with an error that is drawn anew: 3 m, 0.3 m/s, 2° of tilt and 10° of heading on each axis (standard deviations). The first 5 s in the air do not count, nor does the ground. Each flight is flown 8 times, with other errors of start and receiver. They are the same ones for
all algorithms. The shortest flights end before the first gap is over, so they are not part of the last two scenarios.

## The figures

| Figure | Meaning |
|---|---|
| **CEP** | circular error probable: half of all positions on the map are closer to the truth than this |
| **CEP95** | the same for 95 % (also called R95) |
| **RMS, map** and **height** | the root of the mean squared distance. Large errors count more |
| **SEP** | the CEP with the height, so half of all positions are within this ball |
| **velocity, tilt, heading** | RMS as well |
| **claims** | the squared error divided by what the algorithm claims, per axis (NEES). 1 is honest. 100 means that it is ten times further off than it believes |

CEP and CEP95 are counted, and not worked out from the RMS. The well-known factors (CEP = 0.83 RMS, CEP95 = 1.73 RMS) only hold for errors that scatter evenly around the truth.

**Each CEP comes with an interval** that holds the true one with 95 % certainty. It is made by drawing whole flights anew, because the errors within a flight belong together: a thousand samples of one flight are not a thousand proofs.

**Two algorithms are compared flight by flight:** the last column is the CEP divided by that of the navigator with 27 errors, on the same flights. If all of the interval is below 1, the algorithm is better. If 1 is within it, nothing is proven.

## The rules

1. **Choose settings on the odd flights, report the even ones.** `report -- flights tune` shows the first, and `report -- flights` the second. Do not look at the second while you try things.
2. **A change is better if** the interval of the ratio is below 1 in at least one scenario, and above 1 in none.
3. **No algorithm may get lost.** The report says so if one has no answer, and for how many flights.
4. **It must be honest.** Claims for the precise receiver and without satellites belong between 0.3 and 5. If they are far above, the filter ignores new measurements when it matters.
5. **State the RMS next to the CEP.** If the CEP gets better and the RMS worse, there are more flights that go wrong.

CI flies one of the even flights and fails if it gets clearly worse (`tests/flight.rs`). That catches mistakes, and proves no progress.

## Results

18 flights that nothing was tuned on, December 2026. "Told" means that the noise of the motion sensor and the claims of the receiver are wrong by that factor.

| Cheap receiver | CEP | CEP95 | RMS, map | RMS, height | Velocity | Tilt | Heading | Claims: turn, velocity, position | CEP against 27 errors |
|---|---|---|---|---|---|---|---|---|---|
| receiver only | 1.60 m | 3.19 m | 1.89 m | 2.44 m | 3.39 m/s | | | | 1.03 to 1.22 |
| 15 errors | 1.45 m | 2.83 m | 1.70 m | 2.26 m | 0.36 m/s | 0.9° | 1.7° | 1.0, 2.1, 42 | 0.99 to 1.00 |
| 21 errors | 1.45 m | 2.84 m | 1.69 m | 2.25 m | 0.34 m/s | 0.9° | 1.7° | 0.7, 1.8, 42 | 1.00 to 1.00 |
| **27 errors** | **1.45 m** | 2.83 m | 1.69 m | 2.26 m | 0.33 m/s | 0.8° | 1.6° | 0.6, 1.7, 41 | |
| 27, aligned in flight | 1.46 m | 2.84 m | 1.70 m | 2.27 m | 0.33 m/s | 0.8° | 1.1° | 0.5, 1.7, 39 | 1.00 to 1.03 |
| 27, noise of a datasheet | 1.46 m | 2.82 m | 1.69 m | 2.39 m | 0.69 m/s | 5.2° | 3.2° | 301, 82, 50 | 0.98 to 1.03 |
| 27, accelerometer unfiltered | 1.46 m | 2.84 m | 1.69 m | 2.25 m | 0.28 m/s | 0.8° | 1.8° | 0.6, 1.2, 41 | 1.00 to 1.02 |
| 15, learns the noise | 1.49 m | 2.89 m | 1.73 m | 2.27 m | 0.33 m/s | 0.9° | 1.4° | 1.1, 1.4, 0.9 | 0.98 to 1.08 |
| **27, learns the noise** | **1.49 m** | 2.89 m | 1.73 m | 2.27 m | 0.31 m/s | 1.0° | 1.4° | 0.7, 1.4, 0.9 | 0.98 to 1.07 |
| 18, feels the air | 1.45 m | 2.83 m | 1.70 m | 2.26 m | 0.35 m/s | 0.9° | 1.4° | 0.9, 2.1, 41 | 0.99 to 1.00 |
| **18, learns and feels the air** | **1.49 m** | 2.89 m | 1.73 m | 2.27 m | 0.33 m/s | 0.9° | 1.3° | 1.2, 1.5, 0.9 | 0.98 to 1.08 |
| 30, learns and feels the air | 1.49 m | 2.89 m | 1.73 m | 2.28 m | 0.31 m/s | 1.0° | 1.3° | 0.7, 1.4, 0.9 | 0.98 to 1.07 |
| 16, barometer | 1.45 m | 2.83 m | 1.69 m | 2.22 m | 0.35 m/s | 0.9° | 1.7° | 1.0, 2.1, 44 | 0.99 to 1.00 |
| 16, learns, barometer | 1.49 m | 2.89 m | 1.73 m | 2.27 m | 0.33 m/s | 1.0° | 1.5° | 1.0, 1.3, 0.9 | 0.98 to 1.08 |
| **19, learns, air and barometer** | **1.49 m** | 2.89 m | 1.73 m | 2.27 m | 0.33 m/s | 0.9° | 1.3° | 1.0, 1.3, 0.9 | 0.98 to 1.08 |
| 31, learns, air and barometer | 1.49 m | 2.89 m | 1.73 m | 2.27 m | 0.31 m/s | 1.0° | 1.3° | 0.7, 1.2, 0.9 | 0.98 to 1.08 |
| 27, told a tenth of the noise | 1.46 m | 2.84 m | 1.70 m | 2.25 m | 0.34 m/s | 2.4° | 3.5° | 99, 160, 4092 | 1.00 to 1.01 |
| 27, told a tenth, learns | 1.49 m | 2.89 m | 1.73 m | 2.27 m | 0.31 m/s | 1.1° | 1.4° | 0.7, 1.5, 126 | 0.98 to 1.08 |
| 27, told ten times the noise | 1.46 m | 2.76 m | 1.67 m | 2.16 m | 0.40 m/s | 1.1° | 2.8° | 0.0, 0.0, 0.4 | 0.98 to 1.06 |
| 27, told ten times, learns | 1.50 m | 2.89 m | 1.73 m | 2.28 m | 0.32 m/s | 1.1° | 1.8° | 0.4, 0.9, 0.0 | 0.98 to 1.08 |

| Precise receiver | CEP | CEP95 | RMS, map | RMS, height | Velocity | Tilt | Heading | Claims | CEP against 27 errors |
|---|---|---|---|---|---|---|---|---|---|
| receiver only | 0.112 m | 0.991 m | 0.424 m | 0.136 m | 3.38 m/s | | | | 4.67 to 7.29 |
| 15 errors | 0.021 m | 0.084 m | 0.045 m | 0.039 m | 0.29 m/s | 0.8° | 1.3° | 1.5, 3.0, 3.6 | 1.00 to 1.04 |
| 21 errors | 0.021 m | 0.078 m | 0.042 m | 0.038 m | 0.27 m/s | 0.9° | 1.3° | 1.3, 2.7, 3.1 | 1.00 to 1.01 |
| **27 errors** | **0.021 m** | 0.077 m | 0.042 m | 0.038 m | 0.27 m/s | 0.9° | 1.3° | 1.1, 2.7, 3.0 | |
| 27, aligned in flight | 0.021 m | 0.078 m | 0.042 m | 0.038 m | 0.27 m/s | 0.9° | 1.1° | 1.0, 2.7, 3.1 | 1.00 to 1.03 |
| 27, noise of a datasheet | 0.039 m | 0.203 m | 0.094 m | 0.145 m | 0.44 m/s | 5.4° | 3.2° | 659, 259, 55 | 1.69 to 2.14 |
| 27, accelerometer unfiltered | 0.021 m | 0.053 m | 0.033 m | 0.036 m | 0.20 m/s | 0.8° | 1.6° | 1.1, 1.5, 2.1 | 0.89 to 1.02 |
| 15, learns the noise | 0.021 m | 0.082 m | 0.044 m | 0.035 m | 0.29 m/s | 0.9° | 1.0° | 1.7, 2.2, 1.4 | 0.97 to 1.00 |
| **27, learns the noise** | **0.021 m** | 0.077 m | 0.041 m | 0.035 m | 0.27 m/s | 1.2° | 1.1° | 1.4, 2.1, 1.3 | 0.96 to 0.99 |
| 18, feels the air | 0.021 m | 0.084 m | 0.045 m | 0.039 m | 0.29 m/s | 0.8° | 1.2° | 1.4, 3.0, 3.6 | 1.00 to 1.04 |
| **18, learns and feels the air** | **0.021 m** | 0.082 m | 0.043 m | 0.035 m | 0.29 m/s | 0.8° | 0.9° | 1.7, 2.2, 1.4 | 0.97 to 1.00 |
| 30, learns and feels the air | 0.021 m | 0.077 m | 0.041 m | 0.035 m | 0.27 m/s | 1.1° | 1.0° | 1.5, 2.1, 1.3 | 0.96 to 0.99 |
| 16, barometer | 0.021 m | 0.084 m | 0.045 m | 0.039 m | 0.29 m/s | 0.8° | 1.3° | 1.5, 3.0, 3.6 | 1.00 to 1.04 |
| 16, learns, barometer | 0.021 m | 0.084 m | 0.044 m | 0.035 m | 0.30 m/s | 0.9° | 1.2° | 1.5, 2.0, 1.3 | 0.98 to 1.02 |
| **19, learns, air and barometer** | **0.021 m** | 0.084 m | 0.044 m | 0.035 m | 0.30 m/s | 0.9° | 1.1° | 1.5, 2.0, 1.3 | 0.98 to 1.02 |
| 31, learns, air and barometer | 0.021 m | 0.077 m | 0.041 m | 0.035 m | 0.28 m/s | 1.1° | 1.1° | 1.3, 1.9, 1.3 | 0.97 to 1.00 |
| 27, told a tenth of the noise | 0.021 m | 0.077 m | 0.041 m | 0.037 m | 0.27 m/s | 2.6° | 3.5° | 232, 255, 280 | 1.00 to 1.02 |
| 27, told a tenth, learns | 0.021 m | 0.079 m | 0.042 m | 0.036 m | 0.28 m/s | 1.6° | 1.1° | 1.6, 2.3, 2.2 | 0.96 to 0.99 |
| 27, told ten times the noise | 0.022 m | 0.084 m | 0.046 m | 0.046 m | 0.30 m/s | 0.9° | 2.2° | 0.0, 0.0, 0.0 | 1.03 to 1.08 |
| 27, told ten times, learns | 0.021 m | 0.076 m | 0.041 m | 0.034 m | 0.27 m/s | 1.0° | 1.6° | 0.9, 1.5, 0.0 | 0.99 to 1.01 |

| 5 s without satellites | CEP | CEP95 | RMS, map | RMS, height | Velocity | Tilt | Heading | Claims | CEP against 27 errors |
|---|---|---|---|---|---|---|---|---|---|
| receiver only | 35.05 m | 77.75 m | 40.81 m | 6.92 m | 10.82 m/s | | | | 16.26 to 23.54 |
| 15 errors | 1.71 m | 9.13 m | 3.99 m | 3.61 m | 1.94 m/s | 1.4° | 2.0° | 1.2, 1.9, 1.8 | 0.98 to 1.14 |
| 21 errors | 1.68 m | 7.63 m | 3.46 m | 3.63 m | 1.83 m/s | 1.5° | 2.0° | 0.9, 1.7, 1.5 | 0.95 to 1.06 |
| **27 errors** | **1.70 m** (1.43 to 2.36) | 6.34 m | 3.15 m | 3.57 m | 1.74 m/s | 1.4° | 1.9° | 0.6, 1.5, 1.3 | |
| 27, aligned in flight | 1.58 m | 6.42 m | 3.20 m | 3.21 m | 1.64 m/s | 1.3° | 1.7° | 0.5, 1.2, 1.1 | 0.88 to 1.02 |
| 27, noise of a datasheet | 2.14 m | 9.29 m | 4.94 m | 3.21 m | 2.07 m/s | 6.7° | 7.4° | 575, 151, 151 | 1.03 to 1.49 |
| 27, accelerometer unfiltered | 1.75 m | 5.23 m | 2.48 m | 3.52 m | 1.59 m/s | 1.0° | 2.3° | 0.6, 1.4, 1.2 | 0.82 to 1.13 |
| 15, learns the noise | 1.11 m | 8.29 m | 3.67 m | 2.15 m | 1.45 m/s | 1.2° | 2.2° | 1.0, 0.8, 0.9 | 0.59 to 0.92 |
| **27, learns the noise** | **1.05 m** | 7.46 m | 3.28 m | 2.28 m | 1.40 m/s | 1.3° | 2.2° | 0.7, 0.7, 0.8 | 0.48 to 0.89 |
| 18, feels the air | 1.43 m | 7.97 m | 3.12 m | 3.52 m | 1.71 m/s | 1.3° | 1.8° | 1.1, 1.7, 1.6 | 0.76 to 0.96 |
| **18, learns and feels the air** | **1.02 m** | 5.91 m | 2.36 m | 2.29 m | 1.16 m/s | 1.0° | 2.0° | 1.1, 0.8, 0.8 | 0.55 to 0.74 |
| 30, learns and feels the air | 0.922 m | 5.30 m | 2.32 m | 2.54 m | 1.33 m/s | 1.2° | 2.1° | 0.8, 0.7, 0.8 | 0.49 to 0.78 |
| 16, barometer | 1.78 m | 8.76 m | 4.11 m | 0.442 m | 1.47 m/s | 1.4° | 2.0° | 1.3, 1.4, 1.6 | 0.98 to 1.15 |
| 16, learns, barometer | 1.32 m | 7.87 m | 3.77 m | 0.555 m | 1.34 m/s | 1.2° | 1.9° | 0.8, 0.6, 0.6 | 0.69 to 1.00 |
| **19, learns, air and barometer** | **1.14 m** | 6.03 m | 2.51 m | 0.561 m | 0.90 m/s | 1.1° | 1.8° | 0.9, 0.6, 0.6 | 0.61 to 0.80 |
| 31, learns, air and barometer | 1.14 m | 5.06 m | 2.37 m | 0.518 m | 0.98 m/s | 1.2° | 2.1° | 0.7, 0.6, 0.5 | 0.57 to 0.88 |
| 27, told a tenth of the noise | 1.81 m | 10.21 m | 4.52 m | 2.95 m | 2.01 m/s | 3.3° | 8.3° | 128, 85, 78 | 0.96 to 1.15 |
| 27, told a tenth, learns | 1.06 m | 8.92 m | 3.79 m | 2.47 m | 1.58 m/s | 1.7° | 2.6° | 0.8, 0.9, 0.9 | 0.51 to 0.88 |
| 27, told ten times the noise | 2.59 m | 9.30 m | 4.50 m | 5.89 m | 2.69 m/s | 1.5° | 3.3° | 0.0, 0.0, 0.0 | 1.39 to 1.69 |
| 27, told ten times, learns | 1.83 m | 7.58 m | 3.77 m | 2.44 m | 1.60 m/s | 1.4° | 2.4° | 0.2, 0.3, 0.3 | 0.89 to 1.37 |

| 15 s without satellites | CEP | CEP95 | RMS, map | RMS, height | Velocity | Tilt | Heading | Claims | CEP against 27 errors |
|---|---|---|---|---|---|---|---|---|---|
| receiver only | 65.22 m | 201.33 m | 89.22 m | 16.66 m | 7.73 m/s | | | | 2.04 to 10.05 |
| 15 errors | 9.49 m | 93.10 m | 37.31 m | 30.54 m | 7.10 m/s | 2.8° | 4.6° | 1.8, 4.7, 3.7 | 0.91 to 1.21 |
| 21 errors | 9.19 m | 107.02 m | 39.78 m | 30.08 m | 7.41 m/s | 3.3° | 4.8° | 1.4, 4.1, 3.2 | 0.91 to 1.13 |
| **27 errors** | **9.18 m** (7.46 to 30.17) | 96.77 m | 36.70 m | 30.10 m | 6.92 m/s | 2.8° | 4.7° | 0.8, 3.6, 2.9 | |
| 27, aligned in flight | 8.52 m | 97.62 m | 34.46 m | 27.96 m | 6.43 m/s | 2.6° | 3.0° | 0.7, 3.2, 2.5 | 0.48 to 1.07 |
| 27, noise of a datasheet | 16.60 m | 116.56 m | 54.38 m | 27.39 m | 9.78 m/s | 8.0° | 7.1° | 437, 256, 215 | 1.49 to 2.22 |
| 27, accelerometer unfiltered | 9.26 m | 53.65 m | 23.66 m | 29.88 m | 5.62 m/s | 2.1° | 4.9° | 0.8, 3.4, 2.5 | 0.76 to 1.12 |
| 15, learns the noise | 8.53 m | 91.47 m | 34.42 m | 15.12 m | 5.70 m/s | 2.6° | 4.1° | 1.3, 1.6, 1.1 | 0.65 to 1.05 |
| **27, learns the noise** | **7.81 m** | 86.28 m | 35.30 m | 17.06 m | 5.82 m/s | 2.7° | 4.5° | 0.5, 1.0, 0.8 | 0.66 to 0.98 |
| 18, feels the air | 4.39 m | 27.34 m | 12.78 m | 25.62 m | 4.26 m/s | 1.6° | 5.4° | 1.3, 3.3, 2.3 | 0.38 to 0.53 |
| **18, learns and feels the air** | **5.41 m** | 20.61 m | 9.35 m | 10.23 m | 2.39 m/s | 1.3° | 5.6° | 1.2, 1.2, 0.7 | 0.26 to 0.71 |
| 30, learns and feels the air | 4.35 m | 13.43 m | 7.75 m | 13.00 m | 2.14 m/s | 1.2° | 4.6° | 0.5, 0.8, 0.6 | 0.22 to 0.55 |
| 16, barometer | 10.80 m | 93.64 m | 34.98 m | 0.479 m | 5.02 m/s | 2.4° | 5.7° | 1.8, 2.1, 1.9 | 0.73 to 1.43 |
| 16, learns, barometer | 9.87 m | 80.93 m | 32.70 m | 0.525 m | 4.75 m/s | 2.3° | 6.4° | 1.4, 1.0, 0.7 | 0.77 to 1.23 |
| **19, learns, air and barometer** | **5.99 m** | 19.22 m | 9.26 m | 0.567 m | 1.77 m/s | 1.4° | 7.4° | 1.4, 0.7, 0.3 | 0.34 to 0.73 |
| 31, learns, air and barometer | 5.04 m | 14.89 m | 7.96 m | 0.546 m | 1.55 m/s | 1.3° | 5.7° | 0.5, 0.5, 0.2 | 0.23 to 0.62 |
| 27, told a tenth of the noise | 15.93 m | 106.66 m | 47.65 m | 25.00 m | 8.84 m/s | 6.0° | 11.2° | 88, 167, 136 | 1.14 to 2.05 |
| 27, told a tenth, learns | 7.97 m | 96.37 m | 37.61 m | 17.36 m | 6.22 m/s | 2.8° | 4.3° | 0.6, 1.3, 1.1 | 0.66 to 0.98 |
| 27, told ten times the noise | 13.37 m | 98.07 m | 39.95 m | 47.69 m | 8.76 m/s | 3.0° | 5.4° | 0.0, 0.1, 0.1 | 0.93 to 1.79 |
| 27, told ten times, learns | 14.88 m | 85.16 m | 36.54 m | 17.59 m | 6.13 m/s | 2.8° | 4.6° | 0.2, 0.5, 0.4 | 1.07 to 1.91 |

What that says:

- **The motion sensor pays off where the receiver fails.** With a cheap receiver, the position is only 3 to 22 % worse without it.
- **27 errors are not proven to be better than 15 on this drone,** as far as the CEP goes. The rare large errors without satellites are smaller (CEP95 of 6.3 m instead of 9.1 m), but there is no interval for that yet.
- **The noise has to be that of the whole drone,** and not that of the datasheet.
- **With a cheap receiver, the position is claimed to be 6 times better than it is.** The filter takes the lasting errors of the receiver for new ones. It is a known limit of filters that do not estimate them.
- **Learning the noise is better than to tune it.** `LearningNavigator` starts with ten times the noise that was found by hand. Without satellites, half of its positions are within 1.05 m instead of 1.70 m, and that is proven (0.48 to 0.89).
  The height, the velocity and the claims are better too. With the precise receiver it is a little better, and with the cheap one there is no proven difference.
- **But its worst positions are no better,** as the CEP95 and the RMS on the map show. In the first seconds, it cannot know yet.
- **The first guess hardly matters.** If somebody states a tenth of the noise, the fixed filter is 80 to 130 times too sure without satellites, and the one that learns gets about the same results as before. If it begins with a hundred times too much, it takes longer than
  most of these flights last to notice.
- **It is honest about a cheap receiver,** because it sees that this scatters less than it claims, and takes the rest for an error that lasts.
- **To feel the air is what helps for longer.** The rotors hold a drone back in proportion to its speed, and its accelerometer feels that (`feel_air`). After 15 s without satellites, half of the positions are within 5.4 m instead of 7.8 m with 18 errors, and within 4.4 m with 30. The gain is even larger for
  the worst ones: 95 % are within 21 m and 13 m instead of 86 m. After 5 s, the CEP is about the same as with learning alone, and the CEP95 gets smaller. With satellites, nothing changes.
- **It needs both, learning and the air.** With the noise set by hand, the air brings about the same CEP after 15 s, but the worst positions are further off (CEP95 of 27 m instead of 21 m), and the height is off by 26 m instead of 10 m.
- **A barometer holds the height.** After 15 s without satellites, it is off by 0.57 m instead of 10.2 m with 18 errors (RMS), and after 5 s by 0.56 m instead of 2.3 m. The velocity gets better as well. On the map, no difference is proven: the CEP is a bit larger, and the CEP95 about the same.
  With a barometer that errs three times as much in flight, the height was off by about 1.5 m on the flights for tuning.
- **A barometer does not replace the air.** Without that, the position on the map drifts as far as before.
- **It finds its orientation in flight** in all runs, and is then as good as with a start that it was given. The exception: with 15 s without satellites, it never found it on one of the flights.

## What this does not show

- Whether it copes with a real receiver: reflections from walls, jumps, wrong claims. That needs flights outdoors with a second, better receiver.
- Flights of more than about 100 s, large distances, heat, and other motion sensors. All 36 flights are from one kind of drone.
- The compass, and the start on the ground.
- A real barometer. Whether the figures hold for your drone depends on its case.
- Wind. There is none in a hall. The navigator does not know that, and has to find it out. Simulated drones in `trimline` and `sim` fly in wind.

## Judging your own algorithm

Implement `trial::Estimator` for it, and add a `Candidate` to `lineup::CANDIDATES`. For a single flight:

```rust
use std::path::Path;
use trimline_lab::{lineup::{OUTAGE, TWENTY_SEVEN}, recording::Recording, score::Score, trial::fly};

let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("data");
let recording = Recording::read(&folder, "flight-14a-trackRATM")?;
let outcome = fly(&recording, &OUTAGE, &TWENTY_SEVEN, 1);
let score = Score::of(&outcome.samples);
println!("CEP {:.2} m, RMS {:.2} m", score.cep, score.horizontal_rms);
# assert!(score.cep < 10.0);
# Ok::<(), trimline_lab::recording::Error>(())
```

For recordings of your own, write the same two files for each flight. `data/README.md` has their columns.
