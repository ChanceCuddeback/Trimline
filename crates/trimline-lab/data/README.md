# One real flight

`flight-14a-trackRATM` is from the dataset of the paper "Race Against the Machine: A Fully-Annotated, Open-Design Dataset of Autonomous and Piloted High-Speed Flight" by M. Bosello, D. Aguiari, Y. Keuter, E. Pallotta, S. Kiade, G. Caminati, F. Pinzarrone,
J. Halepota, J. Panerati and G. Pau (IEEE Robotics and Automation Letters 9(4), 2024, [10.1109/LRA.2024.3371288](https://doi.org/10.1109/LRA.2024.3371288)), <https://github.com/tii-racing/drone-racing-dataset>, version 3.0.0. Their dataset is licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), and so are the two files in here. The licenses of Trimline do not apply to them.

A racing drone with a flight controller that anybody can buy (Betaflight) flies by itself through gates in a hall in Abu Dhabi.

| File | What | Changed |
|---|---|---|
| `imu_….csv` | the motion sensor, 500 times per second: time in µs, acceleration in m/s², turning rate in rad/s | without most of the time on the ground, rounded to 5 digits after the point |
| `mocap_….csv` | what the motion capture system saw, 275 times per second: time in µs, place in m, and the rotation as the nine numbers of a matrix | the same, and only the columns that are used here |

It is in here so that CI has a real flight. For figures that mean something, take all 36 flights (570 MB):

```sh
python3 crates/trimline-lab/data/fetch.py flights
```
