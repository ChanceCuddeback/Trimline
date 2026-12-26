# Data from Paul D. Groves

`Profile_1.csv` and `Profile_2.csv` come from the software for the book "Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems", 2nd edition, 2013. Copyright 2012, Paul
Groves, under the license in [`LICENSE.txt`](LICENSE.txt). They are unchanged.

| File | What | Length |
|---|---|---|
| `Profile_1.csv` | a car with two turns by 90°, made up | 60 s |
| `Profile_2.csv` | a car on a longer drive | 175 s |

Each line has the time in s, the latitude and the longitude in degrees, the height in m, the velocity to the north, to the east and down in m/s, and roll, pitch and yaw in degrees. The axes of the body point
ahead, to the right and down.

They are motions, and not recordings of sensors. [`../groves.rs`](../groves.rs) makes the readings from them, with the errors of his examples.

Two more files are what his own program gave for `Profile_1.csv`. It ran unchanged in Octave 8.4, apart from lines that write down what is in these files: his `Loosely_coupled_INS_GNSS.m`, with the cheap sensor of his example
7 and the seed 1.

| File | What is in a line |
|---|---|
| `Readings_1.csv` | the time in s, what the accelerometer reads in m/s², and the gyroscope in rad/s |
| `Results_1.csv` | the time, position and velocity of the receiver, and then what his filter says after it has used them: position, velocity, and the matrix of the orientation, column by column. All along the axes of the Earth (ECEF), in m and m/s. The first line is the start |
