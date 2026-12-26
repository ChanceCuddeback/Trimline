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
