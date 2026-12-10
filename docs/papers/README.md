# Related papers and projects

A reading list for taking this driver further. Every link was opened when the entry was added.
**Read first** marks the three to start with.

## How does this kind of sensor work, and what limits it?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Kurt Konolige, Joseph Augenbraun, Nick Donaldson, Charles Fiebig, Pankaj Shah. *A Low-Cost Laser Distance Sensor.* ICRA, 2008. [link](https://doi.org/10.1109/ROBOT.2008.4543666) | The design that started cheap spinning 2D scanners; it explains where range noise, angular resolution and per-revolution timing come from, which is what `06-hardware-notes.md` measures on the C1. |

## When was each point really measured?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| **Read first** | Edwin Olson. *A Passive Solution to the Sensor Synchronization Problem.* IROS, 2010. [link](https://april.eecs.umich.edu/papers/details.php?name=olson2010) | A way to turn host arrival times into accurate sensor times without protocol support, which is the fix for `Scan.timestamp` being set at assembly completion. |
| **Read first** | Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Louis Wiesmann, Jens Behley, Cyrill Stachniss. *KISS-ICP: In Defense of Point-to-Point ICP.* IEEE RA-L, 2023. [link](https://arxiv.org/abs/2209.15397) | Shows what the consumer needs from the driver to deskew a scan: a time for every point across the revolution, not one stamp per scan. |

## What do the consumers of a scan expect from the driver?

| | Paper | What to take from it for this repo |
| --- | --- | --- |
| | Edwin Olson. *Real-Time Correlative Scan Matching.* ICRA, 2009. [link](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra) | The matcher in `olivaw-slam`; knowing its noise model tells which quality flags and range limits are worth passing through instead of filtering here. |
| | Andrea Censi, Antonio Franchi, Luca Marchionni, Giuseppe Oriolo. *Simultaneous Calibration of Odometry and Sensor Parameters for Mobile Robots.* IEEE Transactions on Robotics, 2013. [link](https://doi.org/10.1109/TRO.2012.2226380) | The lidar's mounting pose on the robot can be estimated from its own scans, so the driver should keep angles in the raw sensor frame and leave the mount to calibration. |

## Open-source projects and datasets

| Project | What to read in it |
| --- | --- |
| [SLAMTEC documents and support](https://www.slamtec.com/en/Support) and the [C1 product page](https://www.slamtec.com/en/C1) | The official protocol and datasheet downloads; the S and C series protocol document is the reference for express scan and `GET_LIDAR_CONF`. |
| [rplidar_sdk](https://github.com/Slamtec/rplidar_sdk) | The vendor's C++ SDK: the reference for capsule decoding, scan-mode selection and motor control on the A and S series. |
| [rplidar_ros](https://github.com/Slamtec/rplidar_ros) | How the official ROS driver fills per-scan timing fields (`scan_time`, `time_increment`) from the same byte stream. |
| [rplidar.rs](https://github.com/cnwzhjs/rplidar.rs) | Another Rust driver for the same sensors, useful to compare API choices and express-scan support. |
| [Sans-I/O](https://sans-io.readthedocs.io/) | The name and the argument for what `protocol/` already does: parsers that never touch a socket or a port. |
| [serialport-rs](https://github.com/serialport/serialport-rs) | The transport underneath; its DTR control is what A1 and A2 motor support needs. |
| [laser_geometry](https://github.com/ros-perception/laser_geometry) | A reference for projecting a scan with per-point time offsets, which shows the fields a deskew-ready `Scan` type has to carry. |

## Where this could go next

- **Per-point timestamps.** Use Olson's passive synchronisation to estimate the sensor clock from arrival times, then interpolate a time for every node across the revolution so `olivaw-slam` can deskew as KISS-ICP does.
- **Express scan and the A and S series.** Record fixtures first, then implement capsules and `GET_LIDAR_CONF` against the SLAMTEC protocol document and rplidar_sdk.
- **Expose rotation rate.** Estimate it from start-flag intervals; Konolige et al. explain why it drifts and why the consumer wants it.
