# Scanner project folder

Found out by examining project folders; not vendor documentation. One device (model code `JMK8`), two projects.

## Files written by the scanner

| File | Contents |
|---|---|
| `filtered/filterN.pcd` | points of station N, binary PCD, `x y z intensity` as floats, metres, intensity 1–255, nothing closer than 0.5 m |
| `filtered/filterN.bin` | more points of the same station (64-bit count, then 4 floats per point); not used |
| `filtered/filterN_to_filterM.txt` | 4×4 matrix, station N to station M; accurate to some centimetres |
| `calibration/calib.json` | intrinsics and mounts of the cameras `bottom`, `middle`, `top` |
| `StationN/camera_C/camera_C_AAAA_78.jpg` | photo 8000 × 6000, `AAAA` = head angle in tenths of a degree (0, 600 … 3000) |
| `StationN/taskN.bag` | raw data, ROS 1 bag, LZ4: lidar `PointCloud2`, IMU and motor angle, see below |
| `angle_lidar.txt`, `angle_image.txt` | motor angle and time stamp during the laser and the photo turn; not needed, the bag has the same |

The vendor's desktop software adds `recalculate_output/`, `registration_output/`, `global_poses.txt`, `plan.txt` and an
`.ini` file. PointPrep does not use them.

## Coordinates

- Scanner frame S (`filtered/`): Y points down. PointPrep uses the station frame E with Z up: `(x, y, z)S → (x, z, −y)E`.
- Head frame H, which the camera mounts refer to: `(x, y, z)S → (z, y, −x)H`, that is `(x, y, z)E → (y, −z, −x)H`.
- Lidar to head at angle a: `RotY(a) · (Rz(theta_vec.z) · Ry(theta_vec.y) · Rx(theta_vec.x) · p + trans_vec)`, both vectors from
  `calib.json`, radians and metres.
- Camera to head at angle a: `RotY(a) · out_put[camera].transform_matrix`.
- Camera: Z forward, X right, Y down. Kannala–Brandt fisheye: `θd = θ(1 + k1θ² + k2θ⁴ + k3θ⁶ + k4θ⁸)`, `u = fx·θd·x/r + cx`.

The factory mount (`out_put`) matched the depth edges of the points. The camera poses that the vendor software writes use
another fixed mount per camera, turned by the same head angle.

## Raw data

| Topic | Contents |
|---|---|
| `/vanjee_points722h` | one sweep of the lidar (Vanjee 722H) in about 0.1 s: 16 rings × 1200 firings, `x y z intensity` floats, `ring`, `timestamp` = seconds after the header stamp; NaN = no return |
| `/motor/angle` | `sensor_msgs/Imu` with the head angle in degrees in `linear_acceleration.x`, steps of 0.1, every 8 ms; the other fields are zero |
| `/vanjee_lidar_imu_packets` | IMU of the lidar; not used |

- The header stamps of both topics share a clock. The recording times of the bag are up to 100 ms late and uneven.
- The head makes one turn at about 12 degrees per second. In that time a station gets about 5.8 million returns.
- Distances come in steps of 4 mm and start at 0.27 m. The noise on flat surfaces is 3 to 5 mm (RMS).
- The lidar sees every direction twice, with the front and the back of its sweep. With the factory calibration the two do not
  meet: walls that are seen at an angle become two walls 12 to 15 mm apart, also in `filtered/`. `LidarRefiner` finds the
  correction from the scan itself, on hundreds of flat pieces of 16 cm. Two numbers are enough: the beams start 12.9 mm
  farther along the spin axis of the lidar and their elevation is 0.16 degrees lower. Two stations gave the same separately
  (13.0 and 12.8 mm), and the correction from one removed the double walls of the other. Afterwards 90 % of the pieces agree
  within 2.1 mm. This is one scanner; the correction is solved again for every station.
- The angle of the head is also slightly off, by up to 0.02 to 0.06 degrees over a turn, differently at every station, so
  `LidarRefiner` solves the first harmonic of it (two more numbers) per station. Checked on pieces that were left out of the
  solution, the two sightings of surfaces seen at an angle differ by 0.75 mm instead of 1.2 mm (mean of the medians of five stations; the
  worst station 2.3 to 0.9 mm). Surfaces seen straight on do not change. An error that is the same in both sightings cannot be
  seen this way: a column of 192 mm still appears about 9 mm to the side from one station 3.2 m away, for an unknown reason.

How the points are made: the angle is a line fitted to ±60 ms of motor samples; returns between two surfaces (the beam hit an
edge) are dropped; every 5 mm one point is kept and moved along its line of sight onto a plane fitted to the returns within 5 to
20 mm of that line. Measured in two stations: noise 0.6 to 1.0 mm (RMS) in patches of 12 cm. Systematic errors stay: surfaces
seen from both stations differ by 1.6 mm (median). The inner width of a cupboard, 967 mm with a tape, was 968 to 969 mm. In a simulation a pipe of 20 mm became 0.3 mm thinner.
