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
| `StationN/taskN.bag` | raw data, ROS 1 bag, LZ4: lidar `PointCloud2`, IMU and motor angle; not read yet |
| `angle_lidar.txt`, `angle_image.txt` | motor angle and time stamp during the laser and the photo turn; not needed so far |

The vendor's desktop software adds `recalculate_output/`, `registration_output/`, `global_poses.txt`, `plan.txt` and an
`.ini` file. PointPrep does not use them.

## Coordinates

- Scanner frame S: Y points down. PointPrep uses the station frame E with Z up: `(x, y, z)S → (x, z, −y)E`.
- Head frame H, which the camera mounts refer to: `(x, y, z)S → (z, y, −x)H`, that is `(x, y, z)E → (y, −z, −x)H`.
- Camera to head at angle a: `RotY(a) · out_put[camera].transform_matrix`.
- Camera: Z forward, X right, Y down. Kannala–Brandt fisheye: `θd = θ(1 + k1θ² + k2θ⁴ + k3θ⁶ + k4θ⁸)`, `u = fx·θd·x/r + cx`.

The factory mount (`out_put`) matched the depth edges of the points. The camera poses that the vendor software writes use
another fixed mount per camera, turned by the same head angle.
