# Lidar scan patterns

Each `<name>.npy` is an `(N, 2)` float array of `(azimuth, elevation)` in radians,
in firing order, in the sensor frame (azimuth counter-clockwise from +x about +z,
elevation up from the x-y plane). The lidar sensor walks it sequentially, so
consecutive frames continue the pattern instead of repeating it — which is what
makes a Livox scan fill in over time. Select one with the sensor's `scan_pattern`
param, or point `scan_pattern_file` at your own.

| file | sensor | points | azimuth | elevation |
|---|---|---|---|---|
| `mid360.npy` | Livox Mid-360 | 800,000 | 0 to 2π | −0.126 to +0.910 rad (−7.2° to +52.2°) |

At the Mid-360's 200,000 points/s, 800,000 points is a 4 s cycle before the
pattern repeats. Its elevation span matches the Mid-360's specified field of view
(360° × −7° to +52°). The Mid-360 fires its four lasers together: the pattern is
interleaved point by point (consecutive groups of four, about 3° apart in
elevation), so with the sensor's `lines` param at 4 (its default for `mid360`)
point `i` reports `line = i % 4`, as livox_ros_driver2 numbers a Mid-360's
points.

## Provenance

`mid360.npy` is copied unmodified from
[discoverse-dev/MuJoCo-LiDAR](https://github.com/discoverse-dev/MuJoCo-LiDAR)
(`src/mujoco_lidar/scan_mode/mid360.npy`, commit `e6b879d`), MIT licensed —
see `LICENSE-MuJoCo-LiDAR`.

It is Livox's own Mid-360 scan pattern, the table Livox's Gazebo plugin fires:
`scan_mode/mid360.csv` of
[Livox-SDK/livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation)
(commit `cf76414`), MIT licensed — see `LICENSE-livox_laser_simulation`. The CSV's
rows are (index, azimuth, zenith) in degrees; `mid360.npy` holds them as
(azimuth, 90° − zenith) in radians, float32, which is the direction the plugin
casts (yaw = azimuth, pitch = zenith − 90°). All 800,000 rows agree with the CSV
to 3e-5°. The CSV carries no timing: the firing rate is the sensor's
`points_per_frame` × `frame_rate`, 200,000 points/s for the Mid-360.
