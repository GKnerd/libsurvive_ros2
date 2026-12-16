# libsurvive_ros2

ROS 2 driver for HTC Vive trackers and SteamVR (Lighthouse) base stations, built on [libsurvive](https://github.com/collabora/libsurvive). It publishes the pose of every tracker and base station on `/tf`, and the trackers' IMU samples as `sensor_msgs/Imu`.

This is a fork of [asymingt/libsurvive_ros2](https://github.com/asymingt/libsurvive_ros2), maintained for a motion capture rig with 14 trackers and 3 base stations on ROS 2 Jazzy. Upstream has had no commits since 2025-06-24.

- Changes against upstream: [CHANGELOG.md](CHANGELOG.md)
- Open work: [TODO.md](TODO.md)

## How it works

The build checks out libsurvive at a fixed commit (`GIT_TAG` in `CMakeLists.txt`), applies the patches in `patches/`, and links against it. No system-wide libsurvive is needed.

libsurvive reads the trackers through their USB dongles and computes their poses. The node takes these poses and the IMU samples from libsurvive and publishes them:

| Topic | Type | Content |
|---|---|---|
| `/tf` | `tf2_msgs/TFMessage` | pose of each tracker, frame `LHR-<serial>`, relative to `libsurvive_world` |
| `/tf_static` | `tf2_msgs/TFMessage` | pose of each base station, frame `LHB-<id>`, published when new or changed |
| `/libsurvive/imu` | `sensor_msgs/Imu` | IMU samples of each tracker, best effort, up to 250 per second and tracker |
| `/libsurvive/joy` | `sensor_msgs/Joy` | button events |
| `/libsurvive/cfg` | `diagnostic_msgs/KeyValue` | device configuration |

The calibration (where the base stations stand) is stored in `~/.config/libsurvive/config.json`. libsurvive writes it on shutdown and reads it at start.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy. Other setups are not tested.
- The udev rule [`81-vive.rules`](https://github.com/collabora/libsurvive/blob/master/useful_files/81-vive.rules), so the dongles can be opened without root:
  ```sh
  sudo cp 81-vive.rules /etc/udev/rules.d/81-vive.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
- Build dependencies of libsurvive:
  ```sh
  sudo apt-get install build-essential cmake freeglut3-dev liblapacke-dev libopenblas-dev \
      libpcap-dev libusb-1.0-0-dev libx11-dev zlib1g-dev
  ```

## Build

In a ROS 2 workspace:

```sh
cd ~/ros2_ws/src
git clone https://github.com/GKnerd/libsurvive_ros2.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select libsurvive_ros2
source install/setup.bash
```

## Run

The first run on a new setup calibrates the base stations: all base stations on, only 2–3 trackers on, with the global scene solver on (the default):

```sh
ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py
```

Stop it with Ctrl+C once libsurvive logs `Global solve with … scenes`; the calibration is then saved. Every later run uses the stored calibration with the solver off, so `libsurvive_world` does not move:

```sh
ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py global_scene_solver:=0
```

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `namespace` | `libsurvive` | namespace of the node and of the IMU, joy and cfg topics |
| `config_file` | `~/.config/libsurvive/config.json` | calibration file |
| `verbosity` | `5` | libsurvive verbosity. `5` prints the per-tracker statistics on shutdown; `105` adds the decoder statistics of the base station data (about 75 MB of log per hour) |
| `reference_basestation` | `302157013` | base station that anchors `libsurvive_world` |
| `global_scene_solver` | `1` | `0` does not load the global scene solver; `1` runs it without limit; values above 1 cap the number of solves |
| `force_calibrate` | `0` | `1` clears the stored base station poses and calibrates again |
| `extra_driver_args` | empty | further libsurvive options, applied last, e.g. `"--usb-hz-output 5"` for the packet rate of every dongle every 5 s |
| `composable` | `false` | load the driver as a composable node in a component container |
| `record` | `false` | record `/tf` and `/tf_static` to `libsurvive.bag` in the launch log directory |
| `rosbridge` | `false` | start a `rosbridge_server` on port 9090 |
| `foxbridge` | `false` | start a `foxglove_bridge` on port 8765 |

## License

MIT, see [LICENSE](LICENSE).
