# Changelog

Fork of `asymingt/libsurvive_ros2`, whose last commit is `87c2406` (2025-06-24). The fork starts at `f0adc8f`. History is linear. The merges `3db5fb0` (2026-10-27, PR #1) and `20633ce` (2026-11-03, PR #2) carry no own content.

Open work: [TODO.md](TODO.md).

## 2026-12-16

- **Timestamp patch for libsurvive, applied at build time.** `CMakeLists.txt` applies `patches/0001-Estimate-runtime-offset-from-the-fastest-USB-deliver.patch` to the pinned libsurvive. libsurvive turns a tracker's clock into PC time with a runtime offset. That offset was an average of (PC handling time − tracker time), so every stamp carried the average USB handling delay, and a burst of late packets pushed the following stamps tens of ms into the future. The patch follows the smallest delay instead: a faster sample replaces the offset at once, a late one raises it by 0.1 % of its lateness (to follow clock drift), and a jump above 100 ms (tracker clock restart, PC clock step) replaces it at once. The offset is also registered before the IMU hook runs, so the first sample of a tracker is no longer stamped near 1970 (`5cd2697`).
- **Stamps later than the node clock are set to the node clock** (`get_ros_time`). Each clamp is counted, and a warning reports the count and the latest overshoot at most every 5 s (`… stamps were later than the node clock and set to it, latest by … ms`). With the patch, the overshoot is around 1 ms (`5cd2697`).

## 2026-11-03

- **`GIT_TAG` `f23d298` → `ce6610f`** (12 libsurvive commits later) (`c6f28ae`).

## 2026-10-27

- **IMU publishing moved out of libsurvive's USB thread** (`0f74a96`). `imu_func` runs on libsurvive's USB thread; publishing there blocked it and starved some trackers. `publish_imu()` now only appends to a queue (at most 1000 samples, oldest dropped, no counter, no log), and a new `imu_thread_` publishes.
- **Tracker poses are sent in one batched `sendTransform`** (`0f74a96`, not in the commit message). The worker loop drains all pending libsurvive events and sends all tracker poses at once.

## 2026-07-28

- **IMU publisher switched from reliable depth 10 to `rclcpp::SensorDataQoS()`** (`69367f7`). `imu_func` runs on libsurvive's USB poll thread, and a reliable publisher blocks once its queue fills and a subscriber falls behind, stalling USB polling. Best effort never blocks, which suits 250 Hz sensor data.
- **`worker_thread_.join()` guarded with `joinable()` in the destructor** (`69367f7`). If `survive_simple_init` fails, the constructor returns early and the thread never starts. Joining it threw from the destructor and turned a clean `RCLCPP_FATAL` into an abort.
- **Parameter `lighthouse_rate` renamed to `lighthouse_period`** (`69367f7`). It is used as a period in seconds, not a frequency. The launch file is the only consumer and was updated in the same change.
- **Lighthouse transforms go to `/tf_static` only when new or changed** (`69367f7`). `/tf_static` is latched, so republishing every 4 s kept every message for late subscribers, about 900 per lighthouse per hour.
- **Launch `output='screen'` → `output='both'`** (`69367f7`). `'screen'` wrote nothing to disk, so libsurvive's diagnostics were never in `launch.log`.
- **`driver_args` now reach libsurvive** (`e9a16c7`). Every entry of the `const char *` vector pointed into one reused `std::string`, so all tokens had collapsed to the last one by the time `survive_simple_init()` read them (bug present since 2022). Tokens are now owned by the node (`driver_tokens_`), pointers are taken after tokenising, empty tokens are skipped, and a program name is prepended, because libsurvive parses from `argv + 1`. The driver arguments are logged at start.
- **`CFG_FILE` points at `~/.config/libsurvive/config.json`** (`e9a16c7`). Once `-c` worked, the old value resolved into the install space, which a rebuild overwrites. The new path is the file libsurvive already saved to.
- **`--force-recalibrate 1` removed from the `driver_args` default** (`e9a16c7`). No such flag exists in libsurvive; the real one is `force-calibrate`.
- **Launch arguments `config_file`, `verbosity`, `reference_basestation`, `global_scene_solver`, `force_calibrate` and `extra_driver_args`**, composed into `driver_args` (`e9a16c7`). `extra_driver_args` comes last, and libsurvive takes the last occurrence of an option, so it overrides the others. Defaults: verbosity 5, reference base station 302157013.
- **libsurvive's logging goes into the ROS logger** via `survive_simple_init_with_logger` (`e9a16c7`), mapped onto `RCLCPP_ERROR`/`WARN`/`INFO`. libsurvive's `SV_ERROR` logs at its INFO level (`survive.h:762`), so its errors arrive as INFO.
- **Reference base station check** (`e9a16c7`): a one-shot timer 15 s after start logs an error if the pinned `reference_basestation` is not among the calibrated base stations. Its limits are in [TODO.md](TODO.md).

## 2026-07-27

- **The node is held in a named variable before `exec.add_node(node)`** (`298b295`). The executor keeps only a weak reference, so the temporary was released at once; the process survived only because the destructor blocked in `worker_thread_.join()` and `exec.spin()` was never reached.
- **libsurvive URL `cntools` → `collabora`, `GIT_TAG` `32cf62c` → `f23d298`, CMake minimum 3.5 → 3.10** (`f0adc8f`). The pin was 18 commits behind, missing fixes for the RF-disconnect path and two quaternion bugs in the pose solver.

## Behaviour of the current code

**Launch arguments**

| Argument | Default | Meaning |
|---|---|---|
| `config_file` | `~/.config/libsurvive/config.json` | calibration file |
| `verbosity` | `5` | libsurvive verbosity. 105 adds the OOTX decoder statistics (about 75 MB of log per hour) |
| `reference_basestation` | `302157013` | base station that anchors the world frame |
| `global_scene_solver` | `1` | passed as `--globalscenesolver`. `0` does not load the global scene solver at all (log: `Loaded drivers: HTCVive`); `1` runs it without limit; values above 1 cap the number of solves |
| `force_calibrate` | `0` | passed as `--force-calibrate` |
| `extra_driver_args` | empty | appended last, overrides the others |

**Threads**

- `worker_thread_` (`work()`): takes libsurvive events, collects tracker poses, publishes them in one `sendTransform`, and scans the lighthouses every `lighthouse_period` (4 s, only as fine as the 100 ms wait). libsurvive keeps only the newest pose per tracker, so poses are lost if this thread falls behind.
- `imu_thread_`: publishes the IMU queue.
- libsurvive's USB thread: calls `imu_func`, which only enqueues.

**Logging:** libsurvive ERROR → `RCLCPP_ERROR`, WARNING → `WARN`, everything else → `INFO`.

**Destructor order:** join the worker, `survive_simple_close`, stop and join the IMU thread.

**QoS:** IMU best effort (sensor data); joy and config publishers reliable, depth 10.
