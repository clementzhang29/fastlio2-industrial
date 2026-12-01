# Engineering and troubleshooting

[简体中文](engineering.zh-CN.md) · [Project overview](../README.md) · [Historical evidence](../data/README.md)

## Build the comparison workspace

The C++ patches reproduce the 23 October 2026 migration snapshot against a pinned public baseline. The snapshots and archived Python pose gate represent different engineering layers and dates. The patches apply cleanly to the pinned tree. A target Jetson build and hardware validation are separate checks.

On Ubuntu 22.04 with ROS 2 Humble, follow the pinned upstream instructions for Livox SDK2, the Livox ROS driver, PCL, Eigen, Sophus and the packages you plan to build. Match the driver and message definitions to the recording. Use a separate workspace.

```sh
# Run from this repository.
OTIS_RELEASE="$PWD"
mkdir -p "$HOME/fastlio2-compare-ws/src"
git clone https://github.com/liangheming/FASTLIO2_ROS2.git \
  "$HOME/fastlio2-compare-ws/src/FASTLIO2_ROS2"
cd "$HOME/fastlio2-compare-ws/src/FASTLIO2_ROS2"
git switch --detach 7baa59f7339ba88ce3b646fe35b23f61031c5d3f
git apply --check "$OTIS_RELEASE"/patches/{lio_node,localizer_node}.patch
git apply "$OTIS_RELEASE"/patches/{lio_node,localizer_node}.patch
cd "$HOME/fastlio2-compare-ws"
source /opt/ros/humble/setup.bash
# Source the installed Livox ROS 2 driver workspace here.
colcon build --symlink-install --packages-up-to fastlio2 localizer
```

The LIO patch defaults to scaling acceleration by 9.80665 when the driver publishes values in g. Set `imu_acc_scale: 1.0` in the loaded LIO YAML if the driver supplies m/s². Confirm units with stationary IMU data and verify the target actually loaded that YAML and build. Calibrate LiDAR-to-IMU and body extrinsics for the installation.

For a sensor-only recording, source the new workspace and run `ros2 launch fastlio2 lio_launch.py`. Add `ros2 launch localizer localizer_launch.py` in a separate terminal when comparing a known PCD and relocalization seed. Use the pinned upstream launch and service documentation to match the interface definitions. [Baseline instructions](https://github.com/liangheming/FASTLIO2_ROS2/tree/7baa59f7339ba88ce3b646fe35b23f61031c5d3f)

## Read the chain

| Signal | Interface | Inspect |
| --- | --- | --- |
| Raw acquisition | `/livox/lidar`, `/livox/imu` | Sample time, clock domain, offset units, valid scans and IMU coverage. |
| Local state | `/fastlio2/lio_odom` | Freshness, finite pose, local frame and reset events. |
| Map state | Map-to-local TF and localization output | TF source time, current PCD hash, sole publisher, a plausible initial pose and continuity over time. Verify actual frame IDs on the target. |
| External input observed in MAVROS | `/mavros/odometry/out` (`nav_msgs/msg/Odometry`) | Original stamp, frame and update rate. Topic direction follows the observed configuration. |
| FCU fused feedback | `/mavros/local_position/pose` (`geometry_msgs/msg/PoseStamped`) | Separate estimate, potentially different origin and Z datum. |

Run the included offline check before a replay. Use a dedicated ROS domain and replay only sensor topics from a bag you control. Inspect `ros2 topic info -v`, `ros2 topic hz` and message headers. Match each gap or jump to the source header and map/backend logs. When comparing flight records, align clocks and plot target, LIO, external odometry and fused feedback as separate streams.

Keep a reproducible record of the Git revision, loaded driver library, PCD hash, active configuration, mounting extrinsics and ROS topic types. When using an older horizontally mapped PCD with a tilted sensor, verify the extrinsics and scene alignment before deciding whether to reuse the map. Record any missing setpoint or reference measurement with the replay results.

## Field failure cases

| Symptom | Engineering change and debugging method |
| --- | --- |
| Repeated or backward stamps, IMU units inconsistent across drivers | The October driver release described common time origin and sensor-time headers. The included LIO patch validates input order and finite IMU values, makes gravity-unit conversion explicit and checks IMU coverage before advancing the estimator. Common software alignment and hardware synchronization have different validation requirements. |
| High-frequency IMU data gets overwritten while outgoing clouds queue up | The comparison moves the IMU subscription depth from 10 to 500 and the point-cloud publisher depth from 10,000 to 5. Queue depth is separately tuned for odometry (20). Measure source intervals under load to find actual gaps. |
| Invalid scan or an IMU gap feeding the estimator | Empty filtered scans are dropped. Invalid scan duration, nonmonotonic input and IMU coverage faults latch the estimator output off in the archived C++ patch. The coverage threshold is 50 ms in this snapshot. A latch requires explicit estimator restart after diagnosing the input fault in a bench environment. |
| Repeated ICP initialization reloads the same PCD | The localizer patch reuses a successfully loaded PCD for the same path. Give revised content a new path or restart the offline localizer. Track the PCD hash, since the cache key is the path. |
| Jump rejection persists after a stale reference | The Python state machine implements a separate continuity/recovery window and resets the candidate reference after a consistent stream. A stale or wrong map can still look internally continuous. Keep map identity and independent alignment checks upstream of the gate. |
| Fresh callbacks carry old poses, or two streams disagree on Z | Compare source timestamps against a shared clock, check TF publishers and verify the frame transform and reference height. Historical reports documented stale TF, time gaps and wrong message types. Reproducing a defect and verifying a deployed fix are separate milestones. |
| Interrupted map capture or an implausibly large map | Historical tooling added save receipts and isolated abnormal maps. Confirm PCD format, point count, bounds and hash. Point spacing measures density. Position accuracy needs independent reference points. |

The 11 October incident report recorded a 6.852 s gap in external odometry and about 3.28 m between the samples on either side. The intervening trajectory was unobserved in that stream. The 2 November review found an Odometry/PoseStamped subscription mismatch and gaps in recorded setpoints, which limit conclusions about why the vehicle missed the center.

The fault latch in the archived C++ patch assumes the original single-threaded executor. Review callback synchronization before adopting a multithreaded executor.

The published C++ patches cover estimator input and localizer integration changes. The Python pose gate is an independent archived component. The deployment guide lists the released ROS packages and the historical source still held in the full archive. [Deployment and version coverage](deployment.md)
