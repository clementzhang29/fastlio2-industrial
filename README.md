# FAST-LIO2 Industrial · OTIS

[简体中文](README.zh-CN.md) · [Automated setup](docs/deployment.md) · [Engineering notes](docs/engineering.md) · [Historical data](data/README.md) · [3D demo](docs/demo/index.html)

Eight cases trace site symptoms through AI-assisted diagnosis, repair and verification. [Field debugging archive](docs/field-notes/summary.en.md)

**LiDAR–inertial localization for indoor UAVs in GNSS-denied elevator shafts.** Developed for the OTIS demonstration at the 2026 China International Import Expo (CIIE), Shanghai, using a Livox MID-360, NVIDIA Jetson and ROS 2.

Exhibition attribution follows the project record. [China International Import Expo](https://www.ciie.org/zbh/en/)

![OTIS UAV prototype with a top-mounted LiDAR](docs/assets/otis-prototype.jpg)

In a repetitive shaft, a pose can look plausible even when it comes from an old transform or the wrong map. The OTIS engineering work makes timing, map identity and pose publication observable across the LiDAR, estimator and flight-controller interface.

## What changed

| Layer | Implementation | Contribution |
| --- | --- | --- |
| Research | [HKU-MARS FAST-LIO / FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | Iterated LiDAR–IMU fusion, direct scan-to-map registration and incremental mapping with ikd-Tree. |
| ROS 2 baseline | [FASTLIO2_ROS2](https://github.com/liangheming/FASTLIO2_ROS2/tree/7baa59f7339ba88ce3b646fe35b23f61031c5d3f) | ROS 2 packages and coarse-to-fine ICP relocalization were already present. |
| OTIS engineering | [LIO patch](patches/lio_node.patch), [localizer patch](patches/localizer_node.patch), [pose gate](src/otis_localization/localization_mode_core.py) | Explicit IMU units, scan/IMU coverage checks, latched faults, bounded ROS publisher queues, cached map loads and a separate pose-admission state machine. |

See the [engineering notes](docs/engineering.md) for the code comparison, build instructions and field failure cases.

## Historical localization observations

| Window | Observed result | Scope |
| --- | --- | --- |
| 4 Oct 2026 | 1.15 cm and 0.18 cm start-to-end displacement | Two bench windows with propellers removed. |
| 5 Nov 2026 | 5.29 cm and 3.62 cm external-Z peak-to-peak | Two short stationary recovery windows, 15 and 8 snapshots, external odometry reported about 10 Hz. |
| Nantong demonstration dataset | 0.633 m → 0.164 m lateral residual standard deviation | Historical map A/B comparison within a specific dataset, with no independent absolute position reference. |

The [data notes](data/README.md) document each measurement and include the two November sample series. The Shanghai demonstration context and the Nantong dataset refer to separate events.

## Run the offline check

```sh
python3 tools/check_localization.py
```

The check exercises the archived Python pose gate and recomputes the stationary sample statistics. It runs with Python 3.10+ and the standard library.

## Set up a development workspace

Download [bootstrap.py](bootstrap.py). With Python 3.10+ and Git, run:

```sh
python3 bootstrap.py setup --json
python3 bootstrap.py webui --port 8096
```

The installer identifies the platform, fetches the project, runs local checks and emits JSON for automated development tools. On supported Ubuntu 22.04/Jetson systems, `setup --build-ros --install-apt` installs the ROS environment and builds the pinned Livox driver, FAST-LIO2, localizer and cabinet packages. [Deployment guide](docs/deployment.md)

## WebUI and cabinet simulator

![OTIS cabinet WebUI in simulation mode](docs/assets/webui-cabinet-mock.png)

The archived dashboard shows connection status, register values, acknowledgments and simulated faults. Open http://127.0.0.1:8096/ after starting the WebUI. The register labels follow the historical cabinet profile. [WebUI and backend source](ros2/otis_cabinet_bridge/) · [PX4 adapter source](ros2/fastlio2_px4_bridge/) · [Flight script archive](engineering/flight-script-reference/)

This October 2026 field-console screenshot shows link health for MAVROS, MID360, FAST-LIO and the localization bridge.

![Archived OTIS field-console screenshot](docs/assets/webui-field-archive.jpg)

## Watch the shaft sequence

[![Preview of the original 3D elevator-shaft animation](docs/assets/shaft-demo.jpg)](docs/demo/index.html)

Download [the self-contained HTML animation](docs/demo/index.html) from GitHub and open it locally in a browser with WebGL. The 64-second animation illustrates the workflow, including climb, docking and elevator transfer.

## Contact and license

For the full engineering archive, AI-assisted debugging records and AI-agent deployment scripts, contact the maintainer via the [GitHub profile](https://github.com/clementzhang29). Include your platform, ROS distribution and which materials you need.

See [source and media credits](NOTICE.md) for the origins and license of each component.
