# Automated development setup / 自动化开发部署

Download [bootstrap.py](../bootstrap.py) and run it with Python 3.10+. The downloaded script can clone the repository and complete its local tests. From an existing checkout it uses the adjacent project, so an AI coding agent can run the same checks on its edits.

下载脚本后用 Python 3.10+ 执行。独立脚本会拉取公开工程，仓库内运行则直接测试当前工作副本。

```sh
curl -fL https://raw.githubusercontent.com/clementzhang29/fastlio2-industrial/main/bootstrap.py -o bootstrap.py
python3 bootstrap.py detect --json
python3 bootstrap.py setup --json
python3 bootstrap.py webui --port 8096
```

Open http://127.0.0.1:8096/ to inspect the cabinet simulator. It uses the archived WebUI frontend and backend with an in-process mock, so it also runs on macOS. The historical profile models 40004 as a stocking request. Later cabinet protocol revisions assigned different completion signals. Compare the active PLC documentation before integrating a real cabinet.

浏览器打开 http://127.0.0.1:8096/ 可体验请求、回读、故障注入和模拟复位。该 WebUI 使用早期协议，其中 40004 为备货请求。后期联调协议对完成回执另有定义，需按现场 PLC 版本核对。

## Jetson or Ubuntu 22.04

```sh
# Development workspace on a fresh, supported target
python3 bootstrap.py setup --workspace ~/otis-development --build-ros --install-apt --json

# With the OS dependencies already installed
python3 bootstrap.py setup --workspace ~/otis-development --build-ros --json
```

The detection step reads the Device Tree model, L4T release, OS version and CPU architecture. The ROS build path targets Ubuntu 22.04 on arm64/amd64, including Jetson with L4T R36 and Ubuntu 22.04. Other targets can run the portable tests and WebUI. Install the correct JetPack image first using NVIDIA's hardware-specific instructions.

`--install-apt` installs ROS 2 Humble and build dependencies via the local package manager. On a fresh host it verifies the checksum of the ROS apt-source package. The build fetches pinned FASTLIO2_ROS2, Livox SDK2, Livox ROS driver and Sophus revisions. SDK and Sophus are installed to the workspace prefix. It applies the public patches, builds the ROS packages, and checks that the built package prefixes resolve. The JSON report returns `ros_setup`, Git revisions and completed steps.

脚本读取板卡型号、L4T、Ubuntu 版本和架构。支持目标上可安装 Humble 及依赖，从固定提交构建 SDK、Livox ROS 驱动、FAST-LIO2、重定位和接驳柜工程。JetPack 系统镜像按具体板型预先安装。ROS 源码、构建、安装目录均位于 `--workspace`。

## Develop and debug / 开发调试

- Run `python3 bootstrap.py test --json` after changes. Supply `--project PATH` when the script and checkout are separate. A standalone download accepts a branch, tag or commit through `--ref`.
- Feed the returned JSON to an AI agent. Use `platform.humble_build_supported` to select the build path, `failure.step` to locate a failure and `dirty_checkout` to distinguish a working copy from a committed revision. Use the terminal logs for a failing command.
- On a built workspace, `python3 bootstrap.py diagnose --json` reports ROS topic types and publisher counts in the current ROS domain. Use `--workspace` if you chose a different directory. A topic with one publisher still needs timing and data checks.
- Continue ROS debugging in an isolated ROS domain using the overlay returned as `ros_setup`. Check source timestamps, topic types, publisher count and map provenance. [Engineering guide](engineering.md) · [中文调试指南](engineering.zh-CN.md)
- The PX4 bridge source is in [ros2/fastlio2_px4_bridge](../ros2/fastlio2_px4_bridge/). It is a separate ROS 2 component and needs the matching `px4_msgs` dependency. Historical flight-script source is included under [engineering/flight-script-reference](../engineering/flight-script-reference/).

## Snapshot coverage / 发布范围

The public repository combines pinned upstream revisions, archived OTIS C++ patches, pose-admission code, the cabinet ROS package and simulator, WebUI, a separate PX4 bridge, and historical flight-script references. The historical Livox patch covers the three message-header stamp lines found in the migration snapshot. The original device-clock anchoring changes in `pub_handler.cpp`, the newer mobile control console, per-aircraft configuration and complete on-site evidence require the original archive. The maintainers can supply those materials separately. [Project contact](https://github.com/clementzhang29)
