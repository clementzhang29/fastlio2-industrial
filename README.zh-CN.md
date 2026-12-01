# FAST-LIO2 工业版 · OTIS 井道定位

[English](README.md) · [自动化部署](docs/deployment.md) · [开发与调试](docs/engineering.zh-CN.md) · [历史定位数据](data/README.md) · [井道飞行动画](docs/demo/index.html)

从现场日志和 AI 调试过程复盘的 8 个案例，涵盖定位断流、地图保存、飞行偏差和柜体回执。 [现场排障档案](docs/field-notes/README.md)

面向无 GNSS 电梯井道的无人机激光惯性定位工程。项目用于 **2026 年上海中国国际进口博览会（进博会）展示**，采用 Livox MID-360、NVIDIA Jetson 和 ROS 2。

展示背景据项目记录。 [中国国际进口博览会](https://www.ciie.org/zbh/)

![搭载激光雷达的 OTIS 无人机原型](docs/assets/otis-prototype.jpg)

井道的平行墙面和重复结构容易让错误地图或历史位姿看起来合理。项目把雷达采样时间、地图状态、位姿发布条件和飞控回传都纳入检查，让现场能查清信号在哪一层出问题。

## 与开源 FAST-LIO 有什么区别

| 层级 | 来源 | 内容 |
| --- | --- | --- |
| 定位算法 | [HKU-MARS FAST-LIO / FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | 迭代滤波、直接点云配准及基于 ikd-Tree 的增量建图。 |
| ROS 2 基线 | [FASTLIO2_ROS2](https://github.com/liangheming/FASTLIO2_ROS2/tree/7baa59f7339ba88ce3b646fe35b23f61031c5d3f) | ROS 2 接入及粗到细的 ICP 重定位。 |
| OTIS 工程应用 | [LIO 补丁](patches/lio_node.patch)、[重定位补丁](patches/localizer_node.patch)、[位姿门禁](src/otis_localization/localization_mode_core.py) | IMU 单位可配置、检查扫描和 IMU 时间覆盖、异常输入锁存、调整发布队列、复用已加载的地图，以及单独检查位姿是否可以向下游发布。 |

[开发与调试说明](docs/engineering.zh-CN.md)整理了代码差异、构建步骤、现场故障和排查顺序。

## 历史定位结果

| 时间或数据集 | 记录结果 | 测量口径 |
| --- | --- | --- |
| 2026-10-04 | 首尾位移 1.15 cm、0.18 cm | 两个拆桨静态窗口。 |
| 2026-11-05 | 外部里程计 Z 峰峰值 5.29 cm、3.62 cm | 两组短时静态恢复观测，分别 15、8 个快照，报告话题速率约 10 Hz。 |
| 南通展示数据集 | 横向残差标准差 0.633 m → 0.164 m | 特定样本内的地图 A/B 对照，缺少独立绝对位置真值。 |

两组 11 月样本可直接复算，统计定义和报告来源见[数据说明](data/README.md)。南通数据与上海进博会展示分别记录。

## 离线验证

```sh
python3 tools/check_localization.py
```

用 Python 3.10+ 标准库检查位姿门禁并复算上述静态指标。

## 一键搭建开发环境

下载 [bootstrap.py](bootstrap.py)，用 Python 3.10+ 执行。

```sh
python3 bootstrap.py setup --json
python3 bootstrap.py webui --port 8096
```

脚本识别 OS、架构和 Jetson 型号，下载公开源码、运行离线测试，并生成 AI 工具可读的 JSON。在支持的 Ubuntu 22.04 或 Jetson 系统上，执行 `setup --build-ros --install-apt` 可安装 Humble 依赖，并编译固定版本的 Livox 驱动、FAST-LIO2、重定位和柜体工程。 [自动化部署说明](docs/deployment.md)

## WebUI 与接驳柜模拟

![接驳柜工作台模拟模式](docs/assets/webui-cabinet-mock.png)

启动后访问 http://127.0.0.1:8096/。这版提供通信状态、寄存器回读、请求应答及故障注入，以早期柜体协议演示。 [WebUI 与后端源码](ros2/otis_cabinet_bridge/) · [PX4 桥接源码](ros2/fastlio2_px4_bridge/) · [历史飞控脚本](engineering/flight-script-reference/)

下图为 2026 年 10 月的现场地面站归档截图，展示 MAVROS、MID360、FAST-LIO 和定位桥接的链路监控。

![OTIS 现场地面站历史截图](docs/assets/webui-field-archive.jpg)

## 展示动画

[![原版井道三维飞行演示预览](docs/assets/shaft-demo.jpg)](docs/demo/index.html)

从 GitHub 下载[独立 HTML 动画](docs/demo/index.html)，用支持 WebGL 的浏览器离线打开。原有 64 秒动画展示爬升、接驳和电梯转运过程。

## 联系与许可

需要完整工程压缩包、AI 辅助调试记录和 AI Agent 自动化部署脚本，请通过[维护者 GitHub 主页](https://github.com/clementzhang29)联系，并说明设备、ROS 版本和所需材料。

各代码模块与素材的来源及许可见[归属说明](NOTICE.md)。
