# DeepSeek Harness 工作记录

[现场档案](README.md)

2026 年 10 月的工作区留下 25 份文件，涉及记录、地图、进程管理和现场监测。下表根据本地文件及历史交接记录整理。工作区的文件能证明实现或提案曾存在。每项实际装机经历需核对部署回执、实际加载的字节及对应测试。

## D01 命令安装后不可见

10 月 5 日保存的会话记录里，安装器打印了 `dsh` 的绝对安装路径，重新登录后 Shell 报 `dsh: command not found`。排查先对照当前用户、当前 Shell、实际 npm 全局目录和 `PATH`，再用安装路径执行 `--version`。绝对路径成功、短命令失败时，检查交互 Shell 与非交互 Shell 各自加载的启动文件。安装日志同时提示部分依赖的安装钩子被跳过，只有运行时另有原生模块错误时才需要进一步核对相应依赖。归档包含诊断过程，最终版本和启动结果待补独立回执。

## 工作区改动索引

| 主题 | 文件 | 可复用的取证思路 |
| --- | --- | --- |
| 数据流、重复实例和网关 | `fastlio_watchdog.sh`、`chain_watchdog.sh`、`dup_guard.sh`、`start_bridge.sh`、`gateway_watchdog.sh`、`mac_webui_watchdog.sh` | 核对发布者数量与源戳。进程、端口、应用遥测分别取样。将观测和恢复动作分别记录，避免多个守护程序同时改变链路。 |
| 换图与重定位 | `relocalize_full.sh`、`switch_map.sh`、`map_selfcheck.sh` | 绑定地图身份和 TF，检查定位是否真的应用地图修正，再确认外部输入流持续。 |
| 建图与预览资源 | `incr_mapping_patch.py`、`preview_toggle_patch.py`、`preview.sh` | 比较启用点云预览前后的资源和数据间隔。跟进保存请求、回执及生成的文件。 |
| 录包和事件分析 | `record_auto.sh`、`auto_split_record.py`、`battery_log.py`、`battery_log.sh`、`landing_tracker.py` | 按模式变化保存原始话题，记录文件完整性。解锁边沿可标注片段，实物离地和接触仍需独立证据。 |
| 定位和飞行状态观察 | `OTIS_起飞前检查体系_方案.md`、`fastlio_guard.py`、`climb_speed_guard.py`、`flight_monitor.py`、`preflight.sh`、`safety_check.sh`、`key_status.sh`、`fc_ctl_step.py` | 保留告警输入、判据、实际观测和动作回执。历史方案包含有副作用的流程，原文件适合对比审查。 |

本地归档索引把这些文件与对应的历史对话及报告关联起来。公开工程可直接使用 [离线检查与只读诊断](../deployment.md)。
