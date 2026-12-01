"""安全的实时建图/预建图定位模式状态机。

本模块不依赖 ROS 2，因此可以在机载电脑和开发机上单元测试。它只负责三件事：

1. 校验预建地图路径，并等待真正的地图后端（FAST-LIO/定位插件）报告地图已加载；
2. 对首次重定位和运行中位姿做连续帧、位置跳变、航向跳变及超时检查；
3. 给上层节点一个明确的 ``publish`` 门禁，只有通过门禁的位姿才能发给飞控。

重要限制：FAST-LIO 的具体地图加载/重定位接口因版本和分支不同，不能在这里假设
“读入 PCD 就自动定位”。因此本状态机通过 ``/otis/localization/map_ready`` 接收
实际后端的就绪信号。没有这个信号时，预建图模式会保持在 MAP_LOADING，宁可不发
视觉位姿，也不会把未经验证的位姿送入飞控闭环。
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Mapping


VALID_MODES = frozenset({"mapping", "localization"})
VALID_STATES = frozenset(
    {
        "DISABLED",
        "MAPPING",
        "MAP_LOADING",
        "WAITING_FOR_RELOCALIZATION",
        "LOCALIZATION",
        "LOCALIZATION_DEGRADED",
        "LOCALIZATION_LOST",
    }
)


def source_timestamp_error(
    stamp_s: float,
    now_s: float,
    *,
    max_age_s: float = 0.5,
    future_tolerance_s: float = 0.1,
) -> str | None:
    """Validate a source timestamp without confusing it with callback time.

    The caller supplies ``now_s`` from the same clock domain as ``stamp_s``.
    This helper is intentionally separate from the ROS adapter so replay tests
    can verify zero, stale, future, NaN and Inf inputs deterministically.
    """
    try:
        stamp = float(stamp_s)
        now = float(now_s)
        max_age = float(max_age_s)
        future_tolerance = float(future_tolerance_s)
    except (TypeError, ValueError):
        return "源时间戳无效"
    if not all(math.isfinite(value) for value in (stamp, now, max_age, future_tolerance)):
        return "源时间戳为 NaN/Inf"
    if stamp <= 0.0:
        return "源时间戳为零或负数"
    if max_age < 0.0 or future_tolerance < 0.0:
        return "时间戳容差配置无效"
    age = now - stamp
    if age > max_age:
        return f"源时间戳陈旧 {age:.3f}s"
    if age < -future_tolerance:
        return f"源时间戳超前 {-age:.3f}s"
    return None


@dataclass(frozen=True)
class LocalizationDecision:
    """一次位姿输入后的不可变决策结果。

    ``publish`` 是唯一允许 ROS 节点发布到飞控的门。``accepted`` 只表示消息
    通过了有限值和跳变检查，并不等价于已经完成重定位；首次稳定窗口内通常
    ``accepted=True`` 而 ``publish=False``。
    """

    accepted: bool
    publish: bool
    state: str
    quality: float
    reason: str
    jump_m: float | None = None
    jump_deg: float | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "accepted": self.accepted,
            "publish": self.publish,
            "state": self.state,
            "quality": round(self.quality, 4),
            "reason": self.reason,
            "jump_m": self.jump_m,
            "jump_deg": self.jump_deg,
        }


class LocalizationModeManager:
    """管理 mapping/localization 模式和飞控视觉位姿发布门禁。

    参数：
        mode: 启动模式；``mapping`` 也必须通过连续稳定帧，``localization``
            必须经过地图路径和地图后端就绪检查。
        map_path: 预建地图文件或目录。这里只验证路径，不假装加载地图。
        require_map_ready: 是否必须等待后端 ``on_map_loaded(True)``。真实飞行应保持
            ``True``；只有离线仿真或已由外部启动器保证加载时才可以关闭。
        stable_frames: 首次重定位和丢失后恢复所需的连续稳定帧数。
        max_relocalization_jump_m/max_relocalization_jump_deg: 相邻候选位姿的最大
            跳变，防止地图坐标突然跳到错误楼层/电梯井位置。
        pose_timeout_s: 超过该时间没有新位姿就进入 ``LOCALIZATION_LOST``。

    替代原代码的问题：原 ``vision_pub_node.py`` 只做 topic 转发，只要收到一帧
    FAST-LIO 输出就发给 MAVROS；它无法区分“正在建图”和“正在使用旧地图”，也没有
    首次重定位稳定窗口、地图未就绪门禁或定位丢失后的停发逻辑。本类将这些隐含
    假设变成可观察状态，并把危险的发布决定集中到一个可测试函数。
    """

    def __init__(
        self,
        *,
        mode: str = "mapping",
        map_path: str = "",
        require_map_ready: bool = True,
        stable_frames: int = 12,
        max_relocalization_jump_m: float = 0.5,
        max_relocalization_jump_deg: float = 10.0,
        # ── zc1007 新增：跳变判据的【恢复窗口】────────────────────────────
        # 原实现在跳变超限时**不更新 _last_pose**，参考基准被永久冻结 ——
        # 之后每一帧都与那个陈旧基准比较，跳变永远"超限"，进入不可恢复的
        # LOCALIZATION_DEGRADED。实测：人工搬动雷达造成 0.523m/94.77° 跳变后，
        # pose_age 一路涨到 155s，/mavros/odometry/out 彻底断流，看起来像
        # "雷达没数据"，实际雷达/FAST-LIO/localizer/桥接全部正常。
        # 修复：持续统计【输入源自身是否连续】；若输入流本身是自洽的（每帧步长在
        # 阈值内）却与我们冻结的参考差距很大，说明是**我们的参考过期了**，
        # 而不是输入错误 —— 此时重置参考、重新走稳定窗口，而不是死等。
        recover_stable_frames: int = 30,
        pose_timeout_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not callable(clock):
            raise TypeError("clock must be callable")
        if int(stable_frames) < 1:
            raise ValueError("stable_frames must be >= 1")
        if float(max_relocalization_jump_m) <= 0:
            raise ValueError("max_relocalization_jump_m must be positive")
        if float(max_relocalization_jump_deg) <= 0:
            raise ValueError("max_relocalization_jump_deg must be positive")
        if float(pose_timeout_s) <= 0:
            raise ValueError("pose_timeout_s must be positive")
        if int(recover_stable_frames) < 1:
            raise ValueError("recover_stable_frames must be >= 1")
        if mode not in VALID_MODES:
            raise ValueError("mode must be 'mapping' or 'localization'")

        self._clock = clock
        self._stable_frames_required = int(stable_frames)
        self._max_jump_m = float(max_relocalization_jump_m)
        self._max_jump_deg = float(max_relocalization_jump_deg)
        self._pose_timeout_s = float(pose_timeout_s)
        self._recover_stable_frames = int(recover_stable_frames)
        self.require_map_ready = bool(require_map_ready)
        self.mode = "mapping"
        self.state = "MAPPING"
        self.map_path = str(map_path or "").strip()
        # map_ready 只表示预建图后端真正完成加载；实时建图输入单独记录。zc1005
        self.map_ready = False
        self.mapping_input_ready = False
        self.backend_reason = "实时建图模式等待 FAST-LIO 实时输入"
        self.quality = 0.0
        self.reason = self.backend_reason
        self._last_pose: tuple[float, float, float, float] | None = None
        self._last_pose_at: float | None = None
        self._stable_count = 0
        # zc1007: 输入源自洽性（用于跳变判据的可恢复性，见 recover_stable_frames）
        self._input_stable_count = 0
        self._last_raw_pose: tuple[float, float, float, float] | None = None
        self._last_source_stamp_s: float | None = None
        self._last_decision = LocalizationDecision(False, False, self.state, 0.0, self.reason)

        if mode == "localization":
            result = self.request_mode(mode, map_path=map_path)
            if not result[0]:
                raise ValueError(result[1])

    @staticmethod
    def validate_map_path(map_path: str) -> tuple[bool, str]:
        """验证路径存在且可读；不读取点云，不把路径存在误当成定位成功。

        输入：地图文件或地图目录字符串。
        输出：``(ok, reason)``。路径为空、不可读或不存在时返回 ``False``。
        风险：PCD、ikd-Tree、pose graph 等格式不同，本函数不会验证格式兼容性；
        格式和传感器外参必须由实际地图后端及元数据检查完成。
        """
        candidate = str(map_path or "").strip()
        if not candidate:
            return False, "预建图模式必须配置 map_path"
        path = Path(candidate).expanduser()
        try:
            if not path.exists():
                return False, f"地图路径不存在：{path}"
            if not os.access(path, os.R_OK):
                return False, f"地图路径不可读：{path}"
        except OSError as exc:
            return False, f"地图路径检查失败：{exc}"
        return True, "地图路径存在，等待地图后端报告加载完成"

    def request_mode(self, mode: str, *, map_path: str | None = None) -> tuple[bool, str]:
        """请求切换模式并重置相关状态。

        ``mapping`` 会清除预建图门禁并进入 MAPPING；此时 ``map_ready`` 保持 False，
        只有 ``mapping_input_ready`` 表示已经收到有效 FAST-LIO 实时输入。``localization`` 先校验地图
        路径，再进入 MAP_LOADING，随后必须由 ``on_map_loaded(True)`` 打开定位流程。
        函数不会直接加载地图，也不会在切换瞬间发布位姿。这样修复了原代码只能
        靠改 launch/topic 重启、且重启后可能立刻把错误地图坐标发给飞控的问题。
        """
        requested = str(mode or "").strip().lower()
        if requested not in VALID_MODES:
            return False, f"不支持的定位模式：{mode}"
        if map_path is not None and str(map_path).strip():
            self.map_path = str(map_path).strip()

        self._reset_pose_gate()
        self.mapping_input_ready = False
        self.mode = requested
        if requested == "mapping":
            self.state = "MAPPING"
            # 实时建图没有“预建地图已就绪”状态；该字段必须保持 False。zc1005
            self.map_ready = False
            self.mapping_input_ready = False
            self.backend_reason = "实时建图模式等待 FAST-LIO 实时输入"
            self.quality = 0.0
            self.reason = self.backend_reason
            self._last_decision = LocalizationDecision(False, False, self.state, self.quality, self.reason)
            return True, "已切换到实时建图模式"

        ok, reason = self.validate_map_path(self.map_path)
        self.map_ready = False
        self.quality = 0.0
        self.backend_reason = reason
        self.reason = reason
        if not ok:
            self.state = "LOCALIZATION_LOST"
            self._last_decision = LocalizationDecision(False, False, self.state, self.quality, reason)
            return False, reason
        self.state = "MAP_LOADING"
        if not self.require_map_ready:
            self.on_map_loaded(True, reason="require_map_ready=false：由启动配置保证地图后端已就绪")
        else:
            self._last_decision = LocalizationDecision(False, False, self.state, self.quality, self.reason)
        return True, "预建图路径已校验，等待地图后端和首次重定位"

    def on_map_loaded(self, ready: bool, *, reason: str = "") -> tuple[bool, str]:
        """接收实际 FAST-LIO/定位后端的地图加载结果。

        输入 ``ready=False`` 时保持停发；``ready=True`` 只代表地图后端可用，仍要
        经过稳定帧重定位。未处于 localization 模式的信号会被忽略，避免旧进程或
        其他节点误打开飞控门禁。
        """
        if self.mode != "localization":
            return False, "当前不是预建图定位模式，忽略地图就绪信号"
        self.map_ready = bool(ready)
        self.backend_reason = str(reason or ("地图后端已就绪" if ready else "地图后端未就绪"))
        if ready:
            self.state = "WAITING_FOR_RELOCALIZATION"
            self.reason = "地图已加载，等待连续稳定重定位帧"
            self.quality = 0.0
        else:
            self.state = "MAP_LOADING"
            self.reason = self.backend_reason
            self.quality = 0.0
        self._reset_pose_gate(keep_state=True)
        self._last_decision = LocalizationDecision(False, False, self.state, self.quality, self.reason)
        return True, self.reason

    def on_pose(
        self,
        x_m: float,
        y_m: float,
        z_m: float,
        yaw_rad: float,
        *,
        source_stamp_s: float | None = None,
    ) -> LocalizationDecision:
        """检查一帧转换后的位姿，并返回是否可以送入飞控的决策。

        坐标应已完成传感器到飞控的轴变换；本类只做质量门禁，不改变坐标。首次
        重定位必须连续 ``stable_frames`` 帧且跳变均在阈值内，之后任何超阈值跳变
        都被丢弃并进入 DEGRADED。定位超时由 ``tick`` 处理。即使 ``accepted`` 为
        真，在稳定窗口结束前也不得发布，这正是防止“错误地图一帧把飞控拉走”的
        核心修复。
        """
        values = (float(x_m), float(y_m), float(z_m), float(yaw_rad))
        if not all(math.isfinite(value) for value in values):
            return self._decision(False, False, 0.0, "位姿包含 NaN/Inf")

        now = self._clock()
        self._last_source_stamp_s = source_stamp_s
        if self.mode == "mapping":
            self.state = "MAPPING"
            self.map_ready = False
            self.mapping_input_ready = False
            if self._last_pose is None:
                self._last_pose = values
                self._last_pose_at = now
                self._stable_count = 1
                self.quality = min(1.0, self._stable_count / self._stable_frames_required)
                return self._decision(True, False, self.quality,
                                      f"实时建图稳定帧 {self._stable_count}/{self._stable_frames_required}",
                                      cache=False)

        if self.mode != "mapping" and (not self.map_ready or self.state == "MAP_LOADING"):
            return self._decision(False, False, 0.0, self.reason)

        if self._last_pose is None:
            self._last_pose = values
            self._last_pose_at = now
            self._stable_count = 1
            self.quality = min(1.0, self._stable_count / self._stable_frames_required)
            if self._stable_count >= self._stable_frames_required:
                self.state = "LOCALIZATION"
                self.reason = "预建图定位已通过稳定性门禁"
                return self._decision(True, True, self.quality, self.reason, cache=False)
            self.state = "WAITING_FOR_RELOCALIZATION"
            return self._decision(True, False, self.quality, "收到首帧，等待重定位稳定窗口", cache=False)

        jump_m = math.sqrt(sum((values[i] - self._last_pose[i]) ** 2 for i in range(3)))
        jump_deg = math.degrees(abs(self._angle_delta(values[3], self._last_pose[3])))

        # ── zc1007: 输入源【自身】是否连续 ──────────────────────────────
        # 注意这里比的是"上一帧输入"，与 _last_pose（我们接受并作为基准的位姿）
        # 无关。目的是区分两种情况：
        #   (a) 输入流自身在跳      → 真的坏数据，继续拒绝
        #   (b) 输入流连续自洽，只是与我们冻结的基准差很远
        #                           → 是我们的基准过期了，应重置基准
        if self._last_raw_pose is None:
            self._input_stable_count = 1
        else:
            raw_step_m = math.sqrt(
                sum((values[i] - self._last_raw_pose[i]) ** 2 for i in range(3))
            )
            raw_step_deg = math.degrees(
                abs(self._angle_delta(values[3], self._last_raw_pose[3]))
            )
            if raw_step_m <= self._max_jump_m and raw_step_deg <= self._max_jump_deg:
                self._input_stable_count += 1
            else:
                self._input_stable_count = 1
        self._last_raw_pose = values

        if jump_m > self._max_jump_m or jump_deg > self._max_jump_deg:
            if self.mode == "mapping":
                # 实时建图没有 map->odom 重定位参考。拒绝当前跳变帧，并以
                # 当前输入作为新的候选基线；后续仍必须重新累计完整稳定窗口。
                # 这样不会把坏帧发布出去，也不会因一次坏帧永久卡死。
                self._last_pose = values
                self._last_pose_at = now
                self._stable_count = 0
                self._input_stable_count = 0
                self.mapping_input_ready = False
                self.state = "MAPPING"
                self.quality = 0.0
                self.reason = (
                    f"实时建图位姿跳变超限：{jump_m:.3f}m/{jump_deg:.2f}deg，"
                    "当前帧拒绝，重新累计稳定窗口"
                )
                return self._decision(False, False, 0.0, self.reason,
                                      jump_m, jump_deg, cache=False)
            if self._input_stable_count >= self._recover_stable_frames:
                # 输入源已连续自洽足够久 → 判定是我们的参考过期，重置基准并重新稳定。
                # 重置后 from scratch 走稳定窗口：accepted=True 但 publish=False，
                # 需连续 stable_frames 帧通过才会恢复发布 —— 既不永久卡死，
                # 也不会把跳变值直接灌给飞控。
                self._last_pose = values
                self._last_pose_at = now
                self._stable_count = 1
                self._input_stable_count = 0
                self.state = "WAITING_FOR_RELOCALIZATION"
                self.quality = min(1.0, 1.0 / float(self._stable_frames_required))
                self.reason = (
                    f"跳变 {jump_m:.3f}m/{jump_deg:.2f}deg 超阈值，但输入源已连续 "
                    f"{self._recover_stable_frames} 帧自洽 → 判定参考过期，重置基准并重新稳定"
                )
                return self._decision(True, False, self.quality, self.reason,
                                      jump_m, jump_deg, cache=False)
            self._stable_count = 0
            self.state = "LOCALIZATION_DEGRADED"
            self.quality = 0.0
            self.reason = (
                f"位姿跳变超限：{jump_m:.3f}m/{jump_deg:.2f}deg，已停止发布，等待恢复"
                f"（输入源自洽 {self._input_stable_count}/{self._recover_stable_frames}）"
            )
            return self._decision(False, False, 0.0, self.reason, jump_m, jump_deg, cache=False)

        self._last_pose = values
        self._last_pose_at = now
        self._stable_count += 1
        self.quality = min(1.0, self._stable_count / self._stable_frames_required)
        if self._stable_count < self._stable_frames_required:
            if self.mode == "mapping":
                self.state = "MAPPING"
                self.mapping_input_ready = False
            else:
                self.state = "WAITING_FOR_RELOCALIZATION" if self.state != "LOCALIZATION_DEGRADED" else self.state
            self.reason = f"重定位稳定帧 {self._stable_count}/{self._stable_frames_required}"
            return self._decision(True, False, self.quality, self.reason, jump_m, jump_deg, cache=False)

        if self.mode == "mapping":
            self.state = "MAPPING"
            self.mapping_input_ready = True
            self.reason = "实时建图位姿已通过稳定性门禁"
        else:
            self.state = "LOCALIZATION"
            self.reason = "预建图定位已通过稳定性门禁"
        return self._decision(True, True, self.quality, self.reason, jump_m, jump_deg, cache=False)

    def reject_input(self, reason: str) -> LocalizationDecision:
        """记录一帧未进入状态机的输入并关闭发布门禁。

        ROS 适配层在发现 NaN/Inf、超范围或乱序消息时调用此函数，避免直接
        触碰私有缓存；实时建图也不会因为一帧坏数据继续被误报为健康。
        """
        self.quality = 0.0
        self.mapping_input_ready = False
        if self.mode == "localization":
            self.state = "LOCALIZATION_DEGRADED"
        self.reason = str(reason)
        return self._decision(False, False, 0.0, self.reason)

    def tick(self) -> LocalizationDecision:
        """周期性检查位姿超时；定位丢失时返回停发决策。

        原转发节点没有“没有新位姿”的状态，因此 ROS topic 断流时飞控可能继续
        使用过期视觉信息。现在一旦超过 ``pose_timeout_s``，状态变为 LOST，
        ``can_publish_to_flight_controller`` 也会返回 False。
        """
        if self._last_pose_at is not None:
            age = self._clock() - self._last_pose_at
            if age > self._pose_timeout_s:
                self._stable_count = 0
                self.quality = 0.0
                if self.mode == "localization":
                    self.state = "LOCALIZATION_LOST"
                    self.reason = f"定位位姿超时 {age:.3f}s"
                else:
                    # 实时建图输入断流时停发，避免把最后一帧继续当成有效外部位姿。zc1005
                    self.state = "MAPPING"
                    self.mapping_input_ready = False
                    self.reason = f"实时建图输入超时 {age:.3f}s"
                return self._decision(False, False, 0.0, self.reason)
        return self._decision(
            self.state in {"MAPPING", "LOCALIZATION"},
            self.can_publish_to_flight_controller(),
            self.quality,
            self.reason,
        )

    def can_publish_to_flight_controller(self) -> bool:
        """返回当前是否允许发布视觉位姿；这是飞控输出的唯一状态门禁。"""
        return self.state in {"MAPPING", "LOCALIZATION"} and (
            (self.mode == "mapping" and self.mapping_input_ready)
            or (self.mode == "localization" and self.map_ready)
        )

    def status(self) -> dict[str, Any]:
        """生成给地面站的稳定 JSON 字段，包含模式、状态、质量和停发原因。"""
        age = None
        if self._last_pose_at is not None:
            age = max(0.0, self._clock() - self._last_pose_at)
        return {
            "mode": self.mode,
            "state": self.state,
            "map_path": self.map_path,
            "map_ready": self.map_ready,
            "mapping_input_ready": self.mapping_input_ready,
            "require_map_ready": self.require_map_ready,
            "quality": round(self.quality, 4),
            "stable_frames": self._stable_count,
            "stable_frames_required": self._stable_frames_required,
            "pose_age_s": round(age, 4) if age is not None else None,
            "publish_allowed": self.can_publish_to_flight_controller(),
            "reason": self.reason,
            "backend_reason": self.backend_reason,
            "source_stamp_s": self._last_source_stamp_s,
            "last_decision": self._last_decision.as_dict(),
        }

    def _decision(
        self,
        accepted: bool,
        publish: bool,
        quality: float,
        reason: str,
        jump_m: float | None = None,
        jump_deg: float | None = None,
        *,
        cache: bool = True,
    ) -> LocalizationDecision:
        result = LocalizationDecision(accepted, publish, self.state, quality, reason, jump_m, jump_deg)
        if cache:
            self._last_decision = result
        return result

    def _reset_pose_gate(self, *, keep_state: bool = False) -> None:
        self._last_pose = None
        self._last_pose_at = None
        self._stable_count = 0
        self._input_stable_count = 0
        self._last_raw_pose = None
        self._last_source_stamp_s = None
        if not keep_state:
            self.quality = 0.0

    @staticmethod
    def _angle_delta(current: float, previous: float) -> float:
        return (current - previous + math.pi) % (2.0 * math.pi) - math.pi


def parse_mode_command(raw: str | Mapping[str, Any]) -> tuple[str, str | None]:
    """解析 ROS ``std_msgs/String`` 的纯文本或 JSON 模式命令。

    支持 ``mapping``、``localization``，以及 ``{"mode":"localization",
    "map_path":"..."}``。拒绝重复/错误类型由 JSON 解析器处理，避免浏览器命令
    绕过状态机。"""
    if isinstance(raw, Mapping):
        payload = dict(raw)
    else:
        text = str(raw or "").strip()
        if not text:
            raise ValueError("定位模式命令为空")
        if text.startswith("{"):
            payload = json.loads(text)
            if not isinstance(payload, dict):
                raise ValueError("定位模式 JSON 必须是对象")
        else:
            payload = {"mode": text}
    mode = str(payload.get("mode", "")).strip().lower()
    map_path = payload.get("map_path")
    if map_path is not None and not isinstance(map_path, str):
        raise ValueError("map_path 必须是字符串")
    if mode not in VALID_MODES:
        raise ValueError(f"不支持的定位模式：{mode}")
    return mode, map_path
