"""fc_ctl_step.py - 送货/返程按键控制（分段 + 全自动模式）。

手动按键（全程手持遥控器，出现异常立即接管）：
  1 解锁（自动夹爪模式下先夹紧）；0 解锁（自动夹爪模式下先松开）
  6 爬升 + 右移到接驳柜上方后悬停；7 确认后下降；8 返程爬升 + 左移 + 下降
夹爪动作由 fc_ctl_step_config.py 的 GRIPPER_AUTO 控制，默认手动：
  False 脚本不自动夹紧/松开；True 按 1/0/6/7/8/9/d/r 流程自动动作。
自动模式（一次触发连续执行；按 a 中止，立即由飞手接管）：
  9 全自动 1-6-7-0-8
  d 送货阶段全自动 1-6-7
  r 返航阶段全自动 0-8
自动模式只是把原有分段步骤串起来，不改变任何速度/高度/距离参数。
自动模式运行中若飞控模式离开 OFFBOARD（飞手接管），脚本立即停止并退出，
同时拒绝后续的 arm/set_mode/setpoint 指令。
横移轴实测约定：y 减小 = 右移，y 增大 = 左移（与 fc_ctl_step_34.py、fc_ctl_step_5.py 一致；原纵向 x 偏移已停用）。
该方向由重定位后的机头朝向决定（预建图时机头朝向相反），改动前必须先台架确认。
场景参数从同目录的 fc_ctl_step_config.py 读取；自动模式复用同一套 R68_ 参数。
"""
import os, sys, time, threading, select
import rclpy
from rclpy.node import Node
import mavros_msgs.msg as M
import mavros_msgs.srv as S
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from rclpy.qos import QoSProfile, ReliabilityPolicy

TAKEOFF_ALT = float(os.environ.get('TAKEOFF_ALT', '0.3'))
YAW_TARGET = float(os.environ.get('YAW_TARGET', '-1.57'))  # 0 = 机头朝 NED +x 方向
STEP_M = float(os.environ.get('STEP_M', '0.02'))
STEP_IVAL = float(os.environ.get('STEP_IVAL', '0.05'))
RATE = 50.0

from fc_ctl_step_config import (
    GRIPPER_AUTO,
    COMMON_CLIMB_MPS,
    COMMON_MOVE_MPS,
    COMMON_HOVER_S,
    COMMON_DESCEND_MPS,
    R68_CLIMB_TARGET_Z_M,
    R68_RETURN_CLIMB_TARGET_Z_M,
    R68_LONGITUDINAL_M,
    R68_DELIVERY_LAND_TARGET_Z_M,
    R68_RETURN_LAND_TARGET_Z_M,
)


class BatteryMonitor:
    """订阅并格式化电池状态；低压只告警，不拦截飞行操作。"""

    ENABLED = False
    TOPIC = '/mavros/battery'
    MINIMUM_VOLTAGE = 0.0
    WARN_INTERVAL = 10.0

    def __init__(self, node, qos):
        self.node = node
        self.voltage = None
        self.percentage = None
        self._warn_t = 0.0
        self._subscription = None
        if self.ENABLED:
            self._subscription = node.create_subscription(
                BatteryState, self.TOPIC, self._on_battery, qos)

    def _on_battery(self, msg):
        if not self.ENABLED:
            return
        try:
            voltage = float(msg.voltage)
            self.voltage = voltage if voltage > 0.0 else None
            percentage = getattr(msg, 'percentage', None)
            self.percentage = float(percentage) if percentage is not None else None
        except (TypeError, ValueError, AttributeError) as exc:
            self.node.get_logger().warning(
                f'无法解析电池状态: {exc}', throttle_duration_sec=5.0)

    def format_status(self):
        if not self.ENABLED:
            return 'V=off'
        if self.voltage is None:
            return 'V=?'
        status = f'V={self.voltage:.2f}'
        if self.percentage is not None and 0.0 <= self.percentage <= 1.0:
            status += f'({self.percentage * 100:.0f}%)'
        return status

    def report(self, tag=''):
        if not self.ENABLED:
            return
        if self.voltage is None:
            self.node.get_logger().warn(
                f'电池电压未知(/mavros/battery 还没数据?)   [{tag}]')
            return
        self.node.get_logger().info(f'电池 {self.format_status()}   [{tag}]')
        if (self.MINIMUM_VOLTAGE > 0.0 and
                self.voltage < self.MINIMUM_VOLTAGE):
            now = time.time()
            if now - self._warn_t > self.WARN_INTERVAL:
                self._warn_t = now
                self.node.get_logger().warn(
                    f'低压告警: 电池 {self.format_status()} < '
                    f'MINIMUM_VOLTAGE({self.MINIMUM_VOLTAGE:.2f}V)   [{tag}]')


class GripperController:
    """管理夹爪指令及刷新；话题和 ch7/ch8 控制值为本设备固定设置。"""

    TOPIC = '/mavros/actuator_control'
    CLOSE_VALUES = (-0.75, -1.0)
    OPEN_VALUES = (1.0, 1.0)
    OFF_VALUES = (0.0, 0.0)
    REFRESH_HZ = 20.0
    HOLD_S = 3.0

    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(
            M.ActuatorControl, self.TOPIC, 10)
        self._channels = [0.0] * 8
        self._active = False
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._refresh, name='gripper-refresh', daemon=True)
        self._thread.start()

    def _publish(self, channels):
        msg = M.ActuatorControl()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.group_mix = 0
        msg.controls = list(channels)
        self.publisher.publish(msg)

    def _refresh(self):
        """按设定频率持续刷新夹爪控制指令。"""
        period = 1.0 / max(1.0, self.REFRESH_HZ)
        while rclpy.ok() and not self._stop.is_set():
            with self._lock:
                active, channels = self._active, list(self._channels)
            if active:
                try:
                    self._publish(channels)
                except Exception as exc:
                    self.node.get_logger().warning(
                        f'夹爪后台刷新失败: {exc}', throttle_duration_sec=5.0)
            time.sleep(period)

    def _set(self, pair, label):
        with self._lock:
            self._channels[6], self._channels[7] = float(pair[0]), float(pair[1])
            self._active = True
            channels = list(self._channels)
        self._publish(channels)
        self.node.get_logger().info(
            f'夹爪 {label}: {pair} (ch7={channels[6]:.2f} ch8={channels[7]:.2f}) '
            f'后台持续刷新 {self.REFRESH_HZ:.0f}Hz')

    def close_and_wait(self, label):
        self._set(self.CLOSE_VALUES, label)
        time.sleep(self.HOLD_S)

    def open_and_wait(self, label):
        self._set(self.OPEN_VALUES, label)
        time.sleep(self.HOLD_S)

    def set_open(self):
        self._set(self.OPEN_VALUES, '松开(手动)')

    def set_close(self):
        self._set(self.CLOSE_VALUES, '夹紧(手动)')

    def set_off(self):
        self._set(self.OFF_VALUES, '全关(手动)')

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=0.2)


class FC(Node):
    # ---- 初始化与状态订阅 ----
    def __init__(self):
        super().__init__('fc_ctl_step')
        self.cli_mode = self.create_client(S.SetMode, '/mavros/set_mode')
        self.cli_arm = self.create_client(S.CommandBool, '/mavros/cmd/arming')
        self.pub = self.create_publisher(M.PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.state = None
        self.pos = None
        self._last_target = None       # 最近一次位置 setpoint，供状态显示
        self._delivery_phase = 'idle'
        self._delivery_hold_target = None
        self._delivery_phase_lock = threading.Lock()
        # 同一时间只允许一个飞行动作占用 setpoint；a 键置位后各步骤在下一个检查点退出
        self._motion = None
        self._motion_lock = threading.Lock()
        self._abort = threading.Event()
        # 自动流程中检测飞手切模式：一旦离开 OFFBOARD，置位并退出脚本
        self._takeover = threading.Event()
        self._auto_guard = False
        self._auto_seen_offboard = False
        self.create_subscription(M.State, '/mavros/state', self._cb_state, 10)
        qos_be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseStamped, '/mavros/odometry/out', self._cb_pos, qos_be)
        self.battery = BatteryMonitor(self, qos_be)
        self.gripper = GripperController(self)
        self._wait_srv()

    # ---- 服务等待与状态回调 ----
    def _wait_srv(self):
        for cli, name in ((self.cli_mode, '/mavros/set_mode'),
                          (self.cli_arm, '/mavros/cmd/arming')):
            try:
                cli.wait_for_service(timeout_sec=5)
                self.get_logger().info(f'服务 {name} 就绪')
            except Exception:
                self.get_logger().warn(f'服务 {name} 不可用(检查 mavros)')

    def _cb_state(self, m):
        self.state = m
        if not self._auto_guard:
            return
        if m.mode == 'OFFBOARD':
            self._auto_seen_offboard = True
        elif self._auto_seen_offboard:
            self._on_takeover(m.mode)

    def _cb_pos(self, m):
        self.pos = (m.pose.position.x, m.pose.position.y, m.pose.position.z)

    # ---- 自动流程的飞手接管保护 ----
    def _begin_auto_guard(self):
        """自动流程启动时记录是否已在 OFFBOARD；之后离开即视为飞手接管。"""
        self._auto_seen_offboard = bool(
            self.state is not None and self.state.mode == 'OFFBOARD')
        self._auto_guard = True

    def _end_auto_guard(self):
        self._auto_guard = False
        self._auto_seen_offboard = False

    def _on_takeover(self, mode):
        if self._takeover.is_set():
            return
        self._takeover.set()
        self._abort.set()
        self.get_logger().warn(
            f'检测到模式切换(OFFBOARD -> {mode}) | 飞手已接管，自动退出脚本')

    # ---- 动作互斥与中止 ----
    def _claim_motion(self, name):
        """进入飞行流程前占用动作槽，避免两个流程同时抢 setpoint。"""
        if self._takeover.is_set():
            self.get_logger().warn(f'{name} 已拒绝 | 飞手已接管')
            return False
        with self._motion_lock:
            if self._motion is not None:
                self.get_logger().warn(
                    f'{name} 暂不可用 | 正在执行:{self._motion}')
                return False
            self._motion = name
            self._abort.clear()
            return True

    def _release_motion(self, name):
        with self._motion_lock:
            if self._motion == name:
                self._motion = None

    def _check_abort(self):
        if self._takeover.is_set():
            raise RuntimeError('检测到模式切换，飞手已接管')
        if self._abort.is_set():
            raise RuntimeError('已请求中止(a)，请飞手立即接管')

    def _set_abort(self):
        with self._motion_lock:
            if self._abort.is_set():
                self.get_logger().warn('中止已请求 | 请飞手立即接管')
                return
            self._abort.set()
            motion = self._motion
        self.get_logger().warn(
            f'已请求中止({motion or "当前无飞行动作"}) | '
            f'请飞手立即接管，脚本不再推进后续步骤')

    def _armed(self):
        return bool(self.state is not None and self.state.armed)

    def _wait_armed(self, timeout_s=2.0):
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            if self._armed():
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.1)

    def _auto_preflight(self):
        """自动模式启动前检查；无位置反馈时按开环原点处理（与手动一致）。"""
        if self.state is None or not getattr(self.state, 'connected', False):
            self.get_logger().error('自动任务中止 | mavros 未连接飞控')
            return False
        if self.pos is None:
            self.get_logger().warn(
                f'无位置反馈 | 以 (0,0,{TAKEOFF_ALT}) 为原点开环执行')
        return True

    # ---- 飞控服务调用 ----
    def _call(self, cli, req, tmo=5.0):
        fut = cli.call_async(req)
        for _ in range(int(tmo / 0.01)):
            if fut.done(): break
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def setm(self, mode):
        if self._takeover.is_set():
            self.get_logger().warn(f'set_mode {mode} 已拒绝 | 飞手已接管')
            return False
        r = self._call(self.cli_mode, S.SetMode.Request(custom_mode=mode))
        sent = bool(r and r.mode_sent)
        if not sent:
            self.get_logger().info(f'set_mode {mode}: FAIL(发送)')
            return False
        for _ in range(20):
            time.sleep(0.1)
            if self.state is not None and self.state.mode == mode:
                self.get_logger().info(f'set_mode {mode}: 已确认切换')
                return True
        cur = self.state.mode if self.state else '?'
        self.get_logger().warn(f'set_mode {mode}: 已发送但飞控仍 mode={cur}')
        return False

    def arm(self, val=True):
        if self._takeover.is_set():
            self.get_logger().warn(f'arm({val}) 已拒绝 | 飞手已接管')
            return False
        r = self._call(self.cli_arm, S.CommandBool.Request(value=val))
        ok = bool(r and r.success)
        self.get_logger().info(f'arm({val}): {"OK" if ok else "FAIL"}')
        return ok

    # ---- Setpoint 与小步移动 ----
    def _mk_msg(self):
        m = M.PositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.coordinate_frame = M.PositionTarget.FRAME_LOCAL_NED
        return m

    def pub_pos(self, x, y, z):
        """发位置及固定航向目标；飞行途中持续将机头纠到 YAW_TARGET。"""
        if self._takeover.is_set():
            return
        m = self._mk_msg()
        mask = (M.PositionTarget.IGNORE_VX | M.PositionTarget.IGNORE_VY |
                M.PositionTarget.IGNORE_VZ | M.PositionTarget.IGNORE_AFX |
                M.PositionTarget.IGNORE_AFY | M.PositionTarget.IGNORE_AFZ |
                M.PositionTarget.IGNORE_YAW_RATE)   # 保留 ignore_yaw_rate
        m.yaw = YAW_TARGET
        m.type_mask = mask
        m.position.x = x; m.position.y = y; m.position.z = z
        self.pub.publish(m)
        self._last_target = (x, y, z)

    def pub_vel(self, vx, vy, vz):
        if self._takeover.is_set():
            return
        m = self._mk_msg()
        m.type_mask = (M.PositionTarget.IGNORE_PX | M.PositionTarget.IGNORE_PY |
                       M.PositionTarget.IGNORE_PZ | M.PositionTarget.IGNORE_AFX |
                       M.PositionTarget.IGNORE_AFY | M.PositionTarget.IGNORE_AFZ |
                       M.PositionTarget.IGNORE_YAW_RATE)
        m.yaw = YAW_TARGET
        m.velocity.x = vx; m.velocity.y = vy; m.velocity.z = vz
        self.pub.publish(m)

    def step_move(self, start, end, dur_s, desc, stop_on_disarm=False):
        """在三维空间内从 start 小步推进到 end；落地判停仅用于下降流程。"""
        sx, sy, sz = start
        ex, ey, ez = end
        dist = ((ex-sx)**2 + (ey-sy)**2 + (ez-sz)**2) ** 0.5
        n = max(1, int(round(dist / STEP_M))) if dist > 1e-6 else 1
        iv = dur_s / n
        self.get_logger().info(
            f'{desc} | ({sx:.2f},{sy:.2f},{sz:.2f}) -> '
            f'({ex:.2f},{ey:.2f},{ez:.2f}), {n} 步')
        for i in range(1, n + 1):
            self._check_abort()
            f = i / n
            tx = sx + (ex-sx)*f
            ty = sy + (ey-sy)*f
            tz = sz + (ez-sz)*f
            self.pub_pos(tx, ty, tz)
            time.sleep(iv)
            if stop_on_disarm and self.state is not None and not self.state.armed:
                self.get_logger().info(
                    f'{desc} | 飞控判定落地，提前结束 ({i}/{n} 步)')
                return

    def _hold(self, x, y, z, seconds, desc):
        """在固定位置持续发送 setpoint；用于建立 setpoint 流、悬停和到点保持。"""
        self.get_logger().info(
            f'{desc} | {seconds:.1f}s @ ({x:.2f},{y:.2f},{z:.2f})')
        t0 = time.time()
        while time.time() - t0 < seconds:
            self._check_abort()
            self.pub_pos(x, y, z)
            time.sleep(1.0 / RATE)

    # ---- 起飞前准备（按键 1/0 与自动模式共用） ----
    def request_takeoff(self):
        self.battery.report('TAKEOFF')
        self.get_logger().info(f'== TAKEOFF (AUTO.TAKEOFF @ {TAKEOFF_ALT}m) ==')
        self.setm('AUTO.TAKEOFF')
        self.get_logger().info('已请求起飞, 观察机体离地 (遥控可随时接管)')

    # ---- 夹爪动作（受 GRIPPER_AUTO 控制） ----
    def _gripper_close(self, label):
        if GRIPPER_AUTO:
            self.gripper.close_and_wait(label)
            return
        self.get_logger().info(
            f'夹爪手动模式 | 跳过自动夹紧，等待 {self.gripper.HOLD_S:.1f}s '
            f'供人工操作 ({label})')
        time.sleep(self.gripper.HOLD_S)

    def _gripper_open(self, label):
        if GRIPPER_AUTO:
            self.gripper.open_and_wait(label)
            return
        self.get_logger().info(
            f'夹爪手动模式 | 跳过自动松开，等待 {self.gripper.HOLD_S:.1f}s '
            f'供人工操作 ({label})')
        time.sleep(self.gripper.HOLD_S)

    def _prearm_steps(self, close_gripper):
        """夹爪动作(受 GRIPPER_AUTO 控制) -> OFFBOARD -> arm。"""
        self._check_abort()
        self.get_logger().info('== PREARM -> OFFBOARD -> arm ==')
        if close_gripper:
            self._gripper_close('夹紧(起飞前)')
        else:
            self._gripper_open('松开(起飞前)')
        self._check_abort()
        ok = self._arm_and_offboard()
        if not ok:
            self.get_logger().warn('PREARM: arm 未确认，后续步骤会再次尝试解锁')
        return ok

    def prepare_takeoff_with_gripper_closed(self):
        """按键 1: 自动夹爪模式下先夹紧(带货)；手动模式跳过夹爪 -> OFFBOARD -> arm。"""
        name = '按键1-夹紧解锁' if GRIPPER_AUTO else '按键1-解锁'
        if not self._claim_motion(name):
            return
        try:
            self._prearm_steps(close_gripper=True)
        except Exception as exc:
            self.get_logger().error(f'按键 1 未完成({exc}) | 请检查后人工接管')
        finally:
            self._release_motion(name)

    def prepare_takeoff_with_gripper_open(self):
        """按键 0: 自动夹爪模式下先松开；手动模式跳过夹爪 -> OFFBOARD -> arm。"""
        name = '按键0-松爪解锁' if GRIPPER_AUTO else '按键0-解锁'
        if not self._claim_motion(name):
            return
        try:
            self._prearm_steps(close_gripper=False)
        except Exception as exc:
            self.get_logger().error(f'按键 0 未完成({exc}) | 请检查后人工接管')
        finally:
            self._release_motion(name)

    def _arm_and_offboard(self):
        """OFFBOARD -> arm(按键 0/1 共用的收尾)；返回 arm 是否成功。"""
        self.battery.report('PREARM(OFFBOARD+arm)')
        if not self.setm('OFFBOARD'):
            self.get_logger().warn('OFFBOARD 切换失败 —— 继续 arm(飞控可能不支持 OFFBOARD)')
        time.sleep(0.5)
        self._check_abort()
        return self.arm(True)

    # ---- 送货/返程内部步骤（手动与自动共用） ----
    def _delivery_first_steps(self):
        """执行 1-6：解锁、爬升、右移并悬停；返回悬停点 (x, y, z)。"""
        x0, y0, z0 = self.pos if self.pos else (0.0, 0.0, TAKEOFF_ALT)
        armed = self._armed()
        self.get_logger().info(
            f'状态 | 解锁:{"是" if armed else "否"} | '
            f'模式:{self.state.mode if self.state else "?"} | '
            f'位置:({x0:.2f},{y0:.2f},{z0:.2f})')

        # 1) 解锁
        if not armed:
            self.get_logger().info('[1/6] 解锁')
            for _ in range(3):
                if self.arm(True):
                    break
                time.sleep(1.0)
            time.sleep(0.5)
        if not self._wait_armed(2.0):
            raise RuntimeError('解锁失败，拒绝继续爬升')

        # 2) 原地保持
        self._hold(x0, y0, z0, 2.0, '[2/6] 原地保持')

        # 3) 爬升
        climb_s = abs(R68_CLIMB_TARGET_Z_M - z0) / max(0.05, COMMON_CLIMB_MPS)
        self.step_move((x0, y0, z0), (x0, y0, R68_CLIMB_TARGET_Z_M), climb_s,
                       f'[3/6] 爬升至 {R68_CLIMB_TARGET_Z_M}m')
        # 4) 航点悬停
        self._hold(x0, y0, R68_CLIMB_TARGET_Z_M, COMMON_HOVER_S, '[4/6] 航点悬停')

        ya = y0 - R68_LONGITUDINAL_M   # 右移 = y 减小
        # 5) 右移
        self.step_move((x0, y0, R68_CLIMB_TARGET_Z_M), (x0, ya, R68_CLIMB_TARGET_Z_M),
                       max(4.0, abs(R68_LONGITUDINAL_M) / max(0.05, COMMON_MOVE_MPS)),
                       desc=f'[5/6] 右移 {R68_LONGITUDINAL_M}m')
        # 6) 悬停
        self._hold(x0, ya, R68_CLIMB_TARGET_Z_M, COMMON_HOVER_S, '[6/6] 航点悬停')
        self._check_abort()
        if not self._armed():
            raise RuntimeError('飞控未解锁，不能进入悬停确认')
        return (x0, ya, R68_CLIMB_TARGET_Z_M)

    def _delivery_landing_steps(self, target):
        """执行 7：从悬停点下降到卸货高度；夹爪按 GRIPPER_AUTO 动作。"""
        x, y, z = target
        if not self._armed():
            raise RuntimeError('飞控未解锁，拒绝执行下降')
        desc_s = abs(z - R68_DELIVERY_LAND_TARGET_Z_M) / max(0.05, COMMON_DESCEND_MPS)
        self.step_move((x, y, z), (x, y, R68_DELIVERY_LAND_TARGET_Z_M), desc_s,
                       f'[7/8] 下降至 {R68_DELIVERY_LAND_TARGET_Z_M}m',
                       stop_on_disarm=True)
        self._check_abort()
        self._gripper_open('[8/8] 松爪卸货')

    def _return_prearm_steps(self):
        """执行 0：夹爪动作(受 GRIPPER_AUTO 控制) -> OFFBOARD -> arm。"""
        self._check_abort()
        self.get_logger().info('== 按键 0 | 夹爪动作 -> OFFBOARD -> arm ==')
        self._gripper_open('松开(起飞前)')
        self._check_abort()
        if not self._arm_and_offboard():
            self.get_logger().warn('PREARM: arm 未确认，返程流程会再次尝试解锁')

    def _return_leg_steps(self):
        """执行 8：爬升、左移、下降；夹爪按 GRIPPER_AUTO 动作。"""
        self.get_logger().info(
            f'== 返程 | 爬升 {R68_RETURN_CLIMB_TARGET_Z_M}m、'
            f'左移 {R68_LONGITUDINAL_M}m、下降 ==')
        x0, y0, z0 = self.pos if self.pos else (0.0, 0.0, TAKEOFF_ALT)
        armed = self._armed()
        self.get_logger().info(
            f'状态 | 解锁:{"是" if armed else "否"} | '
            f'模式:{self.state.mode if self.state else "?"} | '
            f'位置:({x0:.2f},{y0:.2f},{z0:.2f})')

        # 1) 解锁；本流程不请求 AUTO.TAKEOFF
        if not armed:
            self.get_logger().info('[1/8] 解锁')
            for _ in range(3):
                if self.arm(True):
                    break
                time.sleep(1.0)
            time.sleep(0.5)
        if not self._wait_armed(2.0):
            raise RuntimeError('解锁失败，拒绝执行返程')

        # 2) 原地保持
        self._hold(x0, y0, z0, 2.0, '[2/8] 原地保持')

        # 3) 爬升
        climb_s = abs(R68_RETURN_CLIMB_TARGET_Z_M - z0) / max(0.05, COMMON_CLIMB_MPS)
        self.step_move((x0, y0, z0), (x0, y0, R68_RETURN_CLIMB_TARGET_Z_M), climb_s,
                       f'[3/8] 爬升至 {R68_RETURN_CLIMB_TARGET_Z_M}m')
        # 4) 航点悬停
        self._hold(x0, y0, R68_RETURN_CLIMB_TARGET_Z_M, COMMON_HOVER_S, '[4/8] 航点悬停')

        ya = y0 + R68_LONGITUDINAL_M   # 左移 = y 增大
        # 5) 左移
        self.step_move((x0, y0, R68_RETURN_CLIMB_TARGET_Z_M), (x0, ya, R68_RETURN_CLIMB_TARGET_Z_M),
                       max(4.0, abs(R68_LONGITUDINAL_M) / max(0.05, COMMON_MOVE_MPS)),
                       desc=f'[5/8] 左移 {R68_LONGITUDINAL_M}m')
        # 6) 航点悬停
        self._hold(x0, ya, R68_RETURN_CLIMB_TARGET_Z_M, COMMON_HOVER_S, '[6/8] 航点悬停')

        # 7) 下降
        desc_s = abs(R68_RETURN_CLIMB_TARGET_Z_M - R68_RETURN_LAND_TARGET_Z_M) / max(0.05, COMMON_DESCEND_MPS)
        self.step_move((x0, ya, R68_RETURN_CLIMB_TARGET_Z_M), (x0, ya, R68_RETURN_LAND_TARGET_Z_M), desc_s,
                       f'[7/8] 下降至 {R68_RETURN_LAND_TARGET_Z_M}m',
                       stop_on_disarm=True)
        # 8) 夹爪动作（自动/手动）
        self._check_abort()
        self._gripper_open('[8/8] 松爪卸货')
        self.get_logger().info('返程流程结束 | 已完成返程')

    # ---- 手动按键流程 ----
    def run_delivery_leg(self):
        """按键 6：爬升、右移并悬停；确认位置后按 7 下降（夹爪按配置）。"""
        name = '按键6-送货第一阶段'
        if not self._claim_motion(name):
            return
        try:
            with self._delivery_phase_lock:
                if self._delivery_phase not in ('idle', 'completed'):
                    self.get_logger().warn(
                        f'按键 6 暂不可用 | 送货阶段:{self._delivery_phase}')
                    return
                self._delivery_phase = 'first_running'
                self._delivery_hold_target = None

            self.get_logger().info(
                f'== 按键 6 | 第一阶段 | 爬升 {R68_CLIMB_TARGET_Z_M}m、'
                f'右移 {R68_LONGITUDINAL_M}m、悬停等待确认 ==')
            try:
                target = self._delivery_first_steps()
                with self._delivery_phase_lock:
                    self._delivery_hold_target = target
                    self._delivery_phase = 'awaiting_landing_confirmation'
                self.get_logger().info(
                    '按键 6 第一阶段完成 | 正在保持当前位置；'
                    '确认位置安全后按 7 下降')
            except Exception as exc:
                with self._delivery_phase_lock:
                    self._delivery_phase = 'failed'
                    self._delivery_hold_target = None
                self.get_logger().error(
                    f'按键 6 第一阶段未完成({exc}) | '
                    f'已禁止按键 7，请检查飞行器状态并人工接管')
        finally:
            self._release_motion(name)

    def run_delivery_landing(self):
        """按键 7：第一阶段完成且等待确认时，下降（夹爪按配置）。"""
        name = '按键7-送货降落'
        if not self._claim_motion(name):
            return
        try:
            with self._delivery_phase_lock:
                if self._delivery_phase != 'awaiting_landing_confirmation':
                    self.get_logger().warn(
                        f'按键 7 暂不可用 | 请先完成按键 6 第一阶段 '
                        f'(当前阶段:{self._delivery_phase})')
                    return
                self._delivery_phase = 'landing_running'
                target = self._delivery_hold_target
                if target is None:
                    self._delivery_phase = 'failed'
                    self.get_logger().error(
                        '按键 7 无下降目标 | 请检查状态并人工接管')
                    return

            self.get_logger().info('== 按键 7 | 第二阶段 | 下降 ==')
            completed = False
            try:
                self._delivery_landing_steps(target)
                completed = True
                self.get_logger().info(
                    '按键 7 第二阶段完成 | 落地；'
                    '返程请按 0 后按 8，或直接按 r 返航全自动')
            except Exception as exc:
                self.get_logger().error(
                    f'按键 7 第二阶段未完成({exc}) | '
                    f'请检查飞行器状态并人工接管')
            finally:
                with self._delivery_phase_lock:
                    self._delivery_phase = 'completed' if completed else 'failed'
                    self._delivery_hold_target = None
        finally:
            self._release_motion(name)

    def run_return_leg(self):
        """按键 8：爬升、左移、下降（夹爪按配置）。"""
        name = '按键8-返程'
        if not self._claim_motion(name):
            return
        try:
            self._return_leg_steps()
        except Exception as exc:
            self.get_logger().error(
                f'按键 8 未完成({exc}) | 请检查飞行器状态并人工接管')
        finally:
            self._release_motion(name)

    # ---- 自动模式（复用上面的分段步骤） ----
    def run_delivery_auto(self):
        """按键 d：送货阶段全自动 1-6-7。"""
        name = '送货阶段全自动'
        if not self._claim_motion(name):
            return
        try:
            self._begin_auto_guard()
            if not self._auto_preflight():
                return
            with self._delivery_phase_lock:
                if self._delivery_phase not in ('idle', 'completed'):
                    self.get_logger().warn(
                        f'送货阶段全自动暂不可用 | 当前阶段:{self._delivery_phase}')
                    return
                self._delivery_phase = 'first_running'
                self._delivery_hold_target = None

            self.get_logger().info(
                f'== 送货阶段全自动 | 1-6-7 | 爬升 {R68_CLIMB_TARGET_Z_M}m、'
                f'右移 {R68_LONGITUDINAL_M}m、自动下降 ==')
            completed = False
            try:
                self._prearm_steps(close_gripper=True)      # 1
                target = self._delivery_first_steps()        # 6
                with self._delivery_phase_lock:
                    self._delivery_phase = 'landing_running'
                self.get_logger().info(
                    '送货阶段全自动 | 已到悬停点，自动执行下降')
                self._delivery_landing_steps(target)         # 7
                completed = True
                self.get_logger().info(
                    '送货阶段全自动完成 | 返程可按 r 执行 0-8，或按 0 后按 8')
            except Exception as exc:
                self.get_logger().error(
                    f'送货阶段全自动未完成({exc}) | 请检查并人工接管')
            finally:
                with self._delivery_phase_lock:
                    self._delivery_phase = 'completed' if completed else 'failed'
                    self._delivery_hold_target = None
        finally:
            self._end_auto_guard()
            self._release_motion(name)

    def run_return_auto(self):
        """按键 r：返航阶段全自动 0-8。"""
        name = '返航阶段全自动'
        if not self._claim_motion(name):
            return
        try:
            self._begin_auto_guard()
            if not self._auto_preflight():
                return
            self.get_logger().info('== 返航阶段全自动 | 0-8 ==')
            try:
                self._return_prearm_steps()
                self._return_leg_steps()
                self.get_logger().info(
                    '返航阶段全自动完成 | 已返程降落')
            except Exception as exc:
                self.get_logger().error(
                    f'返航阶段全自动未完成({exc}) | 请检查并人工接管')
        finally:
            self._end_auto_guard()
            self._release_motion(name)

    def run_full_auto(self):
        """按键 9：全自动 1-6-7-0-8。"""
        name = '全自动'
        if not self._claim_motion(name):
            return
        try:
            self._begin_auto_guard()
            if not self._auto_preflight():
                return
            with self._delivery_phase_lock:
                if self._delivery_phase not in ('idle', 'completed'):
                    self.get_logger().warn(
                        f'全自动暂不可用 | 当前送货阶段:{self._delivery_phase}')
                    return
                self._delivery_phase = 'first_running'
                self._delivery_hold_target = None

            if GRIPPER_AUTO:
                stage_desc = ('夹紧解锁 -> 送货飞行 -> 下降松爪 -> '
                              '松爪解锁 -> 返程降落')
            else:
                stage_desc = ('解锁 -> 送货飞行 -> 下降 -> '
                              '返程降落（夹爪手动）')
            self.get_logger().info(
                f'== 全自动 | 1-6-7-0-8 | {stage_desc} ==')
            delivery_done = False
            try:
                self._prearm_steps(close_gripper=True)      # 1
                target = self._delivery_first_steps()        # 6
                with self._delivery_phase_lock:
                    self._delivery_phase = 'landing_running'
                self._delivery_landing_steps(target)         # 7
                delivery_done = True
                with self._delivery_phase_lock:
                    self._delivery_phase = 'completed'
                    self._delivery_hold_target = None
                self.get_logger().info(
                    '全自动 | 送货阶段完成，转入返航阶段 0-8')
                self._return_prearm_steps()                  # 0
                self._return_leg_steps()                     # 8
                self.get_logger().info(
                    '全自动完成 | 已完成送货与返航降落')
            except Exception as exc:
                with self._delivery_phase_lock:
                    if not delivery_done:
                        self._delivery_phase = 'failed'
                    self._delivery_hold_target = None
                self.get_logger().error(
                    f'全自动未完成({exc}) | 请立即检查飞行器并人工接管')
        finally:
            self._end_auto_guard()
            self._release_motion(name)

    def loop(self):
        self.get_logger().info('--- 送货/返程按键飞行控制 ---')
        if GRIPPER_AUTO:
            self.get_logger().info('  1 夹紧并解锁 | 0 松爪并解锁')
            gripper_help = '夹爪自动：o 松开 | c 夹紧 | f 全关'
            landing_note = '并松爪'
        else:
            self.get_logger().info('  1 解锁（夹爪手动） | 0 解锁（夹爪手动）')
            gripper_help = '夹爪手动：脚本不自动夹紧/松开；o/c/f 可手动控制'
            landing_note = '（夹爪手动）'
        self.get_logger().info(
            f'  6 第一阶段（右移 {R68_LONGITUDINAL_M}m） | '
            f'7 确认后下降{landing_note} | 8 返程（左移 {R68_LONGITUDINAL_M}m）')
        self.get_logger().info(
            '  9 全自动 1-6-7-0-8 | d 送货全自动 1-6-7 | r 返航全自动 0-8')
        self.get_logger().info(
            f'  a 中止当前动作/飞手接管 | {gripper_help} | q 退出')
        self.get_logger().info(
            f'  夹爪控制：{"自动" if GRIPPER_AUTO else "手动"} '
            f'(GRIPPER_AUTO={GRIPPER_AUTO})')
        self.get_logger().info(
            '  自动模式中飞控切出 OFFBOARD = 飞手接管，脚本自动退出')

        actions = {
            '1': self.prepare_takeoff_with_gripper_closed,
            '0': self.prepare_takeoff_with_gripper_open,
            '6': self.run_delivery_leg,
            '7': self.run_delivery_landing,
            '8': self.run_return_leg,
            '9': self.run_full_auto,
            'd': self.run_delivery_auto,
            'r': self.run_return_auto,
            'o': self.gripper.set_open,
            'c': self.gripper.set_close,
            'f': self.gripper.set_off,
        }
        show_status = sys.stdout.isatty()
        status_displayed = False
        next_status_update = 0.0
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self._takeover.is_set():
                    self.get_logger().warn('飞手已接管 | 脚本退出')
                    break
                if select.select([sys.stdin], [], [], 0)[0]:
                    ch = sys.stdin.read(1).strip().lower()
                    if ch == 'a':
                        self._set_abort()
                    else:
                        action = actions.get(ch)
                        with self._motion_lock:
                            motion = self._motion
                        with self._delivery_phase_lock:
                            phase = self._delivery_phase
                        if action is not None:
                            if motion is not None:
                                self.get_logger().warn(
                                    f'动作执行中({motion}) | 暂不接受按键 {ch}，按 a 中止')
                            elif (phase == 'awaiting_landing_confirmation'
                                  and ch != '7'):
                                self.get_logger().warn(
                                    '送货悬停中 | 确认位置安全后按 7 下降')
                            else:
                                threading.Thread(
                                    target=action, daemon=True).start()
                        elif ch == 'q':
                            if motion is not None or phase in (
                                    'first_running',
                                    'awaiting_landing_confirmation',
                                    'landing_running'):
                                self.get_logger().warn(
                                    '流程未结束 | 请先按 a 中止并人工接管，再退出')
                            else:
                                self.get_logger().info('退出')
                                break

                with self._delivery_phase_lock:
                    phase = self._delivery_phase
                    hold_target = self._delivery_hold_target
                if phase == 'awaiting_landing_confirmation' and hold_target is not None:
                    self.pub_pos(*hold_target)

                now = time.monotonic()
                if show_status and now >= next_status_update:
                    state = self.state
                    connected = bool(state and getattr(state, 'connected', False))
                    battery = self.battery.format_status()
                    if connected:
                        armed = '是' if state.armed else '否'
                        mode = state.mode
                    else:
                        armed = mode = '--'
                    pos = self.pos
                    target = self._last_target
                    pos_s = f'({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})' if pos else '(?,?,?)'
                    tgt_s = (f'({target[0]:.2f},{target[1]:.2f},{target[2]:.2f})'
                             if target else '(?,?,?)')
                    status = (f'状态 | 连接:{"已连接" if connected else "未连接"} '
                              f'| 解锁:{armed} | 模式:{mode} | 电池:{battery} '
                              f'| 位置:{pos_s} -> {tgt_s}')
                    sys.stdout.write(f'\r\033[2K{status}')
                    sys.stdout.flush()
                    status_displayed = True
                    next_status_update = now + 1.0
        finally:
            if status_displayed:
                sys.stdout.write('\r\033[2K\n')
                sys.stdout.flush()


def main():
    rclpy.init()
    n = FC()
    try:
        n.loop()
    except KeyboardInterrupt:
        pass
    finally:
        n.gripper.stop()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
