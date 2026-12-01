# OTIS 无人机 ROS 2 ↔ 接驳柜接口说明

依据：`接驳柜 Modbus TCP 通信协议接口文档 JBG-MODBUS-V2.0`。

## 1. 角色与网络

- 接驳柜：Modbus TCP Server/Slave。
- 无人机 ROS 2 主站：Modbus TCP Client/Master 1。
- 实柜默认目标（文档示例）：`192.0.2.10:502`，最终以现场竣工配置为准。
- Unit ID：`1`。
- 字节序：Big-Endian。
- 允许功能码：`03`（读保持寄存器）、`06`（写单寄存器）。
- 无人机侧仅写 `40001`、`40002`；其它业务寄存器只读。

## 2. 寄存器映射

| 地址 | Offset | 名称 | 无人机操作 |
|---|---:|---|---|
| 40001 | 0x0000 | 无人机降落准备请求 | 写 0/1，上升沿触发 |
| 40002 | 0x0001 | 无人机卸货完成通知 | 写 0/1，上升沿触发 |
| 40003 | 0x0002 | 接驳柜降落就绪 | 读 |
| 40004 | 0x0003 | 接驳柜电梯备货请求 | 读 |
| 40005 | 0x0004 | 电梯允许放货 | 读 |
| 40006 | 0x0005 | 接驳柜放货完成 | 读 |
| 40007 | 0x0006 | 电梯运输完成全局复位 | 读 |
| 40008 | 0x0007 | 接驳柜全局复位完成 | 读 |
| 40009 | 0x0008 | 接驳柜安全待机 | 读 |
| 40010 | 0x0009 | 接驳柜故障码 | 读 |
| 40011 | 0x000A | 任务号 | 读 |
| 40012 | 0x000B | 电梯故障 | 读 |
| 40013 | 0x000C | 接驳柜接受电梯故障 ACK | 读 |
| 40014 | 0x000D | 接驳柜接受指令状态 | 读 |

## 3. ROS 2 API

### Topics

- `/otis/cabinet/status_json` (`std_msgs/String`)：完整 40001..40014 JSON 状态。
- `/otis/cabinet/connected` (`std_msgs/Bool`)：TCP/Modbus 最近一次轮询是否成功。
- `/otis/cabinet/landing_ready` (`std_msgs/Bool`)：40003 == 1。
- `/otis/cabinet/elevator_request` (`std_msgs/Bool`)：40004 == 1。
- `/otis/cabinet/fault_code` (`std_msgs/UInt16`)：40010。
- `/otis/cabinet/last_command_ack` (`std_msgs/UInt16`)：40014。

### Services

- `/otis/cabinet/prepare_landing` (`std_srvs/srv/Trigger`)
  - 写 40001=1。
  - 飞控/任务管理器应等待 `/otis/cabinet/landing_ready=true` 后再进入降落阶段。
- `/otis/cabinet/notify_unload_complete` (`std_srvs/srv/Trigger`)
  - 无人机确认物品已释放后写 40002=1。
- `/otis/cabinet/clear_uav_controls` (`std_srvs/srv/Trigger`)
  - 写 40001=0、40002=0；用于局部复位/退出流程。
- `/otis/cabinet/reconnect` (`std_srvs/srv/Trigger`)
  - 关闭旧 socket 并主动重连。

## 4. 建议的无人机业务状态机

本 bridge 只处理接驳柜协议，不直接控制飞控。

1. 任务管理器确认无人机已到接驳柜任务区域前，调用 `prepare_landing`。
2. 连续确认 `landing_ready=true` 后，任务管理器允许飞控进入最终降落/对中流程。
3. 无人机降落、夹爪释放货物、确认释放完成。
4. 调用 `notify_unload_complete`。
5. 无人机起飞离场；之后接驳柜与电梯继续自己的流程。
6. 下一任务前按现场总控流程确认系统回到待机；必要时执行 `clear_uav_controls`。

协议文档要求状态确认做两次防抖读取，间隔 >=200 ms。当前 bridge 以 5 Hz 默认轮询；上层任务管理器如果要严格按文档判定“有效状态”，应要求连续两个样本均为 1。

## 5. 当前文档需现场确认的两处语义

1. 文档“通用读权限”段落写成可读 `40001~40007、40010~40014`，但完整寄存器表又定义了 40008、40009 为双主站只读状态。本实现按完整连续映射读取 `40001~40014`。如果实柜对 40008/40009 做了不同限制，需要据实柜修改读取范围。
2. 文档一处称“全部寄存器为 0 才允许新任务”，另一处又把 40009=1 定义为安全待机状态；本 bridge 不把 40009 作为发起指令的硬门槛，避免替现场协议做未确认解释。请柜体方确认 40009 的清零时机与新任务前置条件。

## 6. 异常处理

- TCP 断开：bridge 自动关闭 socket，下一次轮询自动重连。
- 请求超时：默认 2 秒；bridge 报 disconnected。
- Modbus 异常：保留异常码并在 ROS 日志输出。
- 40010 非 0：只发布故障码，不自行决定飞行应急动作；飞控/任务管理器应按现场安全策略进入悬停、返航或人工接管。

## 7. WebUI 与 HTTP API

`web_gateway` 订阅 ROS 2 状态并调用上述 ROS 2 服务，不直接访问 Modbus TCP。默认监听 `0.0.0.0:8080`。

| 方法 | 路径 | 对应 ROS 2 操作 |
|---|---|---|
| GET | `/api/health` | Web 服务健康状态 |
| GET | `/api/status` | 缓存的 `/otis/cabinet/status_json` 与寄存器元数据 |
| POST | `/api/commands/prepare-landing` | `/otis/cabinet/prepare_landing` |
| POST | `/api/commands/unload-complete` | `/otis/cabinet/notify_unload_complete` |
| POST | `/api/commands/clear-controls` | `/otis/cabinet/clear_uav_controls` |
| POST | `/api/commands/reconnect` | `/otis/cabinet/reconnect` |
| POST | `/api/simulator/register` | 发布模拟寄存器注入消息 |
| POST | `/api/simulator/reset` | `/otis/simulator/reset` |

业务命令的请求体是空 JSON 对象：

```json
{}
```

模拟寄存器注入请求：

```json
{"address":40010,"value":1}
```

HTTP 请求必须使用 `Content-Type: application/json`。请求体最大 16 KiB；真实柜模式固定拒绝两个 `/api/simulator/*` 接口。Web 命令采用串行保护，同一时刻只执行一条操作。

## 8. 模拟柜 ROS 2 接口

仅 `mode:=mock` 时存在：

- `/otis/simulator/set_register_json` (`std_msgs/String`)：模拟状态注入，消息必须且只能包含 `address`、`value`。
- `/otis/simulator/events_json` (`std_msgs/String`)：模拟柜最近事件列表。
- `/otis/simulator/reset` (`std_srvs/srv/Trigger`)：取消待执行响应并清零全部 14 个寄存器。

模拟 Modbus Server 监听 `127.0.0.1:1502`。通过 Modbus FC06 仍只允许写 `40001/40002`；只有模拟管理接口可修改其余寄存器，用于模拟 PLC 侧状态。
