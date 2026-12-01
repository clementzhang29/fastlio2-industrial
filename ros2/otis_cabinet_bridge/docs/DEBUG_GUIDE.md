# OTIS 接驳柜联调与故障排查

## 1. 推荐联调顺序

1. 在 `mock` 模式确认 WebUI、ROS 2 服务和 Modbus 协议全部联通。
2. 连接真实局域网，只验证 IP、端口和 FC03 读取。
3. 在无桨、急停可用的环境测试 `40001`、`40002` 写入。
4. 最后才与任务管理器、夹爪或飞行流程联调。

不要在网络和寄存器定义未确认时直接进行完整飞行。

## 2. 模拟模式

```bash
cd ~/otis_ros2_cabinet_bridge
bash scripts/start_mock.sh
```

预期节点：

```bash
ros2 node list
```

```text
/otis_mock_cabinet
/otis_cabinet_bridge
/otis_cabinet_web
```

预期端口：

```bash
ss -lntp | grep -E ':1502|:8080'
```

浏览器打开：

```text
http://<主机IP>:8080
```

## 3. 不启动 ROS 2 的纯 Modbus 检查

终端 A：

```bash
cd ~/otis_ros2_cabinet_bridge
python3 tools/mock_cabinet.py
```

终端 B：

```bash
python3 tools/modbus_cli.py --host 127.0.0.1 --port 1502 read
python3 tools/modbus_cli.py --host 127.0.0.1 --port 1502 write 40001 1
sleep 1
python3 tools/modbus_cli.py --host 127.0.0.1 --port 1502 read
```

`tools/mock_cabinet.py` 只提供 Modbus TCP，不再占用 WebUI 的 `8080` 端口。

## 4. ROS 2 状态检查

```bash
source /opt/ros/humble/setup.bash
source ~/otis_ros2_ws/install/setup.bash

ros2 topic hz /otis/cabinet/status_json
ros2 topic echo /otis/cabinet/connected
ros2 topic echo /otis/cabinet/fault_code
ros2 service list | grep /otis/cabinet
```

默认轮询是 5 Hz。模拟模式下调用：

```bash
ros2 service call /otis/cabinet/prepare_landing std_srvs/srv/Trigger "{}"
```

约 0.8 秒后应看到 `40003=1`。

## 5. 真实柜网络检查

```bash
ip -4 addr
ip route
ping -c 3 192.0.2.10
nc -vz 192.0.2.10 502
```

如果主机网卡采用固定地址，可按现场网段设置。例如接驳柜是 `192.0.2.10/24`：

```bash
nmcli connection show
sudo nmcli connection modify "有线连接 1" \
  ipv4.method manual ipv4.addresses 192.0.2.50/24 \
  ipv4.gateway "" ipv4.dns ""
sudo nmcli connection up "有线连接 1"
```

不要把主机地址设置成与接驳柜相同的 `192.0.2.10`。

## 6. 常见问题

### Web 页面打不开

```bash
curl -v http://127.0.0.1:8080/api/health
ss -lntp | grep :8080
hostname -I
```

公开工程的 WebUI 默认监听回环地址，本机打开即可联调。上例的 `192.0.2.0/24` 是文档地址，真实联调需改为实际柜体与主机网段。

### 页面显示“等待第一帧数据”

```bash
ros2 topic echo /otis/cabinet/status_json --once
ros2 topic echo /otis/cabinet/connected --once
journalctl -u otis-cabinet.service -n 100 --no-pager
```

重点检查 bridge 目标 IP、端口、Unit ID 和模拟柜是否启动。

### `Connection refused`

目标主机可达，但目标端口没有服务监听。模拟模式检查 `1502`，真实柜检查 `502`。

### `No route to host` 或超时

通常是 IP/掩码、Wi-Fi 隔离、网线或路由配置问题。先解决 `ping` 和 `ip route`，再调 ROS 2。

### Modbus 异常码

| 异常码 | 含义 | 常见原因 |
|---:|---|---|
| `0x01` | Illegal Function | 功能码不支持，或尝试写只读寄存器 |
| `0x02` | Illegal Data Address | offset 或读取范围不正确 |
| `0x03` | Illegal Data Value | `40001/40002` 写入了非 0/1 值 |
| `0x0B` | Gateway Target Failed | Unit ID 不匹配 |

## 7. 真柜写入安全检查表

- 已与柜体方确认 `40001~40014` 最新寄存器表。
- 已确认 IP、端口、Unit ID 和字节序。
- 已确认接驳柜动作区域无人、无杂物。
- 无人机已拆桨或处于不会意外起飞的安全状态。
- 急停和人工断电手段可用。
- 先读后写，只写 `40001/40002`。
