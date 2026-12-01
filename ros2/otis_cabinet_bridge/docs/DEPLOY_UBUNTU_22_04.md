# Ubuntu 22.04 + ROS 2 Humble 部署

## 1. 环境要求

- Ubuntu 22.04，ARM64 或 x86_64。
- ROS 2 Humble。
- 接驳柜与主机处于同一可信局域网。
- 真实柜默认 `192.0.2.10:502`，以现场参数为准。

本工程不使用相机、CUDA、MAVLink 或飞控接口。

## 2. 安装依赖

执行以下脚本。它会配置 ROS 2 官方签名密钥与 `signed-by` 软件源，然后安装 Humble：

```bash
cd ~/otis_ros2_cabinet_bridge
bash scripts/install_humble_dependencies.sh
```

如果网络无法访问 GitHub 或 `packages.ros.org`，脚本会明确失败；先解决 DNS、代理或镜像源问题，不要使用 `trusted=yes` 绕过签名检查。

## 3. 构建

```bash
cd ~/otis_ros2_cabinet_bridge
bash scripts/build.sh
```

脚本默认使用 `~/otis_ros2_ws`。需要更换工作空间时：

```bash
export OTIS_WS=~/my_ros2_ws
bash scripts/build.sh
```

## 4. 先运行模拟模式

```bash
bash scripts/start_mock.sh
```

查看本机地址：

```bash
hostname -I
```

同一局域网浏览器打开：

```text
http://<主机IP>:8080
```

模拟模式会启动：

- 模拟柜 Modbus TCP：`127.0.0.1:1502`；
- ROS 2 bridge；
- WebUI：`0.0.0.0:8080`。

## 5. 连接真实柜

先确认网络，不要立即执行写操作：

```bash
ip -4 addr
ping -c 3 192.0.2.10
nc -vz 192.0.2.10 502
```

启动真实模式：

```bash
CABINET_IP=192.0.2.10 CABINET_PORT=502 bash scripts/start_real.sh
```

真实模式不会启动模拟柜，也会拒绝 Web API 的模拟寄存器写入。

## 6. ROS 2 验收命令

```bash
source /opt/ros/humble/setup.bash
source ~/otis_ros2_ws/install/setup.bash

ros2 node list
ros2 topic echo /otis/cabinet/status_json
ros2 topic echo /otis/cabinet/connected
ros2 service list | grep /otis/cabinet
ros2 service call /otis/cabinet/reconnect std_srvs/srv/Trigger "{}"
```

准备降落和卸货完成会写真实柜，只有在无桨或受控联调条件下执行：

```bash
ros2 service call /otis/cabinet/prepare_landing std_srvs/srv/Trigger "{}"
ros2 service call /otis/cabinet/notify_unload_complete std_srvs/srv/Trigger "{}"
```

## 7. 模拟台的用户服务

如需开机启动模拟台，检查 `deploy/otis-cabinet.service` 的工作目录和端口后，按用户服务安装。

```bash
mkdir -p ~/.config/systemd/user
cp deploy/otis-cabinet.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now otis-cabinet.service
journalctl --user -u otis-cabinet.service -f
```

## 8. 防火墙与安全

WebUI 默认绑定本机回环地址，适用于本地测试。接真实柜体时，使用现场提供的地址与协议，文档中的 `192.0.2.10` 用于举例。
