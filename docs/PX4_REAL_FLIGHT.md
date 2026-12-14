# PX4 实机机载控制链

实机默认使用 **USB-C + MAVLink**。将飞控的 USB-C 接到 Orin 的 USB Host 接口；
网页网关、机载执行器和独立 watchdog 继续使用已有接口：

```text
浏览器 ↔ 网页网关（ROS 域 84）
                  │ /ual_sim/control/request
                  ▼
           onboard（Orin，域 84/83）
                  │ pymavlink / USB CDC 串口
                  ▼
                 PX4
           watchdog（Orin，域 83）
```

MAVLink 后端不依赖 `px4_msgs` 或 MicroXRCEAgent，不发布 `/fmu/*`。
原 DDS 后端和仿真仍可显式使用；实机默认后端改动不影响 ROS 控制请求、机载应急服务或规划算法。

## 安装与连接

```bash
cd ~/DDD/UAL-live-workspace
./src/PX4_Control/tools/setup_px4_flight.sh
ls -l /dev/serial/by-id/
./scripts/px4_flight.sh start --read-only
./scripts/px4_flight.sh status
```

安装脚本默认准备 ROS 2 Jazzy、系统 aiohttp 和 `sim/venv/` 中固定版本的 pymavlink/pyserial，
不安装 Gazebo 或 PX4 SITL。`sim/` 在此也存放原生机载依赖、进程记录及日志，仍由 Git 忽略。
用户须属于 `dialout`；新加入后重新连接 SSH。串口由一个 onboard 进程独占。

当前飞控设备是 `/dev/serial/by-id/usb-Auterion_PX4_FMU_v6C.x_0-if00`，对应 `/dev/ttyACM0`。
默认优先选择唯一的 PX4 by-id 路径，避免重新插拔后 ttyACM 编号变化。也可显式指定：

```bash
./scripts/px4_flight.sh start --read-only \
  --device /dev/serial/by-id/usb-Auterion_PX4_FMU_v6C.x_0-if00
```

USB CDC 不走 TELEM 排针，不需要三根 UART 线；默认保留串口 API 的 `--baud 921600`，
USB 的实际传输速率不由该值决定。飞控 USB 默认是 MAVLink，不需要启用 `UXRCE_DDS_CFG`。
不要把该 USB 串口交给 DDS Agent，也不要同时让 QGC 或其他程序打开同一串口。
官方说明：[PX4 串口配置](https://docs.px4.io/main/en/peripherals/serial_configuration)。

`--read-only` 允许伴随机心跳和遥测频率请求，禁止模式切换、解锁、位置设定点及降落指令。
网页可以查看状态，飞行操作会被机载端拒绝。切到正常控制模式需要显式停止并重新启动：

```bash
./scripts/px4_flight.sh stop
./scripts/px4_flight.sh start
```

普通 `start` 也不会自动解锁或起飞，仍由既有控制器处理明确的网页请求。
默认手动启动，没有注册开机服务。

## 遥测、控制与应急

- `HEARTBEAT`：PX4 身份、解锁状态和飞行模式；只绑定首次识别的 PX4 autopilot。
- `LOCAL_POSITION_NED`、`ATTITUDE`、`ESTIMATOR_STATUS`：米制 NED 位置、航向和定位有效性。
- `ODOMETRY`：监测定位 reset_counter；没有新鲜数据时不允许位置控制。
- `EXTENDED_SYS_STATE`、`SYS_STATUS`：着陆状态及 PX4 PREARM_CHECK 健康标志。
- `BATTERY_STATUS`、`ATTITUDE_TARGET`：电池、电流、累计耗电和归一化推力指令；
  未提供或过期的值保持未知，不用电机 PWM 冒充推力。
- `COMMAND_LONG` / `COMMAND_ACK`：沿用现有模式切换、解锁和降落状态机；
  `SET_POSITION_TARGET_LOCAL_NED` 以 20 Hz 发送位置与 yaw，忽略速度、加速度和 yaw-rate。

`status` 会区分 USB 心跳已连接（`bridge.link_connected`）与位置控制所需遥测全部有效
（`connected`）。无 GPS/VINS 时可以收到心跳和电池，但位置控制仍不可用；不能把位置消息
里有限的数字直接当成有效定位。网页能显示连接状态和只读状态，移动按钮保持禁用。

USB 断开后立即使定位失效，自动重试打开原 by-id 路径。重连或检测到定位重置时，旧起飞
原点作废。MAVLink ODOMETRY 只有重置计数、没有 DDS 的重置位移，因此不会猜测如何平移旧
原点；在已建立起飞原点且已解锁的情况下，复用现有应急降落动作，停止旧位置设定点。
USB 完全中断时无法向飞控发送降落命令，最终仍需 PX4 自身的 Offboard 失联处置。

机载 `watchdog` 继续独立监测网页发布进程，复用本次起飞点上方返航悬停动作。
手机浏览器断开只释放页面控制权；机载应急不由手机或网页直接发布。

## 定点遥控

网页只保留原有位置控制：起飞并悬停、按住方向键移动（松开悬停）、指定目标坐标、悬停与降落。
指令由机载 Controller 转换为 NED 位置和 yaw 设定点，通过 Offboard 执行；
需要有效且实时的水平/垂直定位、姿态及飞控起飞前检查。USB 心跳已连接不代表可以定点飞行。
独立 watchdog 在地面发布进程失联时请求返回本次起飞点上方并悬停；恢复连接后须明确接管。

## 地面网页

```bash
UAL_CONTROL_DISCOVERY_RANGE=SUBNET ./scripts/px4_web.sh start
```

网页可在地面电脑或 Orin 上运行。浏览器访问运行网关设备的 `http://设备IP:8765`。
两端的控制域（默认 84）、命名空间（默认 `ual_sim`）须一致；域 83 保留在飞机本机。
MAVLink 不使用 PX4 DDS 命名空间，`UAL_NAMESPACE` 此时只影响 ROS 控制/应急话题。

## 可选：保留 UART + DDS 后端

只有使用 TELEM UART、并准备启用 PX4 uXRCE-DDS 时才选择这一分支：

```bash
./src/PX4_Control/tools/setup_px4_flight.sh --transport dds
./scripts/px4_flight.sh start --transport dds --device /dev/ttyTHS1 --baud 921600
# 无飞控进程自检：
./scripts/px4_flight.sh start --udp
```

此后端仍使用与 PX4 固件匹配的 `px4_msgs`（当前固定 release/1.17）和 DDS Agent。

### 没有 USB 转串口时：直接接 Orin 40-pin UART

Orin NX 的 40-pin 排针本身有一路 3.3V TTL UART，不需要 USB-TTL：

| Orin 40-pin | 功能 | 接到飞控 TELEM |
|---|---|---|
| Pin 8 | UART1 TX | TELEM RX（飞控收） |
| Pin 10 | UART1 RX | TELEM TX（飞控发） |
| Pin 6（或 9/14/20/25/30/34/39） | GND | TELEM GND |

常见 Pixhawk 6-pin TELEM 定义是：1=VCC(5V)、2=TX、3=RX、4=CTS、5=RTS、6=GND；
以飞控实际丝印/引脚图为准。只接 TX、RX、GND 三根，**不要接 VCC/5V**，
飞控和 Orin 分别供电时务必共地。

如果 TELEM 线是 JST-GH 1.25mm 6-pin，需要一根 JST-GH 转 2.54mm 杜邦的转接线，
或 JST-GH pigtail + 杜邦线；不要直接硬插 40-pin 排针。

先在 Orin 上确认 UART 可用：

```bash
stty -F /dev/ttyTHS1 921600
systemctl is-active serial-getty@ttyTHS1   # 应为 inactive
```

然后设置 QGC 参数并启动：

```text
UXRCE_DDS_CFG    = 101       # TELEM1；按实际接的口选 101/102/103/104
UXRCE_DDS_DOM_ID = 83
UXRCE_DDS_NS_IDX = -1        # 空命名空间
```

```bash
UAL_NAMESPACE= ./scripts/px4_flight.sh start --transport dds --device /dev/ttyTHS1 --baud 921600
./scripts/px4_flight.sh status
```

若接的是 USB 转串口，则把 `--device` 换成 `/dev/ttyUSB0`。
如果确认接线和波特率都正确但数据异常，JetPack 6.2.2 有已知 UART DMA 问题，
可先用 USB-TTL 交叉验证，或查 NVIDIA 论坛的 DMA/设备树修复。


### 命名空间

仓库默认命名空间是 `ual_sim`，因此 PX4 应以 `-n ual_sim` 启动 uXRCE-DDS 客户端。
`UXRCE_DDS_CFG` 的自动启动不带命名空间，需要在 QGC 的 MAVLink Console 或飞控启动脚本里
显式启动，例如：

```bash
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS0 -b 921600 -n ual_sim
```

`/dev/ttyS0` 只是示例，按飞控实际 TELEM 设备修改。希望掉电保持时，把同样的命令放进
飞控 SD 卡的启动脚本；不同飞控/固件的扩展方式不同，先确认再改。

如果 PX4 使用默认命名空间（不带 `-n`），则把机载与地面所有进程的命名空间显式设为空：

```bash
export UAL_NAMESPACE=
```

脚本会保留显式空值；当前代码会使用 PX4 默认的 `/fmu/...` 和 `/control/...`，不会产生双斜杠。

## 验证与待完成项

2026-12-09 已在 Orin NX 上验证 USB MAVLink 后端：固定 by-id 设备、真实 PX4 心跳、
本地位置、姿态、估计器、ODOMETRY 重置计数、着陆状态和电池等消息可接收。
只读模式没有发送飞行命令或位置设定点。协议、进程管理、网页、控制器与应急回归测试见
`sim/logs/usb-mavlink-tests.log`；现场检查记录见 `sim/runtime/usb-mavlink-validation.json`。

当前尚未验收真实飞行、Offboard 切换/解锁、USB 拔插和空中应急。
相机/雷达/VINS 标定、向 PX4 注入 VINS 里程计、EGO 轨迹执行闭环仍为独立待办。
