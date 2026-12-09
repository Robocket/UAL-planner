# PX4 实机机载控制链

网页控制台在**地面**运行；实机飞行还需要**机载电脑**上的 DDS Agent、`watchdog` 和
`onboard`。三条链路都在同一个工作区里，但生命周期独立：

```text
浏览器 ↔ 网页网关（地面，ROS 域 84）
             │  /ual_sim/control/request
             ▼
        onboard（机载，域 84/83）
             │  /ual_sim/fmu/in/*
             ▼
        MicroXRCEAgent ↔ PX4（域 83）↔ 飞机
             ▲
        watchdog（机载，域 83）
```

本页只覆盖机载控制链。PX4 固件、QGC 校准、遥控器和失效保护仍需按飞控厂商流程完成。

## 1. 前提

- **PX4 版本与 px4_msgs 匹配**。实机控制链默认 `px4_msgs` release/1.17，对应 PX4 v1.17.x；
  本次连接的 Auterion PX4 FMU v6C.x 报告固件 1.17.0。飞控固件其他版本时，用
  `PX4_MSGS_REF` / `PX4_MSGS_COMMIT` 覆盖 [setup_px4_flight.sh](../scripts/setup_px4_flight.sh) 的默认提交。
- **飞控串口接到机载电脑**。典型是 PX4 的 TELEM 口接 Orin 的 UART/USB 转串口；
  需要知道设备节点（如 `/dev/ttyUSB0`）和波特率（如 921600）。
  Orin NX 的 40-pin UART 常见节点是 `/dev/ttyTHS1` / `/dev/ttyTHS2`，USB 转串口通常是
  `/dev/ttyUSB0`。接 UART 时要确认 pinmux 已启用、该口没有同时用作调试控制台；
  不确定时先用 USB 转串口并在启动时显式传 `--device`。当前仓库不会自动修改 UART 配置。
  当前用户还必须在 `dialout` 组；`setup_px4_flight.sh` 会尝试加入，加入后需重新登录或重连 SSH。

> **USB-C 不能作为 uXRCE-DDS 端口。** PX4 把 USB-C 固定为 MAVLink（QGC）口，
> `UXRCE_DDS_CFG` 的可选值只有 TELEM 1–4、GPS 1–3、RC、Wifi、EXT2 和 Ethernet，
> 没有 USB。保留 USB-C 给 QGC，另用 TELEM 口 + USB 转串口（或 Orin UART）跑 DDS。

- **PX4 uXRCE-DDS 客户端启用**。PX4 的 `UXRCE_DDS_CFG` 指向该 TELEM 口后，
  上电会自动启动 `uxrce_dds_client`；把 `UXRCE_DDS_DOM_ID` 设为机载域 83，
  否则 PX4 默认域 0，机载端看不到 `/fmu/...` 话题。
- **QGC 已完成**传感器校准、遥控器/失效保护、电池和 preflight 检查。
  网页只做飞行控制，不做固件刷写、校准或参数配置。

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
UAL_NAMESPACE= ./scripts/px4_flight.sh start --device /dev/ttyTHS1 --baud 921600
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

## 2. 安装

在机载电脑（Orin）执行一次：

```bash
cd ~/DDD/UAL-live-workspace
./scripts/setup_px4_flight.sh
```

脚本会：

- 在缺少 ROS 2 Jazzy 时调用 [install_jazzy.sh](../scripts/install_jazzy.sh)；
- 安装 DDS Agent 编译依赖；
- 克隆并编译 `px4_msgs` release/1.17（可用 `PX4_MSGS_REF` / `PX4_MSGS_COMMIT` 覆盖）；
- 编译并安装 `Micro-XRCE-DDS-Agent` v2.4.3 到 `sim/install/agent/`。

不会安装 PX4 SITL、Gazebo 或 RViz 桌面，也不会打开串口或启动飞控。

## 3. 启动机载链

```bash
# 自动选择唯一的 /dev/serial/by-id 设备
./scripts/px4_flight.sh start --baud 921600

# 设备不唯一时显式指定
./scripts/px4_flight.sh start --device /dev/serial/by-id/usb-... --baud 921600

./scripts/px4_flight.sh status
./scripts/px4_flight.sh stop
```

`status` 在机载域 83 上检查：

- `agent`、`watchdog`、`onboard` 是否还活着；
- `/ual_sim/safety/status` 的 `connected`、`armed`、`ready`；
- `/ual_sim/fmu/out/vehicle_local_position` 与 `vehicle_status` 的发布者数量。

进程日志在 `sim/logs/{agent,watchdog,onboard}.log`。
没有飞控时可用 `--udp` 做进程级自检，但不会出现 PX4 话题：

```bash
./scripts/px4_flight.sh start --udp
```

## 4. 地面网页

网页与机载链分开管理。地面电脑执行：

```bash
UAL_CONTROL_DISCOVERY_RANGE=SUBNET ./scripts/px4_web.sh start
# 浏览器打开 http://127.0.0.1:8765
```

两端必须一致：`UAL_CONTROL_DOMAIN_ID`（默认 84）、`UAL_NAMESPACE`、Wi-Fi 互通。
网页显示“已连接”只代表收到了机载执行器的状态；还要看 `ready` 和 PX4 preflight。

## 5. 安全边界

- `watchdog` 和 `onboard` 必须在**飞机同侧**。放在地面电脑时，Wi-Fi 中断后本地返航悬停无法执行。
- 飞行中停止网页网关等于地面发布进程退出，机载端约 2 秒后触发返航悬停；
  正常流程先在网页降落，确认落地锁定电机，再停止网页和机载链。
- 当前飞行控制接口只有起飞、目标点、按住移动、悬停、降落和应急接管，
  **没有把 EGO `/ship/trajectory` 接入 PX4**；也没有接入 VINS/世界系 TF。
- 实飞前先在拆桨状态确认 `ready`、Offboard 切换、解锁 ACK 和串口/DDS 话题；
  再做低空或系留测试。网页不是 QGC 的替代品。

## 6. 仍未完成

- 实际相机/雷达/VINS 的话题、frame、内外参和 `site/*.yaml` 确认开关；
- `/ship/trajectory` 到 PX4 轨迹执行的闭环；
- `onboard`/`watchdog` 的 systemd 或开机自启（当前手动启动，避免自动接管飞机）。

## 7. 本机验证记录

2026-12-09 在 Orin NX（aarch64 / Ubuntu 24.04 / L4T 39.2.2）完成：

- 原生 ROS 2 Jazzy、`px4_msgs` release/1.17、Micro-XRCE-DDS-Agent v2.4.3 构建；
- 飞控通过 USB 接入 Orin：`/dev/ttyACM0`，Auterion PX4 FMU v6C.x，MAVLink 心跳正常，
  固件报告 1.17.0；`szxq` 已加入 `dialout` 组；
- 飞控当前 `UXRCE_DDS_CFG=0`、`UXRCE_DDS_DOM_ID=0`，即 uXRCE-DDS 尚未启用，
  因此还没有 `/fmu/...` 话题；需要先在 QGC 选择 TELEM 口并重启飞控；
- `px4_flight.sh start --udp` 启动 agent/watchdog/onboard，域 83 自检通过；
- 地面电脑的 `px4_web.sh` 通过 Wi-Fi 收到 Orin 的 `/ual_sim/control/state`
  （epoch、`guard_ready=true`、域 84），证明地面—机载控制域可发现；
- 未读取 PX4 遥测、未解锁、未起飞。真实飞控话题、preflight、Offboard 和返航悬停
  仍需启用 uXRCE-DDS 并接好 TELEM 线后现场验证。

