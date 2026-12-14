# PX4 网页控制、机载应急与 Wi-Fi 部署

当前环境为 **PX4 v1.16.0 + Gazebo Harmonic / x500 + ROS 2 Jazzy**。
网页在地面电脑运行，通过 Wi-Fi 发送普通 ROS 控制请求；飞行设定点和应急动作始终在
机载端产生。仿真时这两个角色可以在同一台电脑上运行，但它们是独立进程。

用户确认的应急动作是 **返回本次起飞点上方，并保持触发时的高度悬停**，
代码命名为 `return_home_hold`。它与真正落地的 `land` 指令分开。

## 运行结构

```text
地面电脑                                       机载电脑 / 仿真所在电脑
浏览器 ↔ 网页 ROS 网关
            │
            ├─ /ual_sim/control/request ─Wi-Fi─→ 普通请求接收器（ROS 域 84）
            ←─ /control/state、/control/result ──┤
                                                │ 校验新鲜度、控制权及指令
                                                ▼
                                      机载飞行执行器（ROS 域 83）
                                                │ 唯一 PX4 设定点发布者
                                                ▼
                                      DDS Agent ↔ PX4 ↔ Gazebo / 飞机
                                                ▲
                                                │ return_home_hold
   机载链路监测节点 ─ /ual_sim/safety/request ─────┤
   其他机载异常检测 ─ 同一请求话题或本地服务 ────────┘
```

- `remote.py` / `__main__.py`：地面网页网关，仅依赖 ROS 标准消息，不导入 PX4 消息类型。
  它独立发布普通指令和进程心跳到 `/control/request`，不拥有 PX4 发布者或应急请求发布者。
  手机是操作界面，关闭页面不停止电脑的发布进程。
- `onboard.py` / `ros_bridge.py`：机载接收与执行，持续发布 20 Hz 的 PX4 Offboard 设定点，
  串行处理普通控制和应急接管，避免两个节点争抢 PX4 话题。
- `link_watchdog.py` / `watchdog_node.py`：独立机载进程，只检测有效控制链路是否超时，
  发出通用应急请求，不包含返航轨迹或降落执行代码。
- `emergency.py`：可复用动作状态机，不依赖 WebSocket、Wi-Fi 或链路监测模块。

普通控制域默认 **84**，机载 PX4 / 应急域默认 **83**，命名空间为 `/ual_sim`。
机载 ROS 节点限制为本机发现；只有普通控制接口配置 Wi-Fi 发现。
域和命名空间用于避免误接线，并不是 DDS 身份认证；当前用于受信任的开发网络。

## 单机仿真

仿真与网页由两个脚本分别管理，启动顺序不限：

```bash
cd ~/DDD/UAL-planner
./scripts/px4_sim.sh start       # 仅启动仿真（Agent / PX4 / 机载监测 / 机载执行）
./scripts/px4_web.sh start       # 仅启动网页网关
# 打开 http://127.0.0.1:8765
./scripts/px4_web.sh stop        # 只停止网页
./scripts/px4_sim.sh stop        # 只停止仿真
```

`px4_sim.sh start --headless` 不打开 Gazebo 桌面窗口。`px4_sim.sh start` 默认启动 Agent、
PX4、机载监测、机载执行各自的进程，不再同时启动网页；`px4_web.sh start` 只启动地面网关，
可以在仿真之前、之后或完全没有仿真时运行，仿真重启后网页会自动重新连接。
`stop` 只停止本工作区记录的、属于自己服务的进程组，两个服务互不牵连。
飞行结束先在网页点击“降落”，确认落地锁定电机，再依次停止网页和仿真。
飞行中停止网页等于地面发布进程退出，机载监测会在约 2 秒后触发返航悬停，
因此不要用停网页的方式“重启”飞行中的控制台。

仿真使用本机原生环境，不放入 Orin NX 算法容器。仿真启动器在忽略的
`sim/runtime/rcS.web-sim` 中先执行 PX4 标准启动脚本，再应用网页仿真参数，确保全新参数库
也能正确使用 `NAV_DLL_ACT=0`，不会被 x500 的默认值覆盖而等待 QGroundControl。
控制链路失联仍由机载监测处理；Offboard 丢失后的 `COM_OF_LOSS_T=0.5`、
`COM_OBL_RC_ACT=4`（Land）保持启用。这些设置只用于本启动器启动的 SITL。

网页支持起飞、W/A/S/D 前后左右、R/F 升降、Q/E 左右转、空格悬停、指定目标点和降落。
移动方向相对机头；目标点 N/E/高度相对本次起飞点，后端转换为 PX4 NED 坐标。

页面按侧边栏分成四个功能：飞行控制、目标位置、飞行状态和指令记录。
飞行控制页左侧为水平移动键，中间为实时小地图，右侧为升降/转向键；手机横屏可双手操作，
竖屏仍保留左右按键与中间地图，侧边栏由左上角菜单打开。方向键触摸区域至少为 44×44 px，
支持同时按住移动和上升等组合动作。悬停、降落及应急接管区域在各功能页共用。
切换功能、打开菜单、窗口失焦/改变尺寸时释放按住移动；其他页面的 W/A/S/D 等按键不会
误发移动指令。切页不会重新建立控制连接，也不会取消已经接收的目标点任务。

操控页下方显示油门指令、剩余电量和已用电量；“飞行状态”页另外显示电压、电流和实时功率。
油门来自机载订阅的 `VehicleThrustSetpoint.xyz[2]`，显示标准多旋翼 FRD 系负 Z 推力的
归一化百分比，不代表电机转速、PWM 或实际功率。有效飞控状态为未解锁时显示 0%；飞行中
超过 1 s 没有推力遥测则显示 `—`。这些订阅不修改已有飞行指令或应急逻辑。

电池数据来自 `BatteryStatus`：`remaining × 100` 为剩余百分比，`discharged_mah` 为 PX4
电池累计放电量（含起飞前消耗，不是每次起飞自动清零），功率仅在电压/电流均有效时按
`voltage_v × current_a` 计算。多电池选择最新有效且优先级最高的一块，不混合不同电池的读数。
超过 3 s 未更新、断开或含未知/非法字段时，对应读数显示 `—`。
当前 PX4 v1.16 电池仿真明确使用 `current_a=-1`（无电流传感器），累计计数器留在 0，
因此网页只显示有效的剩余电量与电压，电流/功率/已用 mAh 为 `—`，不把缺测显示成零耗电。
实机电流计或智能电池提供有效测量后会自动显示，无需更换网页。

`setup_px4_sim.sh` 在编译前调用 `src/PX4_Control/px4_web_control/configure_px4_telemetry.py`，给本地 PX4 DDS 发布表
增加 `/fmu/out/vehicle_thrust_setpoint`（电池话题原本已启用）。已有环境增量更新方式：

```bash
# 先确认仿真已落地，再停止；修改只发生在忽略的 sim/ 源码中
./scripts/px4_sim.sh stop
python3 src/PX4_Control/px4_web_control/configure_px4_telemetry.py sim/sources/PX4-Autopilot
source /opt/ros/jazzy/setup.bash
PATH="$PWD/sim/venv/bin:$PATH" make -C sim/sources/PX4-Autopilot -j2 px4_sitl_default
./scripts/px4_sim.sh start
```

网页网关无需随仿真停止，仿真重启后会自动重新连接。

实机固件同样需要启用该 **out** 发布项；没有启用时飞行中的油门读数为空，不影响普通控制。

2026-12-04 油门与电池显示验证：42 项后端测试通过，覆盖无效值、过期数据、真实零值、
无电流计仿真和多电池选择；六种屏幕尺寸及浏览器缺测/断连显示检查通过。
PX4/Gazebo 实飞流程读到了地面电池遥测和悬停推力，经目标点、手动移动、断开页面继续任务后
正常降落。仿真源码与构建产物仍全部留在忽略的 `sim/`，仓库仅保存可复现的配置脚本。

## 手机访问

网页网关默认监听 `0.0.0.0:8765`。手机与运行网页网关的电脑连接同一 Wi-Fi 后，
在手机浏览器访问 `http://电脑的局域网IP:8765`，例如
`http://192.168.0.100:8765`；更换 Wi-Fi 或 DHCP 分配变化后需使用新的电脑 IP。
`./scripts/px4_web.sh status` 和启动输出会显示当前网卡的手机访问地址。
手机上的 `127.0.0.1` 指向手机自身，不能用于访问电脑。

手机只需要浏览器，不需要安装 ROS。通信路径为：手机浏览器 → 地面电脑网页网关 →
机载 ROS 接收与执行。按住页面方向按钮即可操作；如果电脑页面已经持有控制权，
手机先处于观察模式。关闭原控制页面后可在手机点击“取得控制权”；若因电脑发布进程或
地面—机载链路故障进入应急悬停，仍需明确接管。手机锁屏、关闭页面或手机网络断开本身
不触发应急返航：已接收的起飞、目标点和降落继续执行，按住移动在释放或短时指令到期时停止。

Host 校验只接受实际接入网卡的 IP 地址（本机连接另允许 localhost），WebSocket 必须同源。
需要仅本机访问时，直接让网页只监听回环地址：

```bash
./scripts/px4_web.sh start --host 127.0.0.1
```

已经运行的网页入口可以附加局域网进程，不中断现有会话：

```bash
./scripts/px4_web.sh lan --host 192.168.0.100
```

附加进程同样由 `px4_web.sh stop` 管理；正常重新 start 将由单一网关同时服务本机与局域网。

## 两台电脑连接同一 Wi-Fi

两端使用 ROS 2 Jazzy，并连接可互通的同一局域网。普通控制域及 `UAL_NAMESPACE` 必须相同。
网页网关运行在地面电脑，浏览器可以在该电脑或同 Wi-Fi 的手机上打开；地面与机载电脑之间
传输的是 ROS 请求，无需将 HTTP 服务放在无人机端，也无需把 PX4 Offboard 流经由 Wi-Fi 连续发送。

**仿真所在电脑（机载角色）**：

```bash
UAL_CONTROL_DISCOVERY_RANGE=SUBNET ./scripts/px4_sim.sh start
# 可同时添加 --headless
```

**地面电脑（网页角色）**：需要仓库中的 `src/PX4_Control/`、`scripts/px4_control.sh`
和 `scripts/px4_web.sh`、ROS 2 Jazzy 的 rclpy/std_msgs，以及 aiohttp；无需 Gazebo、PX4 源码或 px4_msgs。

```bash
# 若还没有 Python 网页依赖，在地面电脑创建独立环境
python3 -m venv --without-pip --system-site-packages .venv-ground
.venv-ground/bin/python -m pip install aiohttp==3.11.18

# 前台运行，Ctrl-C 停止
UAL_PYTHON="$PWD/.venv-ground/bin/python" ./scripts/px4_control.sh ground

# 或者交给管理脚本在后台运行，由 px4_web.sh stop 停止
export UAL_CONTROL_DISCOVERY_RANGE=SUBNET
UAL_PYTHON="$PWD/.venv-ground/bin/python" ./scripts/px4_web.sh start
# 在这台电脑打开 http://127.0.0.1:8765
```

`px4_control.sh` 默认普通控制发现范围为 `SUBNET`。若路由器限制组播，可以在**两端**设置对方 IP：

```bash
export ROS_STATIC_PEERS='192.168.1.20'   # 换成另一台电脑的实际 IP
```

`ROS_STATIC_PEERS` 只用于普通控制上下文，不传给机载本地应急节点。还需确保 Wi-Fi 未启用
客户端隔离、两端防火墙允许 DDS UDP 通信。可在普通控制域检查发现：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 topic list
ros2 topic echo /ual_sim/control/state --qos-reliability best_effort
```

这些环境变量的含义见 [ROS 2 官方发现配置](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst)。

将来连接实机 PX4 时，在机载电脑运行：

```bash
./src/PX4_Control/tools/setup_px4_flight.sh      # 首次：ROS 2 Jazzy + px4_msgs + DDS Agent
./scripts/px4_flight.sh start      # Agent / watchdog / onboard
./scripts/px4_flight.sh status
```

地面电脑仍运行 `ground` 或 `px4_web.sh`。目前自动部署的是仿真；真实飞控串口、
传感器标定和 uXRCE-DDS 命名空间仍需按
[PX4 实机机载控制链](PX4_REAL_FLIGHT.md) 人工确认。飞行执行器及链路监测必须与无人机
同侧运行；如果把它们也放在地面电脑上，Wi-Fi 中断后就无法执行本地应急。

## 应急动作与接管规则

1. 起飞时记录本次起飞的 PX4 本地坐标为原点，不把定位系统任意的 `(0,0,0)` 当作起飞点。
2. 机载端超过 **2 s** 未收到当前地面发布进程的有效心跳或飞行指令，链路监测节点发出
   `return_home_hold` 请求。进程每 400 ms 自行发送心跳，不依赖手机或任何浏览器是否打开。
3. 独立动作处理器锁住普通移动请求，返回起飞点上方，保持**触发时高度**；高度下限 0.5 m。
   到达水平半径 **0.5 m** 内、高度误差不超过 0.3 m 且速度不超过 0.3 m/s，持续 1 s，
   才标记为“应急悬停”。随后持续悬停，不因为原网络故障再自动转为降落。
4. 地面 ROS 发布进程退出、冻结、地面—机载 Wi-Fi 链路中断，均不需要地面电脑发布应急请求。
   手机断开只释放页面操作权，不触发该应急动作。电脑—机载链路重新连接也不会解除
   应急锁；操作员在应急悬停完成后点击 **“确认接管普通控制”** 才恢复移动。
   “降落”作为明确操作仍可在应急过程中使用。
5. 同一请求重复到达或在应急执行中再次触发，不会重置返航高度、目标和计时。

无机载监测心跳时禁止起飞或解除应急。机载监测进程在飞行中退出，则机载执行器的独立
进程健康检查也调用同一动作。网页不是这两种触发方式的执行依赖。

对不能完成正常返原点的情况，状态会明确区分：

- 机载 PX4 位置数据失效或起飞原点不可恢复：停止旧设定点，请求降落。
- 正常 EKF 重置：根据 PX4 的 `delta_xy/delta_z/delta_heading` 同步原点与目标，保持原物理位置；
  丢失多次重置增量或增量非有限值时，不猜测新原点，转为降落。
- PX4 已进入其他模式：保留飞控接管，停止原 Offboard 发布，不强制抢回模式。
- 60 s 内未完成返回：标记返回失败，在当前有效位置悬停，等待明确接管。
- 机载执行器本身退出：由 PX4 自身的 Offboard-loss 机制处理；仿真配置为
  `COM_OF_LOSS_T=0.5`、`COM_OBL_RC_ACT=4`（Land），不承诺此时还能返原点。

返原点目前使用本地位置设定点，没有接入 EGO 避障路径；验证对象为 Gazebo x500。
这次也没有把 VINS 或已有 `/ship/trajectory` 接入飞控执行。

## 供其他模块调用的应急接口

以下接口只在**机载本地域 83**，与网页的普通控制接口分开。

简单触发服务：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /ual_sim/safety/return_home_hold std_srvs/srv/Trigger '{}'
```

服务回执表示处理器收到请求；动作进度看 `/ual_sim/safety/status` 的 `emergency.stage`，
不是服务返回时就已到达。未解锁时不自动解锁；正在降落时保持原降落流程。

需要记录异常来源、原因和事件 ID 的模块发布 `std_msgs/msg/String` 到
`/ual_sim/safety/request`，JSON 格式为：

```json
{
  "action": "return_home_hold",
  "id": "unique-event-id",
  "source": "battery_monitor",
  "reason": "说明触发原因"
}
```

同一个事件重试时复用 `id`。监测模块仅负责判断触发条件与发布此请求，不复制返航算法。
未来可在同一应急执行入口扩展动作类型或优先级。

## 消息新鲜度与控制边界

普通控制主题为 `/ual_sim/control/request`、`state`、`result`，均使用标准 `String` 包装 JSON。
地面网关只允许 `takeoff/land/hold/goto/manual/resume`；应急动作不在该接口的允许列表中。
机载端也重新验证，不依赖前端按钮是否禁用。

每个普通请求包含机载启动 epoch、短期 challenge、地面发布进程 ID、客户端 ID 和递增序号。
飞行操作的 challenge 由机载端生成并随遥测传到浏览器，由浏览器在产生操作时附回；地面网关
**不会给缓存的浏览器操作换新 challenge**。进程自行产生的心跳使用最新机载 challenge，
因为它表示当前电脑进程与机载端仍在通信，不表示任何新的操作意图。
机载端拒绝超过 1 s 的 challenge、旧启动会话、重复和乱序消息，因此不依赖两台电脑时钟同步，
也不会在恢复网络时执行积压的旧按钮操作。这是新鲜度控制，不是密码学认证。

有两种相互独立的心跳：

- **页面心跳**：浏览器每 400 ms 发送，仅维持当前页面的操作权。2 s 超时或页面明确关闭时释放
  操作权，不取消已接收的起飞、目标点或降落；不会触发返原点悬停。
- **发布进程心跳**：地面电脑 ROS 定时器每 400 ms 发送，即使所有页面都已关闭也继续运行。
  机载监测针对这一条链路。每次成功接受飞行指令时绑定其地面进程 ID；其他观察网关的心跳、
  页面心跳、无效指令和单纯的页面接管请求不能掩盖当前发布进程故障。

按住移动每 100 ms 更新，动作有效期 350 ms。松开、失焦或隐藏页面时停止移动；页面断开时
若正在手动连续移动，则保持当前位置。普通目标点任务则继续执行。浏览器不能通过 WebSocket
伪装发送发布进程心跳，地面与机载两端也校验对应的进程/客户端标识。

目标范围仍为起飞原点周围半径 20 m、高度 0.5–10 m，按住移动速度 0.2–2 m/s；输入拒绝
NaN/无限值。地面 HTTP/WebSocket 保留实际网卡地址 Host 与同源校验。

PX4 私有话题为 `/ual_sim/fmu/in/{offboard_control_mode,trajectory_setpoint,vehicle_command}`，
接收 `vehicle_local_position`、`vehicle_status_v1`、`vehicle_land_detected`、`vehicle_command_ack`。
[PX4 Offboard 模式文档](https://docs.px4.io/v1.16/en/flight_modes/offboard)
说明位置控制的估计要求；[PX4 ROS 2 指南](https://docs.px4.io/main/en/ros2/user_guide)
说明消息接口和版本。正常飞行与应急共用机载执行器内唯一一组 PX4 发布者。

## 安装、文件与验证

所有下载的仿真源码、模型、Python 环境、px4_msgs、构建结果、日志和浏览器测试产物均在
Git 忽略的 `sim/` 下，不上传仓库。`sim/COLCON_IGNORE` 防止主工作区发现仿真依赖。
应用源码位于 `src/PX4_Control/px4_web_control/`，不改变原点云回放和 RViz 启动链路。

首次安装入口：`./src/PX4_Control/tools/setup_px4_sim.sh`。需要 Ubuntu 24.04、ROS 2 Jazzy、
`ros-jazzy-ros-gz`、C++ 开发环境和 Python ROS 构建依赖；默认使用 2 个编译任务。
固定 PX4 v1.16.0（`6ea3539157ca358c70a515878b77077af7d4611d`）、px4_msgs release/1.16
（`392e831c1f659429ca83902e66820d7094591410`）、Agent v2.4.3
（`73622810d984349b80bbac0ef55fc0b694d62222`）。本机 Gazebo 由 Jazzy vendor 包提供。
Agent 可选日志模块关闭以兼容系统 spdlog/fmt，其他进程日志在 `sim/logs/`。

```bash
# 不需启动仿真的逻辑与网页访问测试（使用已安装 aiohttp 的环境）
sim/venv/bin/python -m unittest discover -s tests -p 'test_px4*.py' -v

# 浏览器测试环境（本机已安装）
sim/venv/bin/python -m pip install playwright==1.51.0
PLAYWRIGHT_BROWSERS_PATH="$PWD/sim/browsers" sim/venv/bin/python -m playwright install chromium

# 网关运行后验证布局/触摸交互；浏览器隔离替换 WebSocket，不向 ROS 发布指令
sim/venv/bin/python tests/integration/verify_px4_web_layout.py

# 分别启动仿真和网页后依次验证；测试会起飞并自动清理降落
sim/venv/bin/python tests/integration/verify_px4_web_sim.py
source /opt/ros/jazzy/setup.bash
source sim/ros_ws/install/setup.bash
sim/venv/bin/python tests/integration/verify_px4_emergency.py
```

`verify_px4_web_sim.py` 检查正常飞行、移动、降落、再次起飞、发出目标点后关闭页面仍完成任务、
无浏览器连接时保持普通悬停及重连操作。`verify_px4_emergency.py` 先关闭页面并确认不触发应急，
再将整个地面网关进程 `SIGSTOP` 冻结，直接在机载 ROS 域观察返原点悬停；恢复发布进程后
应急状态仍等待明确接管，随后由独立的机载 ROS
服务触发同一个动作。其 finally 流程恢复网关并请求降落。
报告和截图在 `sim/runtime/validation/`。两台物理电脑的实际 Wi-Fi 链路需在目标网络现场验证；
本机仿真测试不能替代路由器隔离、丢包和防火墙配置检查。

`verify_px4_web_layout.py` 检查 320/390 px 竖屏、568/667/844 px 横屏及桌面布局，
覆盖功能切换、双指组合移动、单指释放、触摸取消、切页停止按住移动、目标点指令、
全局应急接管和观察模式。报告和各尺寸截图在 `sim/runtime/validation/layout/`。
2026-11-28 分页布局验证通过，浏览器无脚本错误；更新后的真实 PX4/Gazebo 浏览器流程
也通过，包含侧边栏切换后的目标点与手动飞行，以及关闭页面后继续完成任务。

2026-11-27 本机验证：25 项逻辑测试通过；两套真实 Gazebo/PX4/浏览器流程通过。
冻结整个地面网关后，机载端返回距起飞点约 0.16 m 处、保持约 1.94 m 高度悬停；
独立机载服务触发时返回误差约 0.09 m，验证后均由明确降落指令落地锁定电机。
`start --no-web` 与单独 `px4_control.sh ground` 在 SUBNET 模式下完成本机角色拆分启动检查
（该版本命令现已拆分为 `px4_sim.sh start` 与 `px4_web.sh start`）；
网页手机宽度无横向溢出，浏览器无脚本或控制台错误。

2026-11-28 更新验证：34 项测试通过，两套 Gazebo/PX4/浏览器流程通过。
发出目标点后立即关闭页面，无人机继续抵达目标；无浏览器连接再等待 5 s，仍正常悬停且
没有触发应急。冻结电脑发布进程后，机载端返回起飞点约 0.20 m 范围内、保持约 1.99 m
高度悬停；独立机载服务触发时返回误差约 0.06 m。恢复电脑进程不自动解除应急，明确接管
和后续降落均通过，验证结束后已落地并锁定电机。

2026-12-09 网页与仿真拆分验证：50 项 PX4 测试通过（新增 5 项服务注册表隔离测试）。
先启动网页再启动仿真、运行中单独重启网页、只停止网页保留仿真、只停止仿真保留网页，
均按预期工作。真实 Gazebo/PX4/浏览器正常飞行流程与地面网关冻结应急流程通过，
验证后均落地并锁定电机。
