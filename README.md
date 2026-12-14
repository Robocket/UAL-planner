# UAL Planner

当前 `master` 集成了 `ws_ual` 的三维占用栅格算法，默认使用 `visual-only`
已验收的 **YOLO11n-OBB** 权重，当前默认识别车辆（`small vehicle`、`large vehicle`），
通过检测框选择目标点云；同时保留实例分割掩码模式。
开发、构建和部署面向 **ROS 2 Jazzy**；原 Noetic 工作空间仅是算法来源，不作为本仓库的运行依赖。

Orin NX 部署配置放在仓库外的 `../UAL-deploy/orin-nx/`，单独传输，不纳入 Git。
算法环境按需手动启动，使用真实传感器与米制里程计；本机 PX4/Gazebo 仿真继续使用原生脚本。
仓库保留算法与接口源码，不保存 Docker 镜像定义、Compose 配置或容器缓存。

```text
相机图像 -> ship_detector (YOLO11n-OBB 车辆类别) -> 原图检测多边形
                                             |
同时间戳 LiDAR 点云 -> 相机投影 -> 多边形内点云 -> 采集时刻位姿变换 -> 起飞世界系体素 + bbox -> EGO -> RViz

兼容路径：相机图像 -> SAM3 实例分割 -> 32SC1 实例掩码 -> 精确像素查询 -> 三维栅格
```

检测模型只输出框/旋转框，**不会用外接框伪造实例掩码**。两条路径共用同一套投影、
时间同步、三维栅格和 RViz 输出：

- `selection_mode:=detection`（默认）：按 OBB/水平框多边形选点，框内背景深度由点云本身决定。
- `selection_mode:=mask`：按真实实例像素选点，掩码孔洞和背景仍被排除。
- `selection_mode:=cluster`：保留原 ws_ual 的纯雷达 PCA 聚类框选点，仅作历史对照。

车辆切换只修改类别过滤，继续使用原 `yolo11n-obb.pt`，无需重新下载权重或升级
Ultralytics。该权重本身包含 DOTA 的小型/大型车辆类别；不使用它没有的 `car` 类名。
为兼容既有点云和规划接口，节点名及 `/ship/*` 话题保留，消息中的 `class_name` 输出车辆类别。
RViz 图像显示项改为 `Vehicle detections`。需要恢复船舶时，将
[config/detector.yaml](config/detector.yaml) 的 `target_classes` 改为 `[ship]`。
当前 `Scene_Water` 包以船舶为主；抽样 12 帧、各以 640/1024 输入推理均未检出车辆，
不能据此评估车辆召回率。是否换更大模型或微调，需要用实际车辆画面及人工标注判断。

图像检测框只作为选点 ROI；真正维护、发布并用于规划目标的是**点云中的三维 bbox**。
点云 bbox 按参考 `pointcloud_cluster_bbox` 逻辑生成：把选中的 3D 点投影到
世界系 `xy`（可配）平面 → 体素化并做欧氏连通聚类 → 对主簇做 PCA 有向矩形 →
沿法向取点云范围，得到 8 角点的 3D OBB 和长度/宽度/高度。投影面、聚类阈值、
最小框尺寸/法向高度和最小点数都可配置。

3D bbox 在固定的 `takeoff` 世界坐标系中持续维护：同一类别、同一 3D 区域的新 bbox 不会替换旧 bbox，
除非其检测置信度严格更高。匹配使用 3D AABB IoU 或中心距离；当前帧没有新 bbox 时旧
bbox 继续发布，连续 `bbox_timeout_sec` 未匹配才过期。稳定 `track_id` 随
`/ship/bboxes` 和 `/ship/bbox_target` 输出，因此路径目标是点云 bbox 中心，
不再使用图像 bbox 中心。参数在
[config/pointcloud_voxels.yaml](config/pointcloud_voxels.yaml) 的 `mask_voxels` 段：
`bbox_projection_plane`、`bbox_cluster_tolerance`、`bbox_min_cluster_points`、
`bbox_confidence_margin`、`bbox_match_iou`、`bbox_timeout_sec` 等。

本机没有用户提到的 `~/ws_crl` 目录；使用的是可用的同类实现
`/home/crl/ws_ual/src/pointcloud_cluster_bbox/scripts/pointcloud_cluster_bbox.py`
（投影聚类 + PCA 有向矩形 + 法向范围）。

检测框和掩码都按原图采集时间匹配点云，不拿最新帧凑配。默认处理有有效三维点的最大
图像掩码/检测多边形，也可按 ID、类别筛选或分别处理全部实例。

维护的点云 3D bbox 中心作为路径目标；`ship_path_planner` 在同一个 `takeoff` 世界坐标系内规划一条
避开其他点云的局部路径，并发布 `/ship/path`、`/ship/target` 和 RViz Marker 数组。

## 目录与接口

算法与飞控代码按功能放在 `src/` 对应 ROS 包中；launch 文件由各包维护。
根目录 `scripts/` 只保留调用 `src/*/launch/` 的启动脚本，不存放业务 Python、安装或验证程序。
公共传感器参数和显示文件仍位于根目录 `config/`、`rviz/`，由 `pointcloud_voxels` 安装。

```text
scripts/                         # launch 启动入口，保留原命令参数
src/PX4_Control/                  # 飞控管理、MAVLink、网页、watchdog 与 launch
src/Pointcloud_Voxels/launch/     # 点云、规划、回放和历史融合 launch
src/Pointcloud_Voxels/tools/      # bag 数据转换
src/Instance_Seg/tools/           # 模型下载工具
tools/                           # 工作空间构建和 ROS 安装
tests/integration/               # 需要 ROS、数据或仿真的集成验证
```

飞控首次依赖准备位于 `src/PX4_Control/tools/`。也支持构建后直接使用原生 launch 参数：
`ros2 launch ual_px4_control px4_flight.launch.py action:=status`。
实机只读启动为 `action:=start read_only:=true`；使用 `scripts/px4_flight.sh` 时仍沿用
`start --read-only`。仓库位置可通过 `UAL_WORKSPACE_ROOT` 指定，运行数据继续保存在忽略的 `sim/`。

本机数据统一放在仓库根目录 `data/`，`.gitignore` 已忽略整个目录，
包括原始 bag、转换包、图像及报告，不纳入 Git 提交或上传。

- `src/Instance_Seg`（`ins_seg`）：SAM3 掩码节点、YOLO OBB/检测节点、消息与压缩图像适配器。
- `src/Pointcloud_Voxels`（`pointcloud_voxels`）：掩码/检测多边形选点、点云 3D bbox、三维体素、EGO-Planner 局部轨迹及 ROS 2 消息包装。
- `src/Livox_Avia_Driver`：原有 Livox CustomMsg 接口和 PointCloud2 转换。
- `src/PX4_Control`（`ual_px4_control`）：飞控通信、机载执行、独立 watchdog、网页与运行管理。
- `src/Sensor_Recording`（`ual_sensor_recording`）：D435 驱动启动、就绪检测和 ROS 2 录包。
- `src/VINS_Bringup`（`ual_vins_bringup`）：设备 profile、VINS 后端启动、输入诊断及里程计接口。
- `src/Landing_Obstacle_Warning`、`src/Auto_Landing`：保留的历史算法，不在新检测/掩码栅格入口中启动。

| 输入/输出 | 话题与含义 |
| --- | --- |
| 检测输入 | `/ship/detections`，`ins_seg/msg/DetectionResult`，原图坐标四角多边形 |
| 检测标注图 | `/ship/detections_image`，`sensor_msgs/msg/Image`，仅显示 |
| 掩码输入 | `/sam3/segmentation`，`ins_seg/msg/SegmentationResult`，兼容模式 |
| 点云输入 | `/livox/lidar/points`，`sensor_msgs/msg/PointCloud2` |
| 标定输入 | `/left_camera/camera_info`，可选，必须与检测/掩码图像几何一致 |
| 位姿输入 | VINS 的米制 `nav_msgs/msg/Odometry`；当前包使用独立的 GPS/NED 兼容配置 |
| 目标点云 | `/ship/points`，`takeoff` 世界系，保留点云采集时间 |
| 世界障碍点云 | `/ship/world_cloud`，同一采集时刻的雷达 ROI，变换后供规划和 RViz 使用 |
| 规划起点位姿 | `/ship/planning_pose`，`PoseStamped`，该帧 LiDAR 在世界系中的位姿 |
| 三维体素 | `/ship/voxels`，`visualization_msgs/msg/MarkerArray` |
| 点云 3D bbox | `/ship/bboxes`，`visualization_msgs/msg/MarkerArray`，8 角点 OBB + 标签 |
| bbox 目标 | `/ship/bbox_target`，`geometry_msgs/msg/PointStamped`，维护的点云 bbox 中心 |
| 路径目标 | `/ship/target`，`geometry_msgs/msg/PointStamped`，路径实际使用的 bbox 目标 |
| 规划路径 | `/ship/path`，`nav_msgs/msg/Path`，`takeoff` 世界系内的轨迹采样 |
| 定时轨迹 | `/ship/trajectory`，`trajectory_msgs/msg/MultiDOFJointTrajectory`，相对时间、位置、速度和加速度 |
| 路径显示 | `/ship/path_markers`，起点/目标/选中点 AABB/路径线和文字 |
| 规划状态 | `/ship/path_status`，`std_msgs/msg/String` |

体素边长默认 `0.5 m`，ROI 沿用雷达坐标下 `x=0.5..80`、`y=-10..10`、`z=-25..25 m`。
每个占用栅格检查六个面的相邻位置：**空面恰好 4 个为浅绿边缘，≥5 个为红色角点，其余为半透明蓝色**。
这是按用户规则实现的占用特征分类；稀疏回波、遮挡和斜面也会形成空面，颜色不等同于真实船体语义真值。
所有邻面统计在完整占用集合上完成，RViz 数量上限不会制造额外空面。多个实例分别统计，不跨船混合。

## 固定起飞世界系与 VINS 接口

2026-11-28 起，检测/掩码栅格入口默认先按**点云采集时间**匹配里程计，应用完整姿态和
LiDAR→位姿机体的外参，再在 `takeoff` 世界系中做 `floor(point / voxel_size)`。
网格原点和轴向固定；飞机移动、转向不会移动格子。相机投影和雷达 ROI 仍在原始雷达系中
完成，bbox 拟合、持续维护、体素分类和 EGO 障碍地图使用变换后的点。
规划器的局部窗口下边界也对齐到世界格点，起点在一个格子内移动时不会拖动障碍网格。
体素的占用情况仍按每次观测更新，不把消失或移动的物体无限累积成拖影。

正常开发接口使用 [config/vins_world.yaml](config/vins_world.yaml)：

- 输入为米制 `Odometry`，位置和姿态必须描述同一个机体（VINS 通常是 IMU）。
  填写实际话题、父/子 frame 及 `lidar_to_body` 外参后，设置 `world_coordinates_confirmed: true`。
  此模板不依赖 GPS，也不会把 VINS 坐标当经纬度转换。VINS 的局部水平轴无需指向真北。
- 在起飞前启动时，`world_origin_mode: first_pose` 锁定第一条有效机体位置；之后不再逐帧归零。
  若启动后还移动过飞机，在起飞前调用 `ros2 service call /mask_voxels/set_takeoff_origin std_srvs/srv/Trigger '{}'`
  重新锁定当前点，同时清空旧体素、bbox 和路径输入。也支持 `explicit` 配置固定的米制 `world_origin`。
- 启动时传入 `world_config:=$PWD/config/vins_world.yaml`，并使用新设备对应的 `sensor_config` 和
  `geometry_config`。VINS 框架现提供 `scripts/vins.sh`，默认无设备配置检查；
  设备 profile、标定和后端选择见 [VINS 框架说明](docs/VINS_FRAMEWORK.md)。

```bash
./scripts/vins.sh                         # 无设备：检查配置和待填项
./scripts/vins.sh mode:=monitor          # 观察配置的话题，未标定不输出里程计
```

设备参数位于 `config/vins/`，默认 D435 使用左右红外双目、无 IMU。
实际运行还需安装兼容的 ROS 2 VINS 后端并填写/确认标定；双目无 IMU 的世界轴向需单独核验。

现有水面回放默认使用 [config/scene_water_world.yaml](config/scene_water_world.yaml)。用户确认
姿态采用 NED；包中的位置为经度/纬度/高度，独立适配器先转为局部 ENU 米制坐标，再处理点云。
参考点固定为包内第一条位置 `[121.0412009, 31.282023, 3.1]`，从第 300 秒开始播放也不改变原点。
包内没有起飞事件，因此首条记录位置是本回放的起飞原点参考，不能据此推断精确起飞时刻。
下视雷达外参沿用已有安装假设并转换到 FRD 机体系；平移外参仍需实测标定。
经纬度转换采用 WGS84 ECEF→局部 ENU，数值测试对照
[GeographicLib 官方示例](https://geographiclib.sourceforge.io/html/CartConvert.1.html)。

位姿缓存默认保留 8192 条，按采集时间插值位置与四元数；间隔超过 `pose_max_gap: 0.2 s`
或距缓存端点超过 `pose_tolerance: 0.03 s` 时等待匹配位姿并清空本次输出，不拿最新位姿替代。
回放时间倒退会清理旧观测和 bbox，但保留固定原点。规划要求目标、障碍点云和起点位姿的采集
时间完全一致，世界坐标下不会再次套用雷达 ROI。RViz 固定帧已改为 `takeoff`，地面网格为 XY。
位姿漂移、外参误差和点云自身噪声仍会影响占用结果；这里没有新增回环优化或逐点运动去畸变。

需要对照旧雷达系结果时显式指定：

```bash
ros2 launch pointcloud_voxels scene_water.launch.py \
  world_config:=$PWD/config/sensor_frame.yaml \
  rviz_config:=$PWD/rviz/ship_voxels_sensor.rviz
```

## 构建

在具有 Ubuntu 24.04 / ROS 2 Jazzy 的机器上：

Ubuntu 24.04 尚未安装 ROS 2 时，可在本机终端执行
`sudo bash tools/install_jazzy.sh`，安装 Jazzy 基础环境、RViz 和本仓库的系统开发依赖。
脚本使用官方 ROS apt-source，不修改 `.bashrc` 或下载模型；安装需要 sudo 密码。

```bash
cd ~/DDD/UAL-planner
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
./tools/build_jazzy.sh
source install/jazzy/setup.bash
```

隔离构建使用 `build/jazzy`、`install/jazzy`、`log/jazzy`。
仅使用 YOLO 检测时，可加 `--cmake-args -DINS_SEG_BUILD_SAM3=OFF` 跳过 SAM3
依赖下载和分割节点编译；检测节点及消息接口仍正常构建。默认保留 SAM3，恢复时设为 `ON`。
默认检测后端是 YOLO11n-OBB（DOTA `small vehicle` / `large vehicle`）。代码不提交权重；显式下载并校验：

```bash
python3 src/Instance_Seg/tools/fetch_yolo_detector_weights.py
# 默认写入 ~/.cache/ual_planner/models/yolo11n-obb.pt
```

检测节点需要 Ultralytics，而 ROS 2 Jazzy 的系统 Python 默认没有它。可用独立虚拟环境
（与系统 OpenCV/NumPy 隔离）安装，并把解释器传给 launch：

```bash
python3 -m venv --system-site-packages .venv-yolo
.venv-yolo/bin/python -m pip install \
  --index-url https://download.pytorch.org/whl/cpu torch torchvision
.venv-yolo/bin/python -m pip install 'numpy<2' 'opencv-python<5' ultralytics
# CUDA 机器可改用对应 PyTorch CUDA wheel，并在 config/detector.yaml 设 device: "0"
```

注意：OpenCV 5 改变了 `CV_8UC3` 等常量，与 Jazzy 的 `cv_bridge` 不兼容，
会出现 `KeyError: 16`；必须使用 OpenCV 4（或直接复用系统 OpenCV）。
`numpy<2` 同样是 Jazzy 的 `cv_bridge` 要求。
本机 Ubuntu 未安装 `python3.12-venv` 时，`venv` 会因缺少 ensurepip 失败；
可先用 `python3 -m venv --without-pip --system-site-packages .venv-yolo` 建环境，
再执行其中的 `python -m pip`（复用系统 pip）。

本机已这样建立 `.venv-yolo`，启动时加
`detector_python:="$PWD/.venv-yolo/bin/python"`；该目录和模型均被 Git 忽略。
继续使用 SAM3 时，`seg_q4_node` 仍可能在首次启动下载约 707 MB 的 GGML 权重；
Python/TorchAO 回退使用原有 `src/Instance_Seg/requirements.txt`。

## RealSense D435 录包

```bash
./scripts/record_realsense.sh                 # 启动驱动并录制，Ctrl+C 保存
./scripts/record_realsense.sh duration:=60    # 定时录制
./scripts/record_realsense.sh infrared:=true  # 同时录左右红外图，供双目 VINS 使用
```

默认录制彩色、原始/对齐深度、内参和 TF，保存到忽略的 `data/recordings/`。
首次需安装 `ros-jazzy-realsense2-camera`。参数、安装和验证说明见
[RealSense 录包](docs/REALSENSE_RECORDING.md)。代码位于 `src/Sensor_Recording/`，
根目录脚本仅调用本包 launch。

## PX4 网页飞行仿真

**PX4 SITL + Gazebo Harmonic / x500** 仿真与网页控制台已拆成两个独立服务：
`px4_sim.sh` 只启动仿真（Agent、PX4、Gazebo、机载监测与机载执行），
`px4_web.sh` 只启动网页网关。两者启动顺序不限、生命周期互不影响，
可以只开仿真不开网页，也可以单独重启网页而不重启 Gazebo。
页面提供实时位置、起飞、按住移动、指定位置、悬停和降落。地面网页通过 Wi-Fi 在 ROS 域 84
发送普通请求，机载执行器在本地域 83 发布 PX4 Offboard 话题。手机只作操作界面，页面断开不触发
应急返航，电脑发布进程继续发送心跳并执行已接收任务。独立机载监测节点在地面发布进程或
地面—机载控制链路中断时触发“返回本次起飞点上方并悬停”；应急动作不依赖地面进程，重连后需明确接管。
不自动接入现有 EGO 轨迹。

```bash
./src/PX4_Control/tools/setup_px4_sim.sh       # 首次部署；本机已经完成
./scripts/px4_sim.sh start       # 仅启动仿真（Gazebo / PX4 / 机载）
./scripts/px4_web.sh start       # 仅启动网页控制台
# 浏览器访问 http://127.0.0.1:8765
# 手机连接相同 Wi-Fi 后访问 http://电脑的局域网IP:8765
./scripts/px4_web.sh stop        # 只停止网页
./scripts/px4_sim.sh stop        # 只停止仿真
```

飞行中停止网页会让地面发布进程退出，机载监测约 2 秒后触发返航悬停；正常流程先在网页降落，
确认落地锁定电机，再停止网页和仿真。`px4_sim.sh start --headless` 不打开 Gazebo 窗口；
`px4_web.sh start --host 127.0.0.1` 只允许本机访问。各自的运行状态用
`./scripts/px4_sim.sh status` 和 `./scripts/px4_web.sh status` 查看。

仿真源码、模型、依赖、构建和日志均在 Git 忽略的 `sim/` 下，不上传仓库。
应用源码位于 `src/PX4_Control/px4_web_control/`。操作、接口、断联策略及测试见
[PX4 网页仿真说明](docs/PX4_WEB_SIM.md)。

网页只提供原有定点遥控：起飞悬停、按键移动、目标坐标、悬停和降落；需要有效定位。

实机侧另有机载控制链：Orin 上运行 USB-C MAVLink `onboard` 和独立 `watchdog`，
地面网页仍用 `px4_web.sh`。首次准备和启动方式见
[PX4 实机机载控制链](docs/PX4_REAL_FLIGHT.md)：

```bash
./src/PX4_Control/tools/setup_px4_flight.sh       # ROS 2 + pymavlink，不装 Gazebo
./scripts/px4_flight.sh start --read-only  # 先查看 USB MAVLink 遥测，飞行指令禁用
./scripts/px4_flight.sh status
```

## 工作空间搬迁

2026-11-27 工作空间已整体移动到 `~/DDD/UAL-planner`，包括 `.git`、未提交修改、
`data/` 和 `.venv-yolo/`。旧地址 `~/UAL-planner` 是指向新位置的兼容软链接。
新终端建议直接进入实际目录：

```bash
cd ~/DDD/UAL-planner
source install/jazzy/setup.bash
./scripts/play_scene_water.sh
```

源码、launch 和验证脚本通过自身位置或 ROS 包索引寻找资源；构建／播放脚本使用
物理路径，因此通过旧地址软链接调用也不会生成第二套 CMake 路径。
VS Code 本机设置已使用 `${workspaceFolder}`，建议重新打开新目录。
检测启动继续使用 `detector_python:="$PWD/.venv-yolo/bin/python"`。

将来再次搬迁时，整体移动仓库并保留隐藏文件；不要仅复制 `src/` 或只重新 clone，
否则本地未提交修改、被 Git 忽略的数据和虚拟环境不会随之恢复。
先停止节点并退出虚拟环境，在新位置使用全新的 `build/`、`install/`、`log/` 构建，
然后在新终端 source 新的 setup。旧构建目录含绝对路径及安装软链接，不能直接沿用。
Python 虚拟环境的激活脚本和命令入口也包含路径；一般应重建环境。
本次在同一机器、同一 Python 下重新生成环境配置／激活脚本并修复命令入口，保留依赖，
再验证模型加载及链路。用户目录下的 `~/.cache/ual_planner/models/` 无需移动。

本次旧构建产物、虚拟环境启动脚本及工作区差异备份在
`~/.cache/ual_planner/20261127-relocate-k2axwmbi/`，迁移清单为其中的 `migration.json`。
为避免重新下载，固定版本 SAM3 源码已复制到用户缓存 `~/.cache/ual_planner/sources/`，
新构建复用源码并重新编译，不再引用旧 `ws_ual` 工作空间的源码路径。
普通 `./tools/build_jazzy.sh` 可继续增量构建；彻底清空构建目录后，CMake 默认重新获取依赖源码。
迁移后五包重建、94 项 CTest、模型加载及实帧检测／EGO／RViz 检查通过，报告见
`data/validation_relocation_20261127/detection_frame.json`。

## 标定与时间匹配

先编辑 [config/scene_water.yaml](config/scene_water.yaml) 中的 `mask_voxels`：

1. 填入真实 `lidar_frame`、`camera_optical_frame` 与 **LiDAR→相机光学系** 的 `lidar_to_camera`。
   光学系为 X 右、Y 下、Z 前；镜头同向不能证明两个坐标系旋转为单位矩阵。
2. 提供与原始图像分辨率一致的 CameraInfo，或填写 `image_width/height`、`camera_matrix`、
   `distortion_model`、`distortion`。原始畸变图与校正图需要各自对应的标定，不能混用。
3. 正式标定核验后将 `calibration_confirmed` 设为 `true`。默认历史配置保持 `false`，
   节点会明确提示并暂停相机选点（检测框和实例掩码均需要几何）；不能只改开关视为完成标定。

按用户 2026-10-28 要求，另提供显式近似配置
[scene_water_approximate.yaml](config/scene_water_approximate.yaml)：
以海康 MV-CA013-20GC 的 `1280×1024`、`4.8 μm` 像元为参考，假设 6 mm 镜头，
推导 `fx=fy=1250`、`cx=640`、`cy=512`，暂忽略畸变。
这不是厂家发布的通用标定 K，也未确认本包实际相机/镜头型号。
[厂家规格书](https://www.rmaelectronics.com/content/HikRobot/CameraDatasheets/GiGeAreaScan/511095_Data%20Sheet.pdf)
支持传感器规格，焦距与主点等仍是联调假设。
外参按原点重合、共同俯视和零额外相对偏航处理，光学轴转换为
`x_camera=-y_lidar, y_camera=-z_lidar, z_camera=x_lidar`，不能直接用单位旋转。
该配置仅启用 `allow_approximate_calibration`，`calibration_confirmed` 仍为 `false`。

消息头不被重写；相机图像 frame_id 为空时依靠显式标定目标系解释，不伪造 TF。
若有 CameraInfo，其 frame、图像尺寸、ROI/binning 必须符合当前标定，不会自动缩放检测/掩码图像。
当前支持 `plumb_bob` 和 `rational_polynomial`；鱼眼模型需另行适配。
相机投影仍在原始雷达坐标处理；选点后由 `world_config` 指定的位姿源转换到固定世界系。

检测/分割结果携带原始图像采集时间。节点保留最多 800 帧点云，为延迟结果匹配
`sync_slop=0.2 s` 内的点云；找不到就跳过，不拿最新点云凑配。Scene_Water 图像与 bag
时间轴历史上存在偏差，应核对各传感器 **header** 的共同时间基准；缓存不能修复时钟偏移。
RViz 默认保留最近一次匹配结果直到下次更新，这是一帧历史观测，不是当前时刻跟踪或融合地图。

## 启动

### 本机已转换数据：直接看图像与点云

2026-10-28 已将可读的 Noetic 恢复版转换为 ROS 2 SQLite3：
`data/Scene_Water_20260805_013651_ros2_jazzy`（相对于仓库根目录）。
时长约 353.63 秒，含 2797 帧 `1280×1024` 原始 BGR 图像、原压缩图像、
3777 帧标准点云，以及全部原 IMU/里程计消息；输出约 13 GiB。
原始 `.bag` 文件全部保留。两份 5.2 GB 备份的索引仍损坏，本次转换来源是 2.8 GB 恢复版。

无需编译算法或启动检测/分割模型，直接运行：

```bash
cd ~/DDD/UAL-planner
./scripts/play_scene_water.sh
```

脚本会自动加载 Jazzy；实现位于仓库 `scripts/play_scene_water.sh`，也可以从任意目录直接执行。
例如 `./scripts/play_scene_water.sh loop:=false` 单次播放、`./scripts/play_scene_water.sh rate:=0.5` 半速播放。
默认循环播放，并打开 RViz 的 `Camera image` 和 `LiDAR` 显示。
使用 `loop:=false` 播放一次，或 `start_offset:=45` 跳过开头 45 秒。
只回放、不打开 RViz 时添加 `start_rviz:=false`。
该入口不会下载模型、要求相机标定或启动检测/分割算法。

也可单独回放：

```bash
ros2 bag play "$PWD/data/Scene_Water_20260805_013651_ros2_jazzy" --clock
```

新包已经包含 `/left_camera/image` 和 `/livox/lidar/points`。
后续启动算法的 Scene_Water 入口时，必须添加
`start_image_adapter:=false start_livox_adapter:=false`，避免重复发布原图或误把 PointCloud2 当 CustomMsg。
转换脚本为 `src/Pointcloud_Voxels/tools/convert_scene_water_bag.py`，本机使用独立环境
`/home/crl/.cache/ual-bag-convert-venv`（rosbags 0.11.9，复用系统 OpenCV）；不依赖 ROS 1。
源时间戳和 frame 均未改写，原图的空 frame_id 和原始时间基准差异仍保留。
逐话题计数与像素校验记录见输出目录内的 `conversion_report.json`。

### 算法链路

默认启动检测节点 `ship_detector` 和选点节点 `mask_voxels`。Scene_Water 原始 bag
若只有压缩图像和 Livox CustomMsg，保留适配器（默认）：

```bash
source install/jazzy/setup.bash
ros2 launch pointcloud_voxels scene_water.launch.py \
  detector_python:="$PWD/.venv-yolo/bin/python"
# 另一终端（路径须指向实际 ROS 2 bag，不是旧 Noetic .bag）：
ros2 bag play /absolute/path/to/ros2_bag
```

对本机已转换包（已含 `/left_camera/image` 和 `/livox/lidar/points`）用近似几何联调：

```bash
source install/jazzy/setup.bash
ros2 launch pointcloud_voxels scene_water.launch.py \
  start_image_adapter:=false start_livox_adapter:=false \
  geometry_config:="$PWD/config/scene_water_approximate.yaml" \
  detector_python:="$PWD/.venv-yolo/bin/python"
# 另一终端只播放数据，复用上面的算法 RViz：
./scripts/play_scene_water.sh start_rviz:=false
```

检测框只在原图像素坐标中定义；投影、时间匹配和三维栅格与原掩码路径完全相同。
`config/detector.yaml` 控制权重、类别、阈值、输入尺寸、设备与标注图；
`config/pointcloud_voxels.yaml` 控制选最大/全部目标、ID/类别筛选和体素。
RViz 的 `Vehicle detections` 显示 `/ship/detections_image`。

切回实例分割模型（兼容路径）：

```bash
ros2 launch pointcloud_voxels scene_water.launch.py \
  selection_mode:=mask start_segmentation:=true start_detection:=false \
  start_image_adapter:=false start_livox_adapter:=false \
  geometry_config:="$PWD/config/scene_water_approximate.yaml"
```

外部节点已生成 `DetectionResult` 时添加 `start_detection:=false` 并发布到
`/ship/detections`；外部节点已生成相同掩码消息时添加 `start_segmentation:=false`。
使用 TorchAO 掩码回退则添加 `segmentation_executable:=seg.py`。

Scene_Water 的图像/点云发布端为 Reliable；该配置的订阅也使用 Reliable，
避免大型消息分片及单帧测试丢失。其他设备默认保留 Best Effort，可通过
`ship_detector.image_reliability`、`sam3_segmentation.image_reliability`、
`mask_voxels.pointcloud_reliability` 显式设置。

已有原始 Image 和标准 PointCloud2 话题时，用通用入口并选择自己的设备配置：

```bash
ros2 launch pointcloud_voxels mask_voxels.launch.py \
  sensor_config:=/absolute/path/to/device.yaml
```

单独对比原 ws_ual 的纯雷达聚类选点，不需要相机标定或检测模型：

```bash
ros2 launch pointcloud_voxels cluster_bbox.launch.py
```

这个入口消费已发布的标准 PointCloud2，不启动适配器、检测或分割。对原始 Scene_Water bag 可运行：

```bash
ros2 launch pointcloud_voxels scene_water.launch.py \
  selection_mode:=cluster start_detection:=false start_segmentation:=false
```

`selection_mode:=bbox` 仍作为 `cluster` 的历史别名保留。

历史完整融合链路位于 `src/Pointcloud_Voxels/launch/`，仍可通过 `d1.launch.py`、`avia.launch.py`、`hil_sim.launch.py`、
`ual_planner.launch.py` 使用，例如 `ros2 launch pointcloud_voxels d1.launch.py`。
它们保留原有投影/实例图/Landing 行为，独立于新的检测栅格入口。

## 路径规划

### 默认 EGO-Planner 优化核心

2026-11-27 起默认 `planner_backend:=ego`，按本轮要求保留点云回放与 RViz 展示。
使用 [官方单机 EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) 的
B-spline / Rebound / L-BFGS 源码，固定版本
`bfda51284c8c1b476043255a8145ef925a3778a5`，随本仓库编译成 Python 扩展。
[来源及适配说明](src/Pointcloud_Voxels/vendor/ego_planner/NOTICE.md) 和上游许可证一并保留。
不依赖 `/home/crl/ego-planner`、ROS 1 或运行时网络下载。

这是原版单机优化核心的静态点云适配，不是整套 EGO-Swarm ROS 2 FSM。
当前已用里程计将单帧点云变换到固定起飞世界系，并以采集时刻的 LiDAR 世界位置为起点。
完整飞行 FSM、跨帧占用融合与该规划器到飞控的闭环接入仍属于后续工作。

```bash
./tools/build_jazzy.sh
source install/jazzy/setup.bash
# 原有 scene_water / mask_voxels / cluster_bbox 启动命令默认启用 EGO。
# 显式指定或切回旧 A* 对照：
ros2 launch pointcloud_voxels scene_water.launch.py planner_backend:=ego
ros2 launch pointcloud_voxels scene_water.launch.py planner_backend:=astar
```

构建新增依赖 `libeigen3-dev`、`pybind11-dev`、`python3-dev` 和
`trajectory_msgs`，已写入安装脚本／包依赖。缺少编译扩展时启动明确报错，
不会自动切回 A*。`start_path_planner:=false` 仍可关闭规划。

### 目标点与局部路径

`ship_path_planner` 订阅 `/ship/points`、`/ship/bbox_target` 和
`/ship/world_cloud`、`/ship/planning_pose`：

1. 目标点 = 维护的点云 3D bbox 中心（可选 `target_offset`）；没有 bbox target 时
   回退到选中点云的三维 AABB 中心。有当前检测时取当前选中目标对应的 bbox；
   只有没有当前观测时才从保留 bbox 中按体积/置信度选一个。
2. 起点是该帧 LiDAR 在世界系中的位置；`start_point` 是随该位姿变换的雷达系偏移量。
   默认 `instance_selection: largest`，即一个目标；设为 `all` 时在当前观测中按
   `bbox_target_selection` 选最大体积或最高置信度的 bbox。
3. 其他 LiDAR 点作为障碍；选中目标点云 AABB 加 `target_exclusion_margin` 后从障碍中排除，
   避免把目标船体自身当成不可达障碍。
4. 在起点/目标包围盒加边距的占用网格上做 EGO Rebound 优化，默认分辨率 1 m、
   障碍膨胀 0.5 m。A* 仅为 Rebound 提供避障引导；发布的是优化后的三次 B-spline。
   起终点精确固定，起终点速度／加速度为零；逐段 Bezier 凸包细分校验完整曲线，
   再统一拉伸时间，使全曲线欧氏速度／加速度不超过配置上限。
   显式选 `astar` 时才使用旧折线规划，不生成定时轨迹。
5. 输出统一在固定 `takeoff` 世界系，保留采集时间；不直接发布飞控指令。

失败时仍发布目标/bbox 标记和空路径，状态包括 `empty_target_cloud`、
`no_start_pose`、`no_obstacle_cloud`、`no_path` 或 `blocked: ...`。参数在
[config/pointcloud_voxels.yaml](config/pointcloud_voxels.yaml) 的 `ship_path_planner` 段：
`start_point`、`target_offset`、`resolution`、`obstacle_inflation`、`margin_xy/z`、
`max_grid_cells` 等。EGO 专用参数包括 `ego_max_velocity`（默认 2 m/s）、
`ego_max_acceleration`（2 m/s²）、`ego_control_point_distance`（1 m）、
`ego_clearance`（0.5 m）、`ego_sample_period`（0.1 s）。单次最多 250 个控制点区间、
20000 个输出采样，原生地图最多 200 万格（配置默认 20 万格）。
`/ship/trajectory` 的 header 保留观测时间，采样时间为相对起点的 `time_from_start`；
它用于检查和展示，不是按当前时钟发送的飞控命令。失败会同时清空 Path 和定时轨迹。

RViz 的 `Point-cloud bbox (maintained)` 显示 `/ship/bboxes` 的 3D OBB 和
尺寸/置信度标签；`Planned path` 显示 `/ship/path`；`Path target and selected AABB`
显示 `/ship/path_markers`（绿色起点、红色目标、选中点云 AABB、青色路径线、状态文字）。
路径规划随检测结果重复触发；`start_path_planner:=false` 可关闭。

规划地图沿用单帧观测策略：ROI 外的点不参与，未观测格按空闲处理，目标 AABB 和
起终点邻域按既有配置清除。目标中心位于物体内部，因此这是局部轨迹演示，
不代表可直接飞行的安全降落轨迹；bbox 已补偿机体运动，但不估计目标自身的速度。

## 验证与交接

2026-11-28 固定世界系更新：`pointcloud_voxels` 构建通过，包内 CTest 汇总 **95 项，0 错误／失败／跳过**。
覆盖机体平移/转向后体素和 bbox 保持固定、历史位姿插值、NED/GPS 适配、缺失位姿等待、
重设原点清理、世界系负坐标规划、同帧障碍/起点匹配，以及规划窗口与固定格点对齐。
水面包第 300 秒的实际检测→体素→EGO→RViz 通过：925 个选中点、7639 个世界系障碍点，
399 个轨迹采样点、约 50.53 m 路径；点云和路径均为 `takeoff`，起点与采集位姿一致。
报告为 [detection_frame.json](data/validation_world_fixed_grid_20261128/detection_frame.json)。
该验证临时使用船舶类别和已有近似标定，默认车辆类别未改，不代表 VINS 已部署或标定精度验收。

2026-11-27 EGO 实帧联调：水面包第 300 秒，临时设置船舶类别（仓库默认仍是车辆），
近似几何下生成 399 个采样点、50.64 m 路径、39.79 s 轨迹；采样最大速度 1.68 m/s、
加速度 0.91 m/s²，末端等于维护的 bbox 中心，RViz 已订阅路径和 bbox。
规划日志约 2.4 ms；这是该单帧数据，不能作为复杂场景／实时性能指标。
报告在 `data/validation_ego_20261127/detection_frame.json`（Git 忽略），
不据此宣称车辆检测或闭环飞行验收。

本轮五包 Jazzy 构建通过，CTest 汇总 **94 项，0 错误／失败／跳过**。
新增 EGO 数值测试及 ROS 轨迹检查覆盖绕障、终段障碍、无解、精确端点、动力学上限、
零距离／竖直路径、参数边界、时间／坐标系拒绝和失败清空；旧 A* 可显式切换。


```bash
source install/jazzy/setup.bash
python3 -m unittest discover -s tests -v
git diff --check
```

构建后可运行包含真实 ROS 2 消息/DDS 测试的 CTest：

```bash
source install/jazzy/setup.bash
colcon --log-base log/jazzy test --build-base build/jazzy --install-base install/jazzy \
  --return-code-on-test-failure
colcon test-result --test-result-base build/jazzy --verbose
```

`tests/integration/verify_detection_pipeline.py --report-dir data/<new-directory>` 会从转换包选一帧
真实图像和相同采集时刻点云，启动检测、选点、路径规划和 RViz，检查检测消息、选中点云、
体素、标注图、路径端点、路径 Marker 和 RViz 的 `/ship/path` 订阅；
默认使用近似几何、本机 `.venv-yolo` 和已校验权重，既有报告不会覆盖。
该脚本要求选定帧确实含目标并生成非空路径。车辆模式需要通过 `--bag` 和
`--start-offset` 指定含车辆的同步数据；直接使用默认水面第 300 秒会因无车辆而无法通过。
本机本次结果保存在
[detection_frame.json](data/validation_point_bbox_20261028/detection_frame.json)
（`data/` 被 Git 忽略）。`tests/integration/verify_scene_water_pipeline.py` 仍用于 SAM3 掩码兼容路径。

2026-10-28 的五包 Jazzy 构建通过，CTest 汇总86项、零错误/失败/跳过。
新增 7 项点云 bbox 生成/维护测试，覆盖投影聚类、PCA/AABB、法向高度、低置信度不更新、
高置信度替换、跨帧保留/超时、不同区域/类别新 ID 和最大数量限制。
转换数据的完整计数和2797帧像素校验、回放、安装启动均已验证。

历史船舶模式／A* 的真实单帧检测+点云 bbox+规划链路：第300秒图像 → YOLO11n-OBB 1个 `ship`（0.284）→
925点 → 466体素（蓝283/绿94/红89）→ 点云 3D bbox `ID1`，尺寸约
`32.9 × 4.1 × 5.8 m`、883点，中心 `(49.9235, 8.1008, 2.4482)` →
2个路径点、路径长 50.64 m，规划耗时约 123 ms。点云/bbox/目标/路径时间戳与图像一致，
路径终点等于点云 bbox 中心；RViz 已订阅 `/ship/path` 和 `/ship/bboxes`。
该帧路径近似直线，说明当前目标 AABB 排除策略下没有更明显的绕行；
单帧结果不代表复杂场景避障效果。
首次调用的观测结果延迟约1.6秒（CPU，含模型/launch/RViz 启动），
单帧推理在预热后约0.04秒，路径规划约0.1秒；这些都不是全 bag 精度、实时性或安全认证结论。

SAM3 兼容路径的旧证据仍保留：1个实例掩码 →1145点 →645体素，CPU Q4_0 延迟约30.26秒。
这些都只是接口/数值链路验证，不代表识别精度、安全降落面或正式标定通过。
详细状态、未验证项与后续工作见 [docs/PROJECT_STATE.md](docs/PROJECT_STATE.md)，
架构决定见 [docs/DECISIONS.md](docs/DECISIONS.md)。
