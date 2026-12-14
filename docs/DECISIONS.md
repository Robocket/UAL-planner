# master 架构决定

更新日期：2026-10-28。维护范围：master 本次集成与回放。
visual-only 的历史 D01–D17 保留在原分支，不被本文件改写。

## M01：ws_ual 三维栅格集成到 master，默认由实例掩码选点

- 状态：用户 2026-10-26 明确要求；代码已实现并验证。2026-10-28 后默认模式由 M05 改为检测框。
- 算法来源：本机 ws_ual 点云聚类/最大框区域三维体素；移植纯数值核心与 Jazzy 包装。
- 掩码来源：采用 visual-only 使用的原图实例 ID 图。核查 master 已含相同生成实现，
  直接复用，不合并纯视觉分支删除历史雷达包等无关改动。
- 默认空间筛选以真实像素掩码为准，零标签及孔洞排除；原最大 bbox 只作显式独立对照。
- 船体栅格按六个面的空面数分类：绿 `==4`，红 `>=5`，蓝为其余；保持此前颜色与透明度。
  这是占用启发式，不声称可靠识别真实船角或安全降落面。
- 掩码和点云必须按采集时间匹配；点云输出沿用原 frame，标定未经确认时明确阻止掩码选点。
  不伪造 frame/time、补世界坐标或新增跟踪/控制。

## M02：根目录维护 launch/config/rviz，移除 Bringup 包

- 状态：沿用用户此前“对应文件直接放仓库主目录对应文件夹”的要求，本轮执行。
- 算法包在 `src/` 并列。原 Bringup 启动文件迁入根目录 `launch/`，删除其包构建入口。
  `pointcloud_voxels` 在安装时收集根目录三类资源，支持源码路径和安装包两种启动入口。
- 默认 Scene_Water 入口启动掩码栅格链路，保留图像/Livox 消息适配。
  历史 D1/Avia/HIL 全链路入口保持可选，不因新默认流程删除原算法实现。
- 只面向 ROS 2 Jazzy，不新增 Noetic 包装。模型、bag、缓存、凭据及机器环境不纳入集成。

## M03：旧 bag 转为 Jazzy 标准消息并内置可显示图像

- 状态：2026-10-28 用户要求，已执行转换及原生回放/图像订阅验证。
- 可读恢复版输出 SQLite3/CDR，保留四个原始文件；损坏备份不重复转换或静默忽略。
- 标准点云统一输出 `/livox/lidar/points`，原 JPEG 和新增 `/left_camera/image` 同时保留，
  以增加磁盘占用换取直接回放显示、无需额外图像解码节点。原 header/frame/时间不重写。
- 根目录增加独立播放/RViz 入口，不依赖未构建的算法包，不启动模型或推断。
  Snap 环境的 GTK/GIO 干扰只在 RViz 子进程局部处理，不改系统库。
- 这只验证数据完整性与回放显示，不代表融合标定或算法精度已通过；证据见项目状态和 bag 报告。

## M04：用户授权近似内外参联调，保留正式标定状态

- 状态：2026-10-28 用户说明本机无相机内参，要求参考海康通用型号，允许相机/雷达近似共点、共同朝地面。
- 查到的是 MV-CA013-20GC 厂家传感器规格，不是其任意镜头的通用 K。
  临时采用4.8 μm像元、1280×1024、假设6 mm镜头的 K（fx/fy1250、cx640、cy512），畸变暂零。
- 共点同向仍须做坐标轴转换，暂采用光学坐标 `(-y_lidar,-z_lidar,x_lidar)`，并假设没有额外相对偏航。
  新增独立近似配置和 `geometry_config` 覆盖入口，严格配置及 `calibration_confirmed=false` 保留。
  只有显式 `allow_approximate_calibration` 才启用临时几何，不把联调输出称为标定通过。
- 当时已构建五包、CTest 52项零失败、原生消息/历史启动验证和真实单帧非空掩码选点/体素输出通过。
  单帧结果不能代表识别精度、全场景效果或安全降落面；没有新增训练或替换模型。

## M05：默认检测模型换成 visual-only 的 YOLO11n-OBB，保留实例掩码兼容

- 状态：2026-10-28 用户要求将 master 的实例分割模型换成 visual-only 使用的目标检测模型，
  算法需兼容两种模型，并以 bbox 内点云特征作为主要输入。已实现、构建并通过真实单帧验证。
- 模型：visual-only 已验收的 YOLO11n-OBB / DOTA `ship`，权重
  `b62898eb...aa9f3a32`（5,795,654 B），由显式脚本下载到
  `~/.cache/ual_planner/models/`，不入库、不自动下载。
- 输出：新增 `ins_seg/DetectionResult`，每个目标携带原图像素四点多边形、类别、置信度。
  OBB 保留旋转四边形；水平检测展开为轴对齐四边形；不生成/外接填充实例 ID 图。
- 算法：`selection_mode:=detection` 为默认，只选择图像边界内且落在多边形内的点；
  `mask` 继续使用真实 32SC1 实例像素；`cluster` 保留纯雷达 PCA 框诊断。
  三者共用相机投影、点云时间匹配、三维体素分类、`/ship/points` 和 RViz 输出。
- 依赖：Ultralytics/PyTorch 不进入 ROS 构建；launch 的 `detector_python` 指定独立解释器。
  Jazzy `cv_bridge` 需要 NumPy 1.x 和 OpenCV 4.x，安装说明已固定版本。
- 权重/阈值/类别在 `config/detector.yaml`；检测选择与体素在
  `config/pointcloud_voxels.yaml`；未新增训练、跟踪或安全面判定。
- 验证：五包构建、CTest 65项零失败；真实 Scene_Water 第300秒单帧得到1个 `ship`
  (0.284) → 925点 → 466体素（蓝283/绿94/红89），检测/点云/标注图时间与尺寸一致。
  单帧接口通过不代表识别精度、正式标定或实时性验收。

## M06：bbox 中心为目标点，采用自写 3D A* 而非直接接 EGO-Planner

- 状态：2026-10-28 用户要求在检测 bbox 中心做路径规划并可视化；优先评估 EGO-Planner，
  复杂则使用简单规划。已实现并在真实单帧 + RViz 中验证。
- EGO-Planner 评估：本机 `/home/crl/ego-planner` 是 ROS 1 catkin 工程，
  依赖 `roscpp`、`quadrotor_msgs`、catkin devel，不能直接链接 ROS 2 Jazzy；
  官方 ROS 2 版本在 ego-planner-swarm 的 `ros2_version` 分支，本工作区没有源码。
  完整接入还需要局部地图/里程计/FSM、世界坐标系、目标接口和独立构建验证。
  当前链路没有世界系里程计/TF，只有 LiDAR 系点云，因此不直接接 EGO-Planner。
- 目标：`/ship/points`（bbox 内点云）的三维 AABB 中心，支持 `target_offset`；
  起点默认 `[0,0,0]`（LiDAR 原点），支持 `start_point`，没有接入闭环里程计。
- 规划：障碍来自 `/livox/lidar/points`，目标 AABB 加边距后从障碍中排除；
  26 邻域 A*，默认 1 m 网格、0.5 m 膨胀，之后做视线可达折线简化。
  输出 `/ship/target`、`/ship/path`、`/ship/path_markers`、
  `/ship/path_status`，保持在原始点云 frame。
- RViz：`ship_voxels.rviz` 增加 `Planned path` 和 `Path target and bbox`；
  绿色起点、红色目标、黄色目标 AABB、青色路径线、状态文字。
- 失败语义：空目标、无匹配障碍点云、无路径或规划异常都发布空路径与状态，
  不伪造一条不可达/未校验的路径。
- 验证：五包构建、CTest 77项零失败；真实第300秒单帧得到目标
  `(49.92,7.94,1.93)`、2个路径点、50.59 m，规划约141 ms，
  RViz 确实订阅 `/ship/path`。该帧路径近似直线，不能证明复杂场景避障效果。
- 边界：这是传感器系局部路径演示，不是 EGO-Planner 的动力学优化、避障安全认证、
  闭环控制或真实世界坐标轨迹。
- 注：M07 将目标从选中点云 AABB 中心改为维护的点云 3D bbox 中心；本条 AABB 数字是历史记录。

## M07：维护的是点云 3D bbox，不是图像 bbox

- 状态：2026-10-28 用户先要求 bbox 持续化，后明确“不是图像中的而是点云中的”，
  并要求参考 `~/ws_crl` 的 bbox 生成逻辑。本机不存在该目录，改用可用的同类实现
  `/home/crl/ws_ual/src/pointcloud_cluster_bbox/scripts/pointcloud_cluster_bbox.py`。
- 生成：`pointcloud_voxels/bbox.py` 对选中 3D 点投影到 `xy/xz/yz`（默认 `yz`），
  体素化后按欧氏连通聚类，对主簇做 PCA 有向矩形，再沿法向取点云 min/max，形成 8 角点
  3D OBB、中心、长/宽/高和点数。无有效簇时可回退整体 AABB。
- 维护：`PointCloudBBoxTracker` 在 3D LiDAR 坐标中匹配；同类别且 3D AABB IoU 或中心
  距离命中时，只有新置信度严格更高才替换 bbox 几何/置信度，否则保留旧 3D bbox。
  连续 `bbox_timeout_sec` 未匹配才过期；稳定 `track_id`，最多 `max_bboxes` 个。
- 集成：`mask_voxels` 在检测选点后按实例生成 bbox，发布
  `/ship/bboxes`（8 角点 OBB + 尺寸/置信度/点数标签）和
  `/ship/bbox_target`（当前选中观测对应 bbox 的中心；无当前观测时按体积/置信度选择）。
  图像检测框只作为 ROI，
  图像端不再维护 bbox，`yolo_detector.py` 恢复每帧原始检测。
- 路径：`ship_path_planner` 优先使用与点云同时间戳的 `/ship/bbox_target`；
  没有时回退到选中点云 AABB 中心。因此路径目标是点云 3D bbox 中心。
- 参数：`bbox_projection_plane`、`bbox_voxel_size`、`bbox_cluster_tolerance`、
  `bbox_min_cluster_points`、`bbox_min_box_size`、`bbox_min_height`、
  `bbox_confidence_margin`、`bbox_match_iou`、`bbox_match_center_ratio`、
  `bbox_timeout_sec`、`max_bboxes`、`bbox_target_selection`，位于
  [config/pointcloud_voxels.yaml](../config/pointcloud_voxels.yaml) 的 `mask_voxels` 段。
- 界面：RViz 增加 `Point-cloud bbox (maintained)` 显示 `/ship/bboxes`；
  路径目标显示点云 bbox 中心，不再使用图像 bbox 中心。
- 验证：CTest 86项零失败；新增 7 项 bbox 生成/维护纯测试、原生检测 bbox 输出断言和
  bbox 目标优先路径测试。
  真实第300秒单帧：点云 3D bbox 目标 `(49.9235,8.1008,2.4482)`，
  路径 2 点、50.64 m；`/ship/bbox_target` 与点云同时戳，路径终点与 bbox 中心一致，
  `/ship/bboxes` 含 `ship_point_bbox`/`ship_point_bbox_labels`。
- 边界：3D bbox 来自当前可见点云的主簇，不是完整船体 CAD/真值；遮挡、稀疏、背景点和
  投影面选择会影响中心/尺寸。持续化没有运动补偿；相机/目标移动时只有更高置信度观测
  才能更新 bbox。不是跟踪、世界坐标、安全降落面或 EGO-Planner 等价实现。

## M08：默认使用 EGO-Planner 优化核心，保留回放接口

- 状态：2026-11-27 用户确认“替换规划算法，保留当前回放和 RViz 展示”。本条替代
  M06 中“不接 EGO”的当前实现结论；M06/M07 的测试数据保留为历史记录。
- 采用原单机 EGO 的 B-spline、Rebound 和 L-BFGS 源码，固定版本并保留 GPL-3.0 许可。
  去除 ROS 1 参数／计时依赖，提供单帧占用地图和有界引导搜索适配，Jazzy 原生编译。
  这是算法核心移植，不是 EGO-Swarm 的 ROS 2 FSM 或闭环轨迹服务器。
- 默认 `ego`；显式 `planner_backend:=astar` 可对照，EGO 失败不会偷偷返回 A* 路径。
  Path、bbox、frame、采集时间保持兼容；新增带相对时间和导数的 `/ship/trajectory`。
- 原版仅检查邻近 2/3 路段的逻辑扩展到整条曲线；发布前采用逐段 Bezier 凸包细分检查。
  起终点固定，速度／加速度为零，统一时间缩放满足欧氏速度和加速度控制点凸包上界。
- 未观测区域、目标排除及起终点邻域清除仍为演示策略，没有新增里程计、世界 TF 或飞控。
  实帧使用临时船舶类别配置验证已有水面数据；默认车辆类别不回退。

## M09：固定起飞世界系体素，位姿源与栅格解耦

- 状态：2026-11-28 用户要求体素固定在以起飞点为原点的世界系，并确认旧水面包姿态为 NED，
  后续使用 VINS 代替 GPS。本条替代此前“保留 LiDAR 系、无运动补偿”的当前实现约束。
- 相机投影与 ROI 裁剪保留在传感器系；随后按点云采集时间插值位置/姿态，应用 LiDAR 到
  位姿机体的外参，统一输出 `takeoff` 世界系中的点云、bbox、体素、规划起点和轨迹。
  `floor(p / size)` 固定体素格点；EGO/A* 局部地图下边界也对齐到同一原点的分辨率整数倍。
- 米制 `Odometry` 是主接口。`vins_world.yaml` 是待填实际话题、frame、外参的模板；旧包的
  经纬度高度、NED/FRD 由 `odometry_adapter.py` 独立转换为局部 ENU，VINS 不依赖 GPS 转换。
  旧包原点固定为首条记录位置，偏移回放与循环不改变它；没有起飞事件，不能推断精确起飞时刻。
- 原点可在启动时固定或在起飞前通过 `set_takeoff_origin` 服务设置；重设清理旧点云、体素、bbox
  和规划输入。缺失/过期位姿不回退到单位变换或最新位姿；延迟检测使用历史采集位姿。
- RViz 固定帧为 `takeoff`，显示世界系障碍点云；显式 `sensor_frame.yaml` 加
  `ship_voxels_sensor.rviz` 可对照历史传感器系。旧单帧掩码验证显式选择这一模式。
- 合成双帧验证静止物体在机体平移/转向后具有相同世界点坐标、体素中心和维护 bbox。
  真实水面第 300 秒已贯通世界系点云与 EGO/RViz；临时船舶检测配置仅在忽略的验证目录中。
  仍没有跨帧占用概率融合、VINS 回环坐标跳变修正、逐点去畸变或规划闭环飞控。

## M10：Docker 部署与源码实时挂载

本节记录 2026-12-04 的历史部署验证，当前部署范围与文件位置已由 M11 替代。

- 状态：2026-12-04 用户要求先提交当前工作，再提供跨设备部署与工作区改动同步。
  既有世界系体素、PX4 网页操控和机载应急已提交并推送为 `71fd878`。
- 使用 ROS 2 Jazzy 的 `ground`、`planner`、`sim` 镜像阶段，提供开发容器、地面网页、
  完整仿真以及独立机载/监测服务入口。通过 `scripts/docker.sh` 定位当前仓库，不写死宿主路径。
- 工作区 bind mount 实时可见，静态网页刷新加载；运行中的 Python 服务需重启，C++/消息需
  增量构建。保存源码不自动重启飞控相关进程。编译缓存与仿真依赖置于忽略的
  `.docker-data/`，与原生 `sim/`、`build/` 等隔离，也不进入镜像构建上下文。
- Linux host 网络与 IPC 保持 DDS 本机/局域网通信；进程使用宿主 UID/GID，不挂 Docker
  socket、宿主 PID 或 privileged 权限。单个仿真子进程失败只降级健康状态，保留其余进程
  完成机载应急或 PX4 原生 Offboard 失联处置，显式停止容器才清理全部所属进程组。
- 从零部署补齐了 Git 下载重试/空子模块恢复、首启 x500 参数覆盖顺序、HTTP TIME_WAIT
  端口重用及 GStreamer 插件构建依赖。原生启动脚本也可复用这些修正。
- Linux x86_64 验证：五包构建与 110 项 ROS 测试、45 项网页/应急/进程管理测试通过；
  工作区新建/修改/删除文件通过容器 HTTP 实时验证，六种屏幕尺寸的 10 组检查通过。
  容器飞行 13 项检查通过；终止网页发布进程后独立返航、重连接管与本地服务等 8 项应急检查通过。
  ARM64、GPU、Windows/macOS Docker Desktop 及真实飞控部署尚未验证。

## M11：仓库外维护 Orin NX 实飞算法部署

- 状态：2026-12-06 用户明确 Docker 不放在仓库内，部署目标为 Orin NX，算法只在实飞时开启，
  仿真不进入 Docker。本条替代 M10 的部署范围。
- Dockerfile、Compose、部署脚本和部署说明移到同级 `UAL-deploy/`；原仿真部署与容器缓存
  归档在该目录，当前算法部署位于 `UAL-deploy/orin-nx/`。Git 仅删除旧部署文件，不重写历史。
- 算法配置默认按手动开启实飞模式准备，不注册开机服务，不自动重启；保留工作区源码目录挂载。
  不在算法容器内安装或启动 PX4 SITL、Gazebo、网页控制或飞控执行器，机载应急保持独立。
- `ins_seg` 增加默认开启的 `INS_SEG_BUILD_SAM3` 构建选项；仅 YOLO 的部署关闭此项，
  保留消息接口与检测节点。SAM3 固定提交改用完整克隆，避免浅克隆缺少非分支顶端的提交。
- 本机 x86_64 CPU 镜像的四包构建通过，110 项 ROS/算法测试零失败，5 项部署入口与源码
  同步检查通过；原生 SAM3 开启构建也通过。源码在同一容器内新增、修改、删除均立即可见。
- Orin 的 SSH 地址、JetPack/L4T、GPU 兼容性和实际传感器标定须在目标设备上核实；
  M10 的 x86_64 仿真验证不能作为 Orin NX 或实飞验证结论。

## M12：实机改用 USB-C MAVLink 桥接

- 2026-12-09 用户要求基于 Orin 远程开发后的版本，将飞控桥接切换为 USB-C + MAVLink。
  保留远端已有提交；实机 `px4_flight.sh start` 默认使用 pymavlink，DDS 通过 `--transport dds` 显式选择。
- 网页仍发布域 84 的高级请求，独立 watchdog 和返起飞点悬停应急仍在机载执行。
  MAVLink 后端复用原 Controller，采用 NED 位置/yaw 设定点、COMMAND_LONG/ACK、心跳和新鲜度检查。
- USB 使用稳定 by-id 路径，执行器独占串口；不用 DDS Agent 或 px4_msgs，也不生成虚假的 `/fmu/*`。
  单独显示 USB 已连接与定位可用，未建立有效定位时不放行起飞/移动。
- MAVLink ODOMETRY 缺少 EKF 重置位移，因此定位重置/USB 重连后使旧起飞原点失效，
  复用已有应急降落动作。遥测断开停止旧位置设定点；物理链路断开后的最终处置仍依赖飞控失联保护。
- 增加只读模式：允许伴随机心跳和遥测频率请求，禁止全部飞行命令和位置设定点。
  Orin 上真实 USB 遥测、网页只读拒绝路径、73 项回归测试和页面布局检查通过。
  验证时飞控未解锁，飞行命令/设定点发送计数均为 0；未进行真实起飞、解锁或空中应急测试。
- 当前还缺少有效水平定位，VINS 注入与 EGO 轨迹执行仍未接入。详见 `PX4_REAL_FLIGHT.md`。

## M13：增加定高虚拟遥控器（历史，2026-12-11 已移除）

- 2026-12-09 用户要求在侧边栏新增虚拟遥控器页面，用于先验证不依赖水平定位的手动飞行。
- MAVLink 后端增加独立定高手动状态机，复用原有命令、遥测、权限和新鲜度检查。
  与位置/Offboard 控制互斥；双摇杆经 MANUAL_CONTROL 发送，未解锁和未主动上推前保持低油门。
- 机载端检查手动输入来源及失联降落参数，只读展示；`configure-rc --apply` 是显式参数配置入口。
  不绕过 PX4 起飞前检查，不注册开机自启，没有强制空中锁定。
- 浏览器松手/失焦/切页/短暂断开只回中；网页发布进程失联通过独立 watchdog 请求降落，
  本模式不尝试返起飞点。原位置控制页面的返原点悬停逻辑保留。
- 页面多指/布局、87 项回归测试与隔离 PTY/MAVLink/ROS 集成验证通过；真实飞控保持未解锁、
  只读运行，飞行命令、位置设定点、手动输入发送计数均为零。未做真实飞行验收。

## 验证边界

2026-10-28 用户进一步要求数据放仓库当前目录但不上传：实际数据统一置于根目录 `data/`，
整个目录加入 Git 忽略；只维护脚本与配置，不暂存数据。旧位置保留软链接兼容历史命令。

数值测试通过与代码架构完成不等于在线跑通、精度合格或安全面已验收。
本机已完成 Jazzy 构建、回放、RViz、检测/掩码选点、点云 3D bbox 维护及局部路径的实帧接口链路；
2026-12-04 的 Docker 构建有 110 项 ROS 测试零失败，另有 PX4 网页与应急验证，范围见 M10；
正式标定、识别精度、复杂场景避障和闭环控制验收仍待完成。
历史主功能集成为 `e2ec2c4` 并已推送到 `origin/master`；后续集成记录见 M08–M10。
用户要求以后提交包括推送。原有其他分支历史保持不变。


## 2026-12-11：按功能归位源码与启动入口

本次目录规则替代此前根目录 launch/apps/scripts 混放的安排。算法 launch 迁至
`src/Pointcloud_Voxels/launch/`；飞控实现、运行管理、网页和 launch 统一属于
`src/PX4_Control/`（ROS 包 `ual_px4_control`）。根目录 `scripts/` 只调用各包 launch，
旧的飞控 CLI 参数保持兼容。构建/安装位于 `tools/`，飞控依赖准备位于其包的 `tools/`，
模型下载与 bag 转换分别位于 `src/Instance_Seg/tools/`、`src/Pointcloud_Voxels/tools/`；
需要真实数据或仿真的验证程序位于 `tests/integration/`。上文旧路径为历史记录。
公共 `config/`、`rviz/` 和忽略的 `data/`、`sim/` 路径不变。


## 2026-12-11：只保留原定点遥控

按用户要求移除 M13 的页面、摇杆状态机、公开指令、MAVLink 手动输入发送与专用参数配置。
保留原 Controller 的起飞/悬停、位置设定点移动、目标坐标、降落、机载监测及返原点悬停。
历史说明不代表当前版本仍支持定高虚拟遥控；本次不向真实飞控写入参数。
