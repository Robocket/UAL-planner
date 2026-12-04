# Docker 部署与工作区同步

面向 **Linux Docker Engine + Compose v2 以上**，镜像使用 Ubuntu 24.04 / ROS 2 Jazzy。
支持按本机架构构建；当前实际验证平台为 Linux x86_64。ARM64 设备应在本机重新构建，
不要复制另一架构的编译缓存；ARM64 实机及 GPU 推理尚未验证。

## 快速开始

在新设备安装 Docker Engine 和 Compose，克隆仓库后执行，无需在宿主机安装 ROS：

```bash
git clone https://github.com/Robocket/UAL-planner.git
cd UAL-planner
./scripts/docker.sh up
./scripts/docker.sh compose logs -f dev  # 等待首次 ROS 编译完成
./scripts/docker.sh shell
# 容器内可执行 ros2、colcon，以及 README 中的回放/规划命令
```

脚本可从任意目录调用，挂载的是脚本所在仓库。容器内路径固定为
`/workspace/UAL-planner`，不包含某台机器的用户名或 `~/DDD` 路径。
容器执行程序时使用宿主用户的 UID/GID，生成文件可在宿主机编辑。
默认两个编译任务，可用 `UAL_BUILD_JOBS=4 ./scripts/docker.sh up` 调整。

## 修改怎样生效

工作区通过 [Docker bind mount](https://docs.docker.com/engine/storage/bind-mounts/)
直接挂载，保存、新建、删除文件都会立即反映在容器中，不需要 `docker cp` 或重新构建镜像。
这是**运行容器读取当前工作区**，镜像本身不会在保存文件时被重写。

| 修改内容 | 生效方式 |
| --- | --- |
| 网页 HTML / CSS / JS | 保存后刷新浏览器即可，网关每次从挂载文件读取 |
| Python 源码 | 文件立即同步；已经运行的进程需重新启动才加载新代码 |
| ROS 参数 YAML / launch / RViz | 文件立即同步；重新启动对应节点/launch 读取配置 |
| C++ / EGO 原生模块、消息定义、CMake | 执行下面的增量构建，再重启使用它的节点 |
| Dockerfile 或系统/Python 依赖 | 重建对应镜像或重新运行依赖安装脚本 |

```bash
./scripts/docker.sh rebuild --packages-select pointcloud_voxels
# 修改消息接口时构建所有依赖包：
./scripts/docker.sh rebuild
# 后端修改后，先结束飞行并确认落地锁定，再重启所用服务：
./scripts/docker.sh compose restart web   # 独立地面网页服务
# 或 ./scripts/docker.sh compose restart sim  # 整套仿真
```

ROS 使用 `--symlink-install`，Python 与已安装配置保持源码链接。新增安装项需重新构建。
不会在保存文件时自动重启机载执行器、链路监测或地面心跳进程；飞行中重启会触发已有应急逻辑。
容器也不设置自动重启策略，避免代码错误时反复重启飞控链路。

## PX4 + Gazebo + 网页

```bash
# 首次运行：下载固定版本 PX4、DDS Agent、px4_msgs 并编译，可能需要较长时间
./scripts/docker.sh setup-sim
# 确认本机原生仿真已落地，再停止它，避免占用相同 ROS 域和端口
./scripts/px4_sim.sh stop  # 仅在本机原生仿真正在运行时需要
./scripts/docker.sh sim
./scripts/docker.sh compose logs -f sim
# 浏览器打开 http://127.0.0.1:8765
./scripts/docker.sh compose ps
```

容器默认运行**无桌面窗口**的 x500 仿真，网页操作、小地图、电量、油门和应急逻辑均保留。
手机同 Wi-Fi 访问 `http://运行容器的电脑IP:8765`。Host/同源校验仍使用真实接入网卡地址。
`setup-sim` 可重复执行，复用下载与编译缓存；更新 PX4 依赖或遥测配置后落地停止再执行。
健康检查只读取状态，不发布任何飞行指令。容器停止时会清理它启动的进程组。
单个网页、监测或执行进程异常退出时，容器标为 unhealthy 并保留其他进程，
让机载应急或 PX4 原生失联降落继续工作；不会因为网页退出而一起关闭飞控。

```bash
# 先在网页降落，确认电机锁定，然后：
./scripts/docker.sh compose stop sim
# 查看详细日志（宿主机路径见下一节）：
./scripts/docker.sh compose run --rm --no-deps sim tail -60 sim/logs/px4.log
```

## 两台设备

地面电脑只需要较小的 `ground` 镜像，不安装 Gazebo/PX4：

```bash
./scripts/docker.sh web
```

另一台 Linux 电脑准备仿真后运行机载侧，避免再启动第二个网页网关：

```bash
./scripts/docker.sh setup-sim
UAL_SIM_NO_WEB=1 ./scripts/docker.sh sim
```

普通控制域默认 84，机载本地 PX4/应急域为 83，普通发现默认 SUBNET。
可以在命令前设置 `UAL_CONTROL_DISCOVERY_RANGE`、`ROS_STATIC_PEERS`。
仿真脚本固定使用 83/84 和 `ual_sim`；分布部署两端应保持这些值。
需要连接真实飞控时，有独立的 `onboard` / `watchdog` 服务入口：

```bash
./scripts/docker.sh compose up -d --build onboard watchdog
```

这两个入口要求容器已有匹配的 `sim/ros_ws/install`，同机有可用的 DDS Agent 和 PX4。
本配置未自动映射真实飞控串口或配置真机固件；具体通信与应急约束见
[PX4_WEB_SIM.md](PX4_WEB_SIM.md)。不要同时运行仿真自带执行器和独立 `onboard`。

服务使用 [host 网络](https://docs.docker.com/engine/network/drivers/host/) 和 host IPC，
以便 ROS DDS 的局域网发现及同机共享内存通信；没有 `privileged`、宿主 PID 或 Docker socket 挂载。
这些默认配置针对 Linux。Windows/macOS 的 Docker Desktop 网络与 GUI 行为不同，尚未验证；
手机只需浏览器，不需要 Docker。

## 数据、缓存与迁移

容器的 `build/`、`install/`、`log/`、`sim/`、`.venv-yolo/` 和用户缓存分别挂载到
宿主工作区 `.docker-data/ual-planner-<架构>/` 的对应目录。
它们与原生工作区的同名目录隔离，避免 CMake 绝对路径、Python venv 或架构冲突。
缓存放在工作区所在磁盘，避免大体积 PX4 构建占满 Docker 默认所在的系统分区。

`.docker-data/`、原生 `sim/`、`data/`、模型和虚拟环境均被 Git 忽略；
`.dockerignore` 仅允许环境定义进入镜像构建上下文，所以数据包、模型、仓库历史和仿真源码不会打进镜像。
`data/` 通过工作区挂载供回放读取，在新设备上自行准备数据。镜像只保存依赖，运行时仍需仓库源码。
容器移除不会删除这些缓存；`compose down` 也不会删除它们。
迁移时复制或克隆源码即可，**不要跨架构复制 `.docker-data/`**；在新设备重新构建。

可用 `UAL_DOCKER_PROJECT` 区分同机不同检出，或将 `UAL_DOCKER_STATE` 设为其他磁盘的绝对路径。
同一个部署后续命令应使用相同的变量。跨设备自动同步源码不由 Docker 完成，需用 Git 拉取；
每台设备本地工作区的修改才会实时反映到它自己的容器。

## YOLO 与 RViz

基础规划镜像包含 ROS、OpenCV、EGO 构建依赖与 RViz；YOLO/PyTorch 和模型按需安装，
使用 CPU 版本时，在开发容器 `shell` 内执行：

```bash
python3 -m venv --system-site-packages .venv-yolo
.venv-yolo/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision
.venv-yolo/bin/python -m pip install 'numpy<2' 'opencv-python<5' ultralytics
python3 scripts/fetch_yolo_detector_weights.py
# README 中的启动命令加 detector_python:="$PWD/.venv-yolo/bin/python"
```

GPU 推理需要设备对应的 PyTorch/CUDA、NVIDIA Container Toolkit 和设备映射，本默认配置采用 CPU。
RViz 可在宿主 ROS 桌面上订阅容器话题，也可以使用下面的 Linux X11 可选覆盖配置运行容器内 RViz。

```bash
# 在有 X11/XWayland 的 Linux 桌面，允许当前用户的本地 X11 连接
xhost +si:localuser:$(id -un)
./scripts/docker.sh compose -f compose.yaml -f docker/compose.gui.yaml run --rm --no-deps dev rviz2 -d rviz/ship_voxels.rviz
# 用完可撤销：xhost -si:localuser:$(id -un)
```

GUI 默认使用软件渲染，不自动挂载 GPU。纯 Wayland、SSH 无图形会话需自行配置显示转发。

## 验证

开发容器内运行 ROS 与网页后端测试：

```bash
./scripts/docker.sh shell
colcon --log-base log/jazzy test --build-base build/jazzy --install-base install/jazzy --executor sequential
colcon test-result --test-result-base build/jazzy
/opt/ual-web/bin/python -m unittest discover -s tests -p 'test_px4*.py' -q
```

宿主机已有 [PX4_WEB_SIM.md](PX4_WEB_SIM.md) 中的 ROS / Playwright 验证环境时，
可直接对容器网页运行 `scripts/verify_px4_web_layout.py` 和 `scripts/verify_px4_web_sim.py`。
后者会实际操纵仿真飞机起飞两次并降落。容器专用应急验证：

```bash
source /opt/ros/jazzy/setup.bash
source sim/ros_ws/install/setup.bash
sim/venv/bin/python scripts/verify_px4_emergency.py --docker
```

该测试会终止 `sim` 容器内登记的网页进程，检查机载端独立返航悬停，再启动单独的 `web`
容器验证重连、明确接管、机载服务触发和降落。测试结束后原 `sim` 会因为缺少原网页进程而
保持 unhealthy；飞机已落地后执行以下命令恢复正常部署：

```bash
./scripts/docker.sh compose stop web sim
./scripts/docker.sh compose rm -f web
./scripts/docker.sh sim
```

验证报告留在被忽略的 `sim/runtime/validation/`，容器构建与仿真日志在 `.docker-data/`。

2026-12-04 在 Linux x86_64 完成：三种镜像构建、五个 ROS 包构建、110 项 ROS 测试、
45 项网页/应急/端口测试、六种屏幕尺寸的 10 组检查、13 项真实仿真飞行检查和 8 项应急检查。
宿主文件新建/编辑/删除通过运行中容器 HTTP 验证；以空 PX4 参数库重新启动后，
飞行前检查通过、容器 healthy，GStreamer 插件正常加载。
