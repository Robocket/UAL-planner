# LRCP 单目视觉惯性里程计

本分支的独立台架工具使用 [Jazzy 版 VINS-Fusion](https://github.com/cannnnxu/VINS-Fusion-ROS2-jazzy/tree/7529ae191f30771eedc9047556278377d89084dd)。
后端代码、依赖和运行结果放在 `~/DDD/UAL-deploy/vio/`。源码补丁适配 Ceres 2.2、
Jazzy 和独立 mono8 图像解码，修正里程计子坐标系、速度坐标、轨迹时间精度和线程退出。
默认使用 CPU 光流，可选 CUDA 稀疏光流。没有回环、全局定位或飞控位姿回传。

## 在 NX 上运行

用 USB 连接 LRCP 和 PX4。保持动力断开、飞控未解锁，避免 QGC 或其他程序占用同一个串口。
在设备上执行以下命令。

```bash
cd ~/DDD/UAL-live-workspace
./scripts/lrcp_vins.sh check
VIO_SECONDS=30 ./scripts/lrcp_vins.sh live
```

省略 VIO_SECONDS 时持续运行，Ctrl+C 结束。check 只验证设备路径、内参及可执行文件。
live 通过 MAVLink 临时请求 HIGHRES_IMU 200 Hz，实际频率以运行输出为准。正常退出请求恢复
PX4 默认频率，不能保证恢复其他程序自定义的频率。没有解锁、控制、写参数或发送里程计的代码。
独立的终端可用以下命令观察估计结果。

```bash
source /opt/ros/jazzy/setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=86 ros2 topic echo /odometry --once
```

输入为 /vio/image 和 /vio/imu。输出 /odometry 表示局部 world 到 body，初始航向任意。
仅初始化成功后才会有消息。检查终端打印的会话目录下的 backend.log 和 vio.csv。
不能把静止时没有视差、只有特征点或仅能发现话题视为定位成功。

## 标定与时间

使用存放在仓库外的 lrcp.yaml，可用 VIO_CAMERA 指定其他路径。默认标定为 LRCP 1280×720
PINHOLE。config/vio/lrcp.yaml 只含安装初值和运行参数。相机右、下、前轴映射到机体
前、左、上。实机启动读取仓库外的 ~/DDD/UAL-deploy/vio/lrcp-live-c6kqa2xp.yaml 中的完整 body_T_cam0，
沿用手持测试的在线估计，平移约 [70.66, -4.40, 70.14] mm，光轴偏离竖直向下约 27.08°。
在线优化仍启用，每次结果只写入当次目录。将 live_extrinsic 设为 null 可恢复图纸初值
（前倾 25°，平移 [100, 0, 50] mm），合成测试始终使用图纸初值。实测外参尚未独立验证。

PX4 的 FRD 加速度和角速度转为 FLU，保留比力。用启动窗口内最小接收时差将 IMU 采样时钟
映射到 Linux monotonic，再与 V4L2 帧时间统一换算至系统时间。开启在线时差与外参估计。
未做硬件同步、长期时钟漂移补偿或 IMU 噪声标定。需要刚性固定两传感器，让相机面向有纹理
且静止的场景，手持整体做多方向平移和小角度转动，避免纯旋转。用已知距离检查尺度与回程误差。

## 构建与回归

Ubuntu 24.04、ROS 2 Jazzy、colcon、cv_bridge、image_transport、tf2_ros、常规 ROS 消息、
OpenCV 开发包、Eigen、Boost、Ceres 2.2、glog、gflags、Python OpenCV、PyYAML、NumPy。
live 还需要 pymavlink 和 pyserial，可通过本地 sim/venv 的 site-packages 复用。
构建脚本在首次下载时锁定提交，在现有后端目录上检查补丁，使用仓库的 Jazzy 隔离构建目录。

```bash
./scripts/build_lrcp_vins.sh
./scripts/lrcp_vins.sh test
```

test 在本机范围 ROS 域 87 使用合成的三维特征场、25 Hz 图像、200 Hz IMU 和独立模拟内参，因合成运动仅绕竖轴旋转而锁定已知外参，
检查时间递增和相对首个输出点的位移长度。该 RMSE 不检查完整三维方向，也不代表实机精度。

## 退出和延迟诊断

按一次 Ctrl+C 后等候清理完成。Default interval ACK 中 command 511、result 0 表示恢复默认消息间隔的请求被接受。
采集异常保存在对应运行目录 capture-error.log。odom_age 是当前时刻与最近收到的里程计采样时刻之差，
单位毫秒，尚未收到里程计时显示 n/a。持续增大时需检查处理积压和时间同步，不能只看累计 odometry 计数。

终端 dropped 统计本次被拒绝的帧数。读帧失败、格式错误、时间戳缺失、重复、倒退或与
monotonic 相差超过 200 ms 的帧会跳过，不替换时间戳。拒绝及恢复记录见会话目录 camera.log。
若取帧返回时距上一有效帧已超过 500 ms，或两张有效图像的采样时间间隔超过 500 ms，
本次采集停止，详细错误见 capture-error.log。此阈值在读取返回后检查，不能打断阻塞的驱动调用。

## 延迟与频率

默认采集 1280×720，在发布 /vio/image 前用面积插值缩到 640×360。运行目录的
camera.yaml 按像素中心换算焦距和主点，保留畸变，原始标定不变。旧版二进制需用
`./scripts/build_lrcp_vins.sh` 重建。默认每两帧进行一次视觉优化，跟踪器仍处理每张收到的图像。
后端只保留最新一张待处理图像和一组待优化特征。覆盖待处理数据会记入 backend.log。

以下命令分别测试默认配置、原分辨率和逐帧优化。每次生成独立目录，均不需要飞控。

```bash
VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
VIO_DIVISOR=1 VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
VIO_STRIDE=1 VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
```

timing.json 将视觉 /odometry 与 IMU 外推 /imu_propagate 分开统计。sample_hz 按消息时间，
received_hz 按订阅端接收时间。p95_ms 是消息时间到回调之间的第 95 百分位延迟。
实机用相机单调时钟和估计的 IMU 时钟偏差，未测量曝光时刻和绝对时钟误差。
实机窗口为最近 300 条视觉和 2000 条预测，合成测试覆盖全段。丢弃数只统计后端两处队列的覆盖，
不包含采集、DDS 和主动隔帧。网页的视觉定位页通过 NX 回环端口 18765 读取观测，
跟踪中显示视觉 P95 和 IMU 预测接收频率，轨迹仍用视觉优化结果。

## 可选的 CUDA 单目光流

两端保持系统 OpenCV 和 Jazzy cv_bridge。独立的 CUDA 可执行文件只编入 OpenCV 4.13.0 的
[稀疏金字塔 LK](https://github.com/opencv/opencv_contrib/blob/4.13.0/modules/cudaoptflow/src/cuda/pyrlk.cu)
和 [pyrDown](https://github.com/opencv/opencv_contrib/blob/4.13.0/modules/cudawarping/src/cuda/pyr_down.cu)
内核及适配代码。使用 21×21 窗口、单通道 8 位图像，保留前向预测、少于 10 点时重试和反向误差检查。
角点检测、滑窗优化和边缘化照常使用 CPU。生成的跟踪器只在 CUDA 构建目录生效。

在有 GPU、nvcc、patch 和对应系统 OpenCV 开发包的目标机上构建。第一次先完成上述 CPU 构建，
准备好工作区外的 Jazzy 后端。脚本下载校验固定版本的源码包，缓存于 ~/DDD/UAL-deploy/vio/cuda-src/，
按本机 GPU 架构编译。两机独立构建，不复制二进制。

```bash
./scripts/build_lrcp_cuda.sh
VIO_FLOW=cuda VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
VIO_FLOW=cpu VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
```

现有 CPU 可执行文件仍在 install/jazzy，CUDA 在 install/jazzy-cuda。显式请求 CUDA 时没有静默回退。
可用 timing.json 的 flow 确认所选版本，cuda_completed 为 true 表示至少一次实际 CUDA 光流调用完成。
check 只验证文件和设备路径。断开动力、飞控未解锁且串口空闲时，短时台架观测可执行以下命令。

```bash
VIO_FLOW=cuda VIO_SECONDS=30 ./scripts/lrcp_vins.sh live
```

要恢复 CPU，下一次运行省略 VIO_FLOW 或显式设置 VIO_FLOW=cpu。两种后端都不向 PX4 回传位姿。

在两台现有 Ubuntu 设备上，以下命令可独立验证已知像素平移的光流跟踪。测试包含无初值、
正确初值及错误初值三种情况，各自要求至少 90% 的原始点通过双向检查且偏差小于 0.25 像素。

```bash
out=$(mktemp -d)
g++ -O3 -std=c++17 -Isrc/LRCP_VINS/cuda tests/integration/verify_cuda_flow.cpp \
    build/jazzy-cuda/ual_lrcp_vins/cuda_flow.o -I/usr/include/opencv4 -lopencv_core -lopencv_imgproc \
    -L/usr/local/cuda/lib64 -Wl,-rpath,/usr/local/cuda/lib64 -lcudart -o "$out/check"
"$out/check"
```

## Ceres 求解线程数

使用新版本前按顺序重建 CPU 和 CUDA 两套程序。之后切换线程数只需重启进程。
`config/vio/lrcp.yaml` 的 `settings.solver_threads` 默认为 1，`VIO_THREADS` 可覆盖本次运行。
可设为 1 至当前进程可用 CPU 数之间的整数。该设置仅控制滑动窗口内 Ceres 求解，
不改变图像跟踪、ROS 执行器、边缘化或 BLAS 线程数。

```bash
./scripts/build_lrcp_vins.sh
./scripts/build_lrcp_cuda.sh
VIO_FLOW=cuda VIO_THREADS=2 VIO_STRIDE=1 VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
```

`timing.json` 中 solver_threads 是请求值，ceres_threads_used 收集求解器日志报告的线程数。
默认只记录首次求解，设置 VIO_PROFILE_CERES=1 会为每次求解额外记录 solve_ms、迭代数和线程数。
合成测试会检查 Ceres 线程数是否与请求一致。运行实机时无求解记录可能表示尚未完成初始化。
这里的线程数不表示所有线程一直占用 CPU。

## 滑动窗口与边缘化

默认沿用上游 WINDOW_SIZE=10。它表示帧间隔数，窗口满时共有 11 个位姿。可选值 8 对应
9 个位姿，保留的运动历史更短。窗口大小决定后端数组布局，两个版本分目录构建，
运行时由 VIO_WINDOW 选取。缩窗会改变初始化时机及约束，须在自己的相机数据上复核尺度、漂移与稳定性。

在本机或 NX 独立构建时，先按前述步骤准备工作区外的后端。默认窗口的路径保持不变，
短窗口另用 build/jazzy-w8、install/jazzy-w8 及对应的 jazzy-cuda-w8 路径。

```bash
./scripts/build_lrcp_vins.sh
./scripts/build_lrcp_cuda.sh
VIO_WINDOW=8 ./scripts/build_lrcp_vins.sh
VIO_WINDOW=8 ./scripts/build_lrcp_cuda.sh
```

以下是独立数值回归与合成测试，均不访问飞控。对照时只改变 VIO_WINDOW。

```bash
./tests/integration/verify_vins_margin.sh jazzy-cuda-w8
VIO_WINDOW=8 VIO_FLOW=cuda VIO_THREADS=4 VIO_STRIDE=1 VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
VIO_WINDOW=10 VIO_FLOW=cuda VIO_THREADS=4 VIO_STRIDE=1 VIO_TEST_HZ=30 VIO_TEST_SECONDS=14 ./scripts/lrcp_vins.sh test
```

合成测试自动开启分段计时，实机需显式设置 VIO_PROFILE_CERES=1。
timing.json 的 margin_ms.oldest 为移除最老帧分支的平均耗时，second_newest 为移除次新帧分支的平均耗时，
包含该分支跳过先验更新的情况。无样本的分支显示 null。backend.log 中 solve_ms 是 Ceres 内部求解耗时，
solver costs 覆盖整个 optimization()，包括建图、求解和边缘化。不要将这几个数值相加。

## LRCP 原生 640×360 采集实验

保持相机静止，对准纹理丰富的场景，关闭其他相机程序。以下命令只使用相机，正反顺序各测一轮，
每轮每种模式预热 30 帧、计时 180 帧。结果保存在独立的 camera-test-*/camera.json，不保存图像。
alignment 通过光流和仿射拟合比较各组末帧，移动相机或场景会影响结果，不能代替标定。

```bash
./scripts/lrcp_vins.sh camera-test
```

使用 VIO_CAPTURE=720p（默认 MJPEG 转灰度再缩放）、mjpg（原生 360p 灰度解码）或
yuyv（原生 360p 提取亮度）。原生模式要求 VIO_DIVISOR=2，只在 live/check 中选择，
不会再缩放图像。硬件模式不匹配会报错。动力断开且飞控未解锁后，可做短时台架观测。

```bash
VIO_CAPTURE=yuyv ./scripts/lrcp_vins.sh check
VIO_CAPTURE=yuyv VIO_FLOW=cuda VIO_THREADS=4 VIO_STRIDE=1 VIO_SECONDS=30 ./scripts/lrcp_vins.sh live
```

原生模式可用 VIO_CAMERA 指定独立的 640×360 PINHOLE 内参。仅有 720p 标定时，焦距和主点
暂取原值的一半，保留畸变系数。依据是静态场景中原生模式相对面积缩放的参考约向右下各偏 0.25 px。
此近似只用于台架测试，原始标定文件不会被修改。
