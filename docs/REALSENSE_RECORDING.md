# D435 一键启动与录包

## 准备与启动

目标环境为 NX 上的 Ubuntu 24.04 / ROS 2 Jazzy。连接 D435 到 NX 的 USB Host，
使用可传数据的 USB 3 线。先安装 ROS 驱动（需要在自己的终端输入 sudo 密码）：

```bash
sudo apt update
sudo apt install ros-jazzy-realsense2-camera
```

进入仓库，一条命令启动相机并录制：

```bash
cd /home/szxq/DDD/UAL-live-workspace
./scripts/record_realsense.sh
```

程序等待收到各必需图像流及 CameraInfo 后启动 rosbag2。默认彩色和深度均为
`640x480x30`，打开深度到彩色对齐，关闭 IMU 和点云；不启动飞控、雷达或飞行控制。
启动后打印保存位置。按 **Ctrl+C** 结束录制，等待终端出现“录包已保存”后再关闭终端或断电。
相机驱动随录制结束而退出；定时结束也会自动停止本次启动的驱动。

输出为标准 ROS 2 SQLite3 bag：

```text
data/recordings/d435_年月日_时分秒_微秒/
  metadata.yaml
  d435_年月日_时分秒_微秒_0.db3
```

整个 `data/` 已被仓库 Git 忽略。已有同名目录会报错退出，不覆盖旧数据。
默认等待相机数据超时为 30 秒；超时返回失败，不创建空 bag。
保存结束后还会检查各必需相机话题是否确实录到消息；不完整数据保留并报错。

## 常用参数

```bash
# 录包进程启动后录制约 60 秒，然后保存并退出
./scripts/record_realsense.sh duration:=60

# 自定义名称和位置；相对路径以仓库根目录为基准
./scripts/record_realsense.sh bag_name:=d435_test output_dir:=data/recordings

# 同时录制相机点云
./scripts/record_realsense.sh pointcloud:=true

# 同时启动/录制左右红外图及内参，供 D435 双目 VINS 使用
./scripts/record_realsense.sh infrared:=true

# 调整分辨率和帧率，必须选设备支持的组合
./scripts/record_realsense.sh color_profile:=640x480x15 depth_profile:=640x480x15

# 多相机时指定序列号；保留前导零
./scripts/record_realsense.sh serial_no:=0123456789

# 使用已运行的相机，不再启动第二个驱动
./scripts/record_realsense.sh start_camera:=false

# 额外记录已由其他进程发布的话题
./scripts/record_realsense.sh extra_topics:='["/livox/lidar/points"]'

# 查看所有 launch 参数
./scripts/record_realsense.sh --show-args
```

`camera_namespace:=camera camera_name:=camera` 决定默认话题前缀 `/camera/camera`。
修改名称或接入已有驱动时，两者必须与实际发布端一致。`align_depth:=false` 可关闭对齐流。
指定的额外话题将交给 rosbag2 发现和录制，但不作为相机启动就绪条件；需自行启动对应驱动。

默认录制话题：

| 话题 | 内容 |
| --- | --- |
| `/camera/camera/color/image_raw` | 原始彩色图 |
| `/camera/camera/color/camera_info` | 彩色内参 |
| `/camera/camera/depth/image_rect_raw` | 原始深度图 |
| `/camera/camera/depth/camera_info` | 深度内参 |
| `/camera/camera/aligned_depth_to_color/image_raw` | 对齐到彩色图的深度 |
| `/camera/camera/aligned_depth_to_color/camera_info` | 对齐流内参 |
| `/tf`、`/tf_static` | 发布端可用的坐标变换 |
| `/camera/camera/depth/color/points` | 仅在 `pointcloud:=true` 时录制 |
| `/camera/camera/infra1/image_rect_raw`、`/camera/camera/infra1/camera_info` | 仅在 `infrared:=true` 时录制 |
| `/camera/camera/infra2/image_rect_raw`、`/camera/camera/infra2/camera_info` | 仅在 `infrared:=true` 时录制 |

红外流采用 `depth_profile` 的分辨率/帧率和 Y8 格式。开启 `infrared` 时关闭投射器，
用于采集双目视觉跟踪图像；默认 RGB-D 录制方式保持不启用红外。

`/tf_static` 使用 transient-local 订阅，能够记录驱动启动时已发布的静态外参。
程序保留消息的原始 header、frame_id 和时间戳。

## 检查与回放

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag info data/recordings/实际目录名
ros2 bag play data/recordings/实际目录名
```

若使用源码安装的 RealSense 驱动，可让启动脚本额外加载其环境：

```bash
REALSENSE_SETUP=/实际路径/install/setup.bash ./scripts/record_realsense.sh
```

启动入口直接调用 `src/Sensor_Recording/launch/realsense_record.launch.py`，无需先构建新包。
需要以包名启动时，先执行 `./tools/build_jazzy.sh --packages-select ual_sensor_recording`，
然后 source `install/jazzy/setup.bash`，使用：

```bash
ros2 launch ual_sensor_recording realsense_record.launch.py duration:=60
```

## 无相机验证

```bash
source /opt/ros/jazzy/setup.bash
python3 tests/integration/verify_realsense_recording.py
# 同时验证双目红外流
python3 tests/integration/verify_realsense_recording.py --infrared
```

验证程序使用独立本机 ROS 域发布合成图像和内参，检查真实 rosbag2 数据存储、
静态 TF、定时停止、Ctrl+C 关闭、防覆盖与缺失数据超时；报告及合成 bag 放入忽略的
`sim/runtime/validation/d435-recording-*/`。该检查不代表 D435 实机或 USB 带宽验收。

驱动参数依据 [RealSense ROS 官方说明](https://github.com/realsenseai/realsense-ros)
及[官方启动参数](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_camera/launch/rs_launch.py)。
