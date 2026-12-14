# VINS 设备配置与启动框架

当前环境为 ROS 2 Jazzy。默认设备方案是 **D435 双目视觉里程计（不使用 IMU）**，
输入左右红外图；带 IMU 的设备另有模板。真实内参、基线和相机/机体外参尚未取得，
这些值保留为 `null`，不是从其他设备复制的标定。

本包提供设备配置、启动、原生配置生成、输入诊断和里程计接口。
VINS 估计器使用独立安装的 ROS 2 后端；当前 NX 尚未安装该后端，也没有相机。
检查模式可以直接使用。原版 HKUST VINS-Fusion 为 ROS 1 工程，不能直接当成 Jazzy 包运行。

## 文件与职责

| 文件/目录 | 修改内容 |
| --- | --- |
| `config/vins/profiles/d435_stereo.yaml` | D435 话题、左右相机外参、驱动参数、输出帧、运行模式 |
| `config/vins/profiles/stereo_imu_template.yaml` | 更换双目+IMU 设备时的模板，包含 IMU 话题和噪声项 |
| `config/vins/calibration/*.yaml` | 各物理相机的模型、内参、畸变、图像尺寸 |
| `config/vins/estimator.yaml` | 特征、优化、外参/时间偏移估计和 GPU 开关 |
| `config/vins/backend.yaml` | ROS 2 后端包、可执行程序、命令参数、ROS 参数和重映射 |
| `src/VINS_Bringup/launch/vins.launch.py` | 按配置构造驱动、估计器和诊断节点 |
| `scripts/vins.sh` | 仅加载 ROS/后端环境并调用 launch |
| `config/vins_world.yaml` | 规划器的米制位姿消费接口与 LiDAR→位姿机体外参 |

profile 中的配置文件路径**相对于该 profile 文件**解析，不依赖运行命令时的当前目录。
生成的 OpenCV `%YAML:1.0`、相机标定和输出轨迹放在忽略的 `sim/runtime/vins/<唯一编号>/`。
应编辑 `config/vins/` 的源配置，生成文件会在每次运行时重新创建。

## 当前无硬件：检查与监视

```bash
cd /home/szxq/DDD/UAL-live-workspace
./scripts/vins.sh
```

默认 `runtime.mode: check`。它校验配置结构，列出相机话题、IMU 模式、未填写标定项、
后端是否安装和里程计接口；不启动驱动/估计器，不生成模拟位姿或轨迹。
“检查通过”只表示框架与配置结构有效，`calibration_ready: false` 表示尚不能开始估计。

查看另一个设备模板或 launch 参数：

```bash
./scripts/vins.sh profile:="$PWD/config/vins/profiles/stereo_imu_template.yaml"
./scripts/vins.sh --show-args
```

只启动诊断/里程计接口，不启动估计器：

```bash
./scripts/vins.sh mode:=monitor
source /opt/ros/jazzy/setup.bash
ros2 topic echo /vins/status
```

`/vins/status` 显示输入消息数/新鲜度、左右图时间差、标定待办及里程计接收、
转发、拒绝计数和拒绝原因。没有传感器时输入保持未就绪；不会用零位姿充当定位。
未确认或未填完标定时，接口也不会转发里程计。

## 有硬件后：填写配置并选择后端

1. 核对实际图像话题、分辨率及相机模型，填入每台相机的内参和畸变。
   标定必须对应输入图像的裁剪/缩放/校正状态，不能直接复用网上另一台相机的数值。
2. 填写 `body_T_camera`，约定为 `p_body = body_T_camera * p_camera`，平移单位为米。
   双目无 IMU 时，本模板将 body **定义为左相机光学坐标系**，左变换因此为单位阵；
   右相机到左相机的实测变换仍需填写。零基线、非刚体矩阵和反射矩阵都会被拒绝。
3. 带 IMU 时，body 通常是该 IMU；分别填写相机到 IMU 的变换、真实 IMU 话题、
   噪声参数并核对时间同步。`mono_imu` 模式允许配置一台相机；纯单目无 IMU 不支持。
4. 复核后设置 `calibration_confirmed: true`。仅翻转此开关仍不能绕过空值、零焦距、
   零基线、分辨率不一致等校验。
5. 选择并构建 **Jazzy 兼容的 ROS 2 VINS 后端**，根据它的接口编辑 `backend.yaml`。
   默认约定是 `vins/vins_node <OpenCV配置文件>`；`{config}` 会替换为本次生成文件路径。
   后端可以换包名/程序名、参数和 remap，框架不需要重新写设备逻辑。

例如后端独立构建在另一个工作空间：

```bash
VINS_SETUP=/实际后端工作空间/install/setup.bash \
  ./scripts/vins.sh mode:=run
```

该命令默认使用已有驱动或 bag 回放作为输入。需要同时启动 profile 中配置的相机驱动时：

```bash
VINS_SETUP=/实际后端工作空间/install/setup.bash \
  ./scripts/vins.sh mode:=run start_camera:=true
```

驱动由 `driver.package/executable/name/namespace/parameters` 描述，不限定为 RealSense。
不同厂家或多个独立传感器驱动也可以在外部启动，保留 `start_camera: false` 即可。
源码安装的 RealSense 驱动环境可额外指定 `REALSENSE_SETUP=/路径/install/setup.bash`。
离线 bag 回放时使用 `use_sim_time:=true`，并给 bag 播放器加 `--clock`。

后端、驱动或接口节点意外退出时，本次 launch 会结束；不会默默保留一条失效的定位链。
本框架未集成 loop_fusion 和 PX4 里程计注入。

## 更换设备

复制一个 profile 和相应标定文件，为新设备命名，再修改以下配置即可：

1. `mode`、`cameras[]`、`imu`：传感器数量、话题、模型、内参、外参和噪声。
2. `driver`：驱动的包/程序/参数，或设为 `null` 并使用外部驱动。
3. `odometry`：实际后端话题、world/body 标签及数据时效阈值。
4. `runtime`：默认检查/监视/运行模式、是否启动驱动、是否使用仿真时钟。

`backend` 和 `estimator` 文件默认共享；设备需要不同优化/标定策略时也可复制这两个文件，
再修改 profile 的引用。启动时通过 `profile:=/绝对路径/新设备.yaml` 选择，无需修改 Python/C++。

## 里程计与规划器接口

```text
驱动或 bag -> 左右图/可选 IMU -> 外部 ROS 2 VINS
                                    |
                       /vins_estimator/odometry（可配置）
                                    |
                       校验并原样转发 -> /vins/odometry
                                          |
                                 config/vins_world.yaml
```

默认源输出约定为 `frame_id: world`、`child_frame_id: body`；由配置生成器向兼容后端提供
`world_frame_id/body_frame_id`。不同移植版可能有不同话题或标签，必须对照实际发布结果修改配置。
接口拒绝零/倒退/重复/过期/未来时间戳、坐标标签不一致、非有限值和无效四元数，
原样保留有效消息的时间戳、位姿、速度和协方差，不通过改标签伪装坐标变换。

**双目无 IMU 的初始世界轴不自动等于重力对齐的 ENU/Z 向上坐标。**
`config/vins_world.yaml` 中的 `world_coordinates_confirmed` 仍为 `false`；接规划器前，
必须实测确认世界轴向与 LiDAR→所选位姿机体的外参。`body` 也不自动等于无人机机体坐标系。
里程计通过结构/时间检查不等于已通过实际定位精度验收。

## 给双目 VINS 录制输入

此前默认的 RGB-D 录包不包含左右红外图。今后为 D435 双目 VINS 采集数据时使用：

```bash
./scripts/record_realsense.sh infrared:=true
```

该选项同时启动/录制 `infra1/infra2` 图像与 CameraInfo，红外流采用深度配置的分辨率/帧率，
并关闭投射器，保留原有彩色、深度等录制内容。更换设备后，应按所选 profile 录齐输入话题。

## 验证与当前边界

```bash
./tools/build_jazzy.sh --packages-select ual_vins_bringup ual_sensor_recording
source /opt/ros/jazzy/setup.bash
source install/jazzy/setup.bash
python3 -m unittest discover -s tests -p 'test_vins_framework.py' -v
python3 tests/integration/verify_vins_framework.py
python3 tests/integration/verify_realsense_recording.py --infrared
```

配置测试检查原生 OpenCV 文件、标定/模式约束与消息校验；ROS 集成测试在独立本机域中
注入明确标记的测试图像/里程计，验证占位配置不启动估计器、未标定时不发布位姿、
有效消息逐字节保持一致以及坏数据拒绝。测试不会运行 VINS 算法或向飞控发送数据。
实机标定、后端在 Jazzy 上的算法验证、真实里程计精度和重力轴向均待设备到位后完成。

参考：[VINS-Fusion 双目配置](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/config/kitti_raw/kitti_10_03_config.yaml)、
[ROS 2 后端接口示例](https://github.com/zinuok/VINS-Fusion-ROS2)、
[RealSense 型号说明](https://www.realsenseai.com/developers/faqs/)。
所列 ROS 2 移植版的历史依赖声明不能视作 Jazzy 兼容性验收。
