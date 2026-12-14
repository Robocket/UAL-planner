"""Start the D435 driver and a managed ROS 2 bag recorder."""
import sys

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ual_sensor_recording.config import DEFAULTS, configure, workspace_root


def _start(context):
    settings = configure({name: LaunchConfiguration(name).perform(context) for name in DEFAULTS}, workspace_root())
    driver = None
    if settings.start_camera:
        try:
            get_package_prefix('realsense2_camera')
        except PackageNotFoundError:
            raise RuntimeError('未安装 RealSense ROS 2 驱动。请先执行：sudo apt install ros-jazzy-realsense2-camera') from None
        parameters = {
            'camera_name': ParameterValue(settings.camera_name, value_type=str),
            'enable_color': True, 'enable_depth': True,
            'enable_infra1': settings.infrared, 'enable_infra2': settings.infrared,
            'enable_gyro': False, 'enable_accel': False,
            'enable_sync': True, 'align_depth.enable': settings.align_depth,
            'pointcloud.enable': settings.pointcloud, 'publish_tf': True,
            'rgb_camera.color_profile': ParameterValue(settings.color_profile, value_type=str),
            'depth_module.depth_profile': ParameterValue(settings.depth_profile, value_type=str),
            'depth_module.infra_profile': ParameterValue(settings.depth_profile, value_type=str),
            'depth_module.infra1_format': ParameterValue('Y8', value_type=str),
            'depth_module.infra2_format': ParameterValue('Y8', value_type=str),
        }
        if settings.infrared:
            parameters['depth_module.emitter_enabled'] = 0
        if settings.serial_no:
            parameters['serial_no'] = ParameterValue(settings.serial_no, value_type=str)
        driver = Node(package='realsense2_camera', executable='realsense2_camera_node',
                      namespace=settings.camera_namespace, name=settings.camera_name,
                      parameters=[parameters], output='screen')
    recorder = ExecuteProcess(
        cmd=[sys.executable, '-m', 'ual_sensor_recording.recorder', '--settings', settings.json()],
        output='screen', sigterm_timeout='35', sigkill_timeout='5',
    )

    def finished(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.action is recorder and event.returncode == 0:
            return [EmitEvent(event=Shutdown(reason='录包完成，停止相机驱动'))]
        raise RuntimeError(f'相机或录包进程退出（code={event.returncode}），结束本次采集')

    actions = [RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=finished))]
    if driver:
        actions += [RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=finished)), driver]
    return [*actions, recorder]


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, default in DEFAULTS.items()),
        OpaqueFunction(function=_start),
    ])
