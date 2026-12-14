"""Check, monitor or run a config-selected ROS 2 VINS backend."""
import json
from pathlib import Path
import sys
import uuid

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ual_vins_bringup.profile import Profile, workspace_root
from ual_vins_bringup.render import export_backend


def optional_bool(text, fallback):
    if text == '': return fallback
    if text.lower() not in {'true', 'false'}: raise ValueError('Expected true or false')
    return text.lower() == 'true'


def _start(context):
    profile = Profile(LaunchConfiguration('profile').perform(context))
    p, root = profile.data, workspace_root()
    mode = LaunchConfiguration('mode').perform(context) or p['runtime']['mode']
    if mode not in {'check', 'monitor', 'run'}:
        raise ValueError('mode must be check, monitor or run')
    camera = optional_bool(LaunchConfiguration('start_camera').perform(context), p['runtime']['start_camera'])
    use_sim_time = optional_bool(LaunchConfiguration('use_sim_time').perform(context), p['runtime']['use_sim_time'])
    if mode == 'check':
        print(json.dumps({**profile.summary(), 'launch_mode': mode}, ensure_ascii=False, indent=2))
        return []
    if mode == 'run':
        profile.require_ready()
        if not profile.backend_available():
            raise ValueError('Configured VINS ROS 2 backend is not installed/executable: '
                             + profile.backend['package']+'/'+profile.backend['executable']
                             + '; select/build a Jazzy-compatible backend and source VINS_SETUP')
    actions = []
    if camera:
        driver = p['driver']
        if not isinstance(driver, dict):
            raise ValueError('This device profile has no driver; run it externally or fill driver config')
        try: get_package_prefix(driver['package'])
        except PackageNotFoundError:
            raise ValueError('Camera driver package is not installed: '+driver['package']) from None
        parameters = {k: ParameterValue(v, value_type=str) if isinstance(v, str) else v
                      for k, v in driver['parameters'].items()}
        parameters['use_sim_time'] = use_sim_time
        actions.append(Node(package=driver['package'], executable=driver['executable'],
                            name=driver['name'], namespace=driver['namespace'],
                            parameters=[parameters], output='screen'))
    if mode == 'run':
        config = export_backend(profile, root/'sim/runtime/vins'/uuid.uuid4().hex)
        b = profile.backend
        arguments = [v.replace('{config}', str(config)) for v in b['arguments']]
        parameters = {k: v.replace('{config}', str(config)) if isinstance(v, str) else v
                      for k, v in b['parameters'].items()}
        parameters['use_sim_time'] = use_sim_time
        actions.append(Node(package=b['package'], executable=b['executable'], name=b['name'],
                            namespace=b['namespace'], arguments=arguments, parameters=[parameters],
                            remappings=[tuple(v) for v in b['remappings']], output='screen'))
    actions.append(ExecuteProcess(
        cmd=[sys.executable, '-m', 'ual_vins_bringup.monitor', '--profile', str(profile.path),
             '--use-sim-time', str(use_sim_time).lower()], output='screen'))

    def stopped(event, launch_context):
        if not launch_context.is_shutdown:
            raise RuntimeError(f'VINS component exited (code={event.returncode}); stopping this launch')
        return []

    return [*(RegisterEventHandler(OnProcessExit(target_action=a, on_exit=stopped)) for a in actions), *actions]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=str(workspace_root()/'config/vins/profiles/d435_stereo.yaml')),
        DeclareLaunchArgument('mode', default_value='', description='check / monitor / run; empty uses profile runtime.mode'),
        DeclareLaunchArgument('start_camera', default_value='', description='Empty uses profile runtime.start_camera'),
        DeclareLaunchArgument('use_sim_time', default_value='', description='Empty uses profile runtime.use_sim_time'),
        OpaqueFunction(function=_start),
    ])
