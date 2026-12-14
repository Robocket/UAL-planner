"""ROS launch adapter for the existing independent service managers.

Only argument transport lives here. Serial ownership, read-only checks and
process-group supervision remain in their original Python implementations.
"""
import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from .paths import workspace_root


OPTIONS = {
    "flight": [
        ("action", "status"), ("device", ""), ("baud", "921600"),
        ("transport", ""), ("read_only", "false"), ("udp", "false"),
    ],
    "sim": [("action", "status"), ("headless", "false")],
    "web": [("action", "status"), ("host", ""), ("port", "")],
    "control": [("role", "ground")],
}
BOOLEANS = {"read_only", "udp", "headless"}


def _checked_exit(event, context):
    if event.returncode:
        raise RuntimeError(f"UAL component exited with status {event.returncode}")
    return []


def _execute(context, component):
    root = workspace_root()
    # Shell launchers serialize argv without losing spaces or Unicode paths.
    # Remove it from the child environment so nested launches cannot reuse it.
    encoded = context.environment.get("UAL_LAUNCH_ARGV")
    if encoded is not None:
        arguments = json.loads(encoded)
        if not isinstance(arguments, list) or not all(isinstance(a, str) for a in arguments):
            raise ValueError("UAL_LAUNCH_ARGV must be a JSON array of strings")
    else:
        arguments = []
        for name, _default in OPTIONS[component]:
            value = LaunchConfiguration(name).perform(context)
            if name in {"action", "role"}:
                arguments.append(value)
            elif name in BOOLEANS:
                if value.lower() not in {"true", "false", "1", "0"}:
                    raise ValueError(f"{name} must be true or false")
                if value.lower() in {"true", "1"}:
                    arguments.append("--" + name.replace("_", "-"))
            elif value:
                arguments.extend(["--" + name.replace("_", "-"), value])
    env = dict(context.environment)
    env.pop("UAL_LAUNCH_ARGV", None)
    env["UAL_WORKSPACE_ROOT"] = str(root)
    process = ExecuteProcess(
        cmd=[str(root / f"src/PX4_Control/scripts/px4_{component}.sh"), *arguments],
        cwd=str(root), env=env, output="screen",
    )
    return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=_checked_exit)), process]


def component_launch(component):
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, default in OPTIONS[component]),
        OpaqueFunction(function=_execute, args=[component]),
    ])
