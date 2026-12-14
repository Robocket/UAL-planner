"""Launch the UAL sim component."""
from px4_web_control.launch_support import component_launch


def generate_launch_description():
    return component_launch("sim")
