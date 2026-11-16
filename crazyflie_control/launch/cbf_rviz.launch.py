"""Launch CBF with a configurable target_position XY goal and optional RViz."""

from crazyflie_control.launch_helpers import demo_launch


def generate_launch_description():
    return demo_launch('cbf', (('control_rate_hz', '50.0', float),), default_rviz='true')
