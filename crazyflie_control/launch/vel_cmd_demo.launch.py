from crazyflie_control.launch_helpers import demo_launch


def generate_launch_description():
    return demo_launch('vel_cmd_demo', (
        ('takeoff_height', '1.0', float),
        ('control_rate_hz', '20.0', float),
        ('max_speed', '1.0', float),
        ('heading_change_deg', '90.0', float),
    ))
