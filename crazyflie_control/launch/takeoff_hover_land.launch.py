from crazyflie_control.launch_helpers import demo_launch


def generate_launch_description():
    return demo_launch('takeoff_hover_land', (
        ('takeoff_height', '1.0', float),
        ('takeoff_duration', '2.0', float),
        ('hover_duration', '3.0', float),
        ('land_duration', '2.0', float),
    ))
