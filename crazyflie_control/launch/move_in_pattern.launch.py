from crazyflie_control.launch_helpers import demo_launch


def generate_launch_description():
    return demo_launch('move_in_pattern', (
        ('takeoff_height', '0.5', float),
        ('rectangle_length', '1.0', float),
        ('rectangle_width', '0.6', float),
        ('edge_duration', '5.0', float),
        ('hover_duration', '3.0', float),
        ('use_led_ring', 'true', bool),
    ))
