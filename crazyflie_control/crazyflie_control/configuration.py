"""Robot selection and the exact wire/log contracts used by this package."""

from copy import deepcopy
import re


STATE_VARIABLES = [
    'stateEstimateZ.x', 'stateEstimateZ.y', 'stateEstimateZ.z',
    'stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw',
    'stateEstimateZ.vx', 'stateEstimateZ.vy', 'stateEstimateZ.vz',
]

# Both backends encode the logging period in integer 10 ms ticks. Their
# frequency parameter is an integer, so these rates have exact periods.
STATE_LOG_RATES_HZ = (1, 2, 4, 5, 10, 20, 25, 50, 100)

RATE_PARAMETERS = {
    'commander.enHighLevel': 1,
    'stabilizer.controller': 1,
    'flightmode.althold': 0,
    'flightmode.poshold': 0,
    'flightmode.posSet': 0,
    'flightmode.stabModeRoll': 0,
    'flightmode.stabModePitch': 0,
    'flightmode.stabModeYaw': 0,
}


def normalize_cf_id(value):
    """Accept cf3, /cf3, or numeric 3, always returning a ROS robot name."""
    name = str(value).strip().strip('/')
    if name.isdecimal():
        name = 'cf' + str(int(name))
    if not re.fullmatch(r'cf[0-9]+', name):
        raise ValueError('crazyflie_id must be a name such as cf3 or an ID such as 3')
    return name


def selected_configuration(source, crazyflie_id, state_log_rate_hz=50):
    """Enable exactly the requested robot, including a disabled inventory entry."""
    rate_error = f'state_log_rate_hz must be one of {STATE_LOG_RATES_HZ} Hz'
    try:
        frequency = float(state_log_rate_hz)
    except (TypeError, ValueError):
        raise ValueError(rate_error) from None
    if frequency not in STATE_LOG_RATES_HZ:
        raise ValueError(rate_error)
    frequency = int(frequency)
    name = normalize_cf_id(crazyflie_id)
    config = deepcopy(source)
    if name not in config['robots']:
        raise ValueError(f'{name} is absent from crazyflies_yaml_file')
    robot = config['robots'][name]
    robot['enabled'] = True
    config['robots'] = {name: robot}

    # Override per-robot settings, which take precedence over type/all settings.
    # Six int16 + three float32 variables fit one 26-byte CRTP log payload.
    for scope in (config.setdefault('all', {}),
                  config['robot_types'][robot['type']], robot):
        scope['firmware_logging'] = {
            'enabled': True,
            'custom_topics': {
                'state_estimate': {'frequency': frequency, 'vars': list(STATE_VARIABLES)},
                'supervisor': {'frequency': 10, 'vars': ['supervisor.info']},
            },
        }
    firmware = robot.setdefault('firmware_params', {})
    firmware.setdefault('commander', {})['enHighLevel'] = 1
    firmware.setdefault('stabilizer', {}).update(estimator=2, controller=1)
    return config
