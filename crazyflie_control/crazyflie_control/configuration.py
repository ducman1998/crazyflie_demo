"""Robot selection and the exact wire/log contracts used by this package."""

from copy import deepcopy
import re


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


def _state_log_frequency(state_log_rate_hz, parameter_name='state_log_rate_hz'):
    if state_log_rate_hz is None or state_log_rate_hz == '':
        return None
    rate_error = f'{parameter_name} must be one of {STATE_LOG_RATES_HZ} Hz'
    try:
        frequency = float(state_log_rate_hz)
    except (TypeError, ValueError):
        raise ValueError(rate_error) from None
    if frequency not in STATE_LOG_RATES_HZ:
        raise ValueError(rate_error)
    return int(frequency)


def selected_configuration(source, crazyflie_id, state_log_rate_hz=None, minimal_logging=False,
                           supervisor_log_rate_hz=None):
    """Enable exactly the requested robot, including a disabled inventory entry."""
    frequency = _state_log_frequency(state_log_rate_hz)
    supervisor_frequency = _state_log_frequency(supervisor_log_rate_hz, 'supervisor_log_rate_hz')
    name = normalize_cf_id(crazyflie_id)
    config = deepcopy(source)
    if name not in config['robots']:
        raise ValueError(f'{name} is absent from crazyflies_yaml_file')
    robot = config['robots'][name]
    robot['enabled'] = True
    config['robots'] = {name: robot}
    return _configure_robots(config, frequency, minimal_logging, supervisor_frequency)


def enabled_configuration(source, state_log_rate_hz=None, minimal_logging=False,
                          supervisor_log_rate_hz=None):
    """Configure every enabled robot without enabling disabled inventory entries."""
    frequency = _state_log_frequency(state_log_rate_hz)
    supervisor_frequency = _state_log_frequency(supervisor_log_rate_hz, 'supervisor_log_rate_hz')
    config = deepcopy(source)
    config['robots'] = {name: robot for name, robot in config['robots'].items()
                        if robot['enabled']}
    if not config['robots']:
        raise ValueError('crazyflies_yaml_file must contain at least one enabled robot')
    return _configure_robots(config, frequency, minimal_logging, supervisor_frequency)


def _configure_robots(config, frequency, minimal_logging=False, supervisor_frequency=None):
    # Preserve YAML enable flags, variables and firmware settings. Explicit rate
    # overrides apply only to topics already present at each precedence level.
    for scope in [config.get('all', {}), *config.get('robot_types', {}).values(),
                  *config['robots'].values()]:
        topics = scope.get('firmware_logging', {}).get('custom_topics') or {}
        for name, rate in (('state_estimate', frequency), ('supervisor', supervisor_frequency)):
            if rate is not None and name in topics:
                topics[name]['frequency'] = rate
        if minimal_logging:
            topics.pop('supervisor', None)
    return config
