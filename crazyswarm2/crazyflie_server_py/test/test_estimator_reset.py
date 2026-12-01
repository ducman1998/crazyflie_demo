"""Check server startup ordering with fake radios, without opening hardware links."""

from types import MethodType, SimpleNamespace

import pytest

from crazyflie_server_py import crazyflie_server as backend


@pytest.fixture
def startup(monkeypatch):
    """Provide the real startup methods with recorded firmware and ROS operations."""
    events = []
    handles = {}
    names = {'radio://0/20/2M/E7E7E7E702': 'cf2', 'radio://1/20/2M/E7E7E7E710': 'cf10'}
    cache = {f'{name}.params.kalman.resetEstimation': 1 for name in names.values()}
    for uri, name in names.items():
        param = SimpleNamespace(
            toc=SimpleNamespace(toc={
                'kalman': {'resetEstimation': SimpleNamespace(ctype='uint8_t')}}),
            set_value_raw=lambda parameter, kind, value, name=name:
                events.append(('write', name, parameter, kind, value)))
        handles[uri] = SimpleNamespace(
            cf=SimpleNamespace(param=param),
            wait_for_params=lambda name=name: events.append(('wait_for_params', name)))

    def set_parameters(parameters):
        events.append(('cache',))
        for parameter in parameters:
            cache[parameter.name] = parameter.value
        return [SimpleNamespace(successful=True) for _ in parameters]

    server = SimpleNamespace(
        uris=list(names), cf_dict={'all': 'all', **names},
        _ros_parameters={'firmware_params': {'reset_estimator_on_connect': True}},
        swarm=SimpleNamespace(
            _cfs=handles, query_all_values_on_connect=True,
            parallel_safe=lambda function: [function(handle) for handle in handles.values()]),
        _init_parameters=lambda: events.append(('parameters',)),
        _init_logging=lambda: events.append(('logging',)),
        _init_topics_and_services=lambda: events.append(('commands',)),
        _parameters_callback=lambda parameters: None,
        add_on_set_parameters_callback=lambda callback: events.append(('register_callback',)),
        has_parameter=lambda name: name in cache,
        set_parameters=set_parameters,
        get_logger=lambda: SimpleNamespace(info=lambda message: None))
    server._reset_estimators = MethodType(backend.CrazyflieServer._reset_estimators, server)
    monkeypatch.setattr(backend.time, 'sleep', lambda seconds: events.append(('sleep', seconds)))
    return server, events, cache


@pytest.mark.parametrize('query_all', [False, True])
def test_server_resets_enabled_radios_after_parameters_and_before_telemetry(startup, query_all):
    """Exercise both connection paths and verify every radio gets one complete pulse."""
    server, events, cache = startup
    server.swarm.query_all_values_on_connect = query_all
    backend.CrazyflieServer._initialize_swarm(server)
    assert [event for event in events if event[0] == 'wait_for_params'] == (
        [('wait_for_params', 'cf2'), ('wait_for_params', 'cf10')] if query_all else [])
    operations = [event for event in events if event[0] != 'wait_for_params']
    assert operations == [
        ('parameters',),
        ('write', 'cf2', 'kalman.resetEstimation', 0x08, 1),
        ('write', 'cf10', 'kalman.resetEstimation', 0x08, 1),
        ('sleep', 0.1),
        ('write', 'cf2', 'kalman.resetEstimation', 0x08, 0),
        ('write', 'cf10', 'kalman.resetEstimation', 0x08, 0),
        ('cache',), ('register_callback',), ('logging',), ('commands',)]
    assert all(value == 0 for value in cache.values())


def test_reset_can_be_explicitly_disabled(startup):
    """Keep an explicit opt-out for firmware that cannot use the Kalman reset."""
    server, events, _ = startup
    server._ros_parameters['firmware_params']['reset_estimator_on_connect'] = False
    backend.CrazyflieServer._initialize_swarm(server)
    assert not any(event[0] in ('write', 'sleep', 'cache') for event in events)
    assert events[-2:] == [('logging',), ('commands',)]


@pytest.mark.parametrize('kind', [None, 'float'])
def test_missing_or_wrong_reset_parameter_prevents_telemetry_and_commands(startup, kind):
    """Validate every TOC before resetting any member of the enabled swarm."""
    server, events, _ = startup
    toc = server.swarm._cfs[server.uris[-1]].cf.param.toc.toc
    toc['kalman'] = {} if kind is None else {'resetEstimation': SimpleNamespace(ctype=kind)}
    with pytest.raises(RuntimeError, match=r'cf10.*kalman.resetEstimation.*unavailable'):
        backend.CrazyflieServer._initialize_swarm(server)
    assert not any(event[0] in ('write', 'logging', 'commands') for event in events)


def test_failed_reset_does_not_expose_telemetry_or_commands(startup):
    """Propagate startup write failures instead of starting with a partial reset."""
    server, events, _ = startup

    def reject_clear(parameter, kind, value):
        if value == 0:
            raise RuntimeError('radio disconnected during reset')

    server.swarm._cfs[server.uris[-1]].cf.param.set_value_raw = reject_clear
    with pytest.raises(RuntimeError, match='radio disconnected during reset'):
        backend.CrazyflieServer._initialize_swarm(server)
    assert not any(event[0] in ('logging', 'commands') for event in events)
