"""Request onboard LED overrides without blocking flight control."""

from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter


class FlightLeds:
    """Set all onboard LEDs during flight and restore the firmware sequencer."""

    def __init__(self, node, drone_names, client=None):
        self.node = node
        self.names = tuple(drone_names)
        self.client = client or node.create_client(SetParameters, '/crazyflie_server/set_parameters')
        self.active_requested = False

    def set_active(self, active, names=None):
        """Queue a best-effort update; never wait in the flight-control path."""
        if not active and not self.active_requested:
            return
        # Remember an attempted activation, even if a partial write or lost reply
        # makes its outcome uncertain, so recovery still requests sequencer mode.
        if active:
            self.active_requested = True
        if not self.client.service_is_ready():
            self.node.get_logger().warning('LED update skipped: parameter service unavailable')
            return
        selected = self.names if names is None else tuple(names)
        if not selected:
            return
        value = 0xbf if active else 0
        request = SetParameters.Request(parameters=[
            Parameter(f'{name}.params.led.bitmask', value=value).to_parameter_msg()
            for name in selected])
        try:
            future = self.client.call_async(request)
        except Exception as error:
            self.node.get_logger().warning(f'LED update failed: {error}')
            return

        def completed(result):
            try:
                response = result.result()
                if (response is None or len(response.results) != len(request.parameters)
                        or any(not item.successful for item in response.results)):
                    raise RuntimeError('parameter update rejected or incomplete')
                if not active and set(selected) == set(self.names):
                    self.active_requested = False
            except Exception as error:
                self.node.get_logger().warning(f'LED update failed: {error}')

        future.add_done_callback(completed)
        return future
