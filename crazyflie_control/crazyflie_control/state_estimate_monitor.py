"""Print estimated position, velocity and attitude for one drone."""

import rclpy
from rclpy.node import Node

from .lib.configuration import normalize_cf_id
from .lib.state_estimate import StateEstimateReader, StateEstimateUnavailable


def main(args=None):
    rclpy.init(args=args)
    node = Node('state_estimate_monitor')
    name = node.declare_parameter('crazyflie_id', 'cf1').value
    reader = StateEstimateReader(node, name)

    def report():
        try:
            state = reader.snapshot()
            node.get_logger().info(
                f'{normalize_cf_id(name)}: position={state.position.round(3)} m, '
                f'velocity={state.velocity.round(3)} m/s, '
                f'legacy rpy={state.attitude_deg.round(1)} deg, '
                f'body rates={state.angular_velocity.round(3)} rad/s')
        except StateEstimateUnavailable as error:
            node.get_logger().warning(str(error))

    node.create_timer(1.0, report)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
