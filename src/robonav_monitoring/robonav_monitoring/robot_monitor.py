
import rclpy

from rclpy.node import Node
from robonav_interfaces.msg import RobotStatus


class RobotMonitor(Node):

    def __init__(self):
        super().__init__('robot_monitor')

        self.status_subscription = self.create_subscription(
            RobotStatus,
            '/robot_status',
            self.status_callback,
            10
        )

        self.previous_status = None

        self.get_logger().info(
            'RoboNav monitoring node initialized'
        )

    def status_callback(self, message):

        # Detect changes in robot state
        if self.previous_status != message.status:

            self.get_logger().info(
                f'State changed: '
                f'{self.previous_status} -> '
                f'{message.status}'
            )

            self.previous_status = message.status

        # Display robot telemetry
        self.get_logger().info(
            f'Robot: {message.robot_name} | '
            f'Status: {message.status} | '
            f'Position: ({message.x:.2f}, '
            f'{message.y:.2f}) | '
            f'Theta: {message.theta:.2f} | '
            f'Linear: {message.linear_velocity:.2f} | '
            f'Angular: {message.angular_velocity:.2f}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = RobotMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
