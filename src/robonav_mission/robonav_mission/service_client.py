
import sys
import argparse

import rclpy

from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger
from robonav_interfaces.srv import GetRobotStatus


class MissionServiceClient(Node):

    def __init__(self):
        super().__init__('mission_service_client')

        # Robot status client
        self.status_client = self.create_client(
            GetRobotStatus,
            '/get_robot_status'
        )

        # Stop robot client
        self.stop_client = self.create_client(
            Trigger,
            '/stop_robot'
        )

        # Reset robot client
        self.reset_client = self.create_client(
            Trigger,
            '/reset_robot'
        )

    def call_service(self, client, request):

        # Wait for the service server
        if not client.wait_for_service(timeout_sec=5.0):

            self.get_logger().error(
                'Service is unavailable'
            )

            return None

        # Send asynchronous request
        future = client.call_async(request)

        # Process callbacks until response arrives
        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=10.0
        )

        # Handle timeout
        if not future.done():

            client.remove_pending_request(future)

            self.get_logger().error(
                'Service response timed out'
            )

            return None

        # Retrieve response
        try:
            return future.result()

        except Exception as error:

            self.get_logger().error(
                f'Service call failed: {error}'
            )

            return None

    def get_robot_status(self):

        request = GetRobotStatus.Request()

        return self.call_service(
            self.status_client,
            request
        )

    def stop_robot(self):

        request = Trigger.Request()

        return self.call_service(
            self.stop_client,
            request
        )

    def reset_robot(self):

        request = Trigger.Request()

        return self.call_service(
            self.reset_client,
            request
        )

    def display_status(self, response):

        if response is None:
            return

        if not response.success:

            self.get_logger().error(
                response.message
            )

            return

        status = response.robot_status

        print('\n===== ROBOT STATUS =====')

        print(f'Robot: {status.robot_name}')
        print(f'Status: {status.status}')
        print(f'Enabled: {status.enabled}')

        print(
            f'Position: ({status.x:.2f}, '
            f'{status.y:.2f})'
        )

        print(f'Orientation: {status.theta:.2f}')

        print(
            f'Linear velocity: '
            f'{status.linear_velocity:.2f}'
        )

        print(
            f'Angular velocity: '
            f'{status.angular_velocity:.2f}'
        )

        print(
            f'Goal: ({response.goal_x:.2f}, '
            f'{response.goal_y:.2f})'
        )

        print(
            f'Distance remaining: '
            f'{response.distance_remaining:.2f}'
        )

        print(
            f'Goal reached: {response.goal_reached}'
        )

        print('========================\n')

    def display_result(self, response):

        if response is None:
            return

        if response.success:

            self.get_logger().info(
                response.message
            )

        else:

            self.get_logger().error(
                response.message
            )


def main(args=None):

    arguments = sys.argv if args is None else [
        sys.argv[0], *args
    ]

    parser = argparse.ArgumentParser(
        description='RoboNav mission service client'
    )

    parser.add_argument(
        'command',
        choices=['status', 'stop', 'reset']
    )

    options = parser.parse_args(
        remove_ros_args(args=arguments)[1:]
    )

    rclpy.init(args=args)

    node = MissionServiceClient()

    try:

        if options.command == 'status':

            response = node.get_robot_status()

            node.display_status(response)

        elif options.command == 'stop':

            response = node.stop_robot()

            node.display_result(response)

        elif options.command == 'reset':

            response = node.reset_robot()

            node.display_result(response)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
