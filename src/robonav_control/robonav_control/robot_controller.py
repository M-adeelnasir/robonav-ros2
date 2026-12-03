
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

from std_srvs.srv import Trigger
from rclpy.parameter import Parameter

from std_srvs.srv import Empty
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

import math
from rcl_interfaces.msg import SetParametersResult
from robonav_interfaces.msg import RobotStatus

from robonav_control.navigation import calculate_navigation

from robonav_interfaces.srv import GetRobotStatus


class RobotController(Node):

    def __init__(self):
        super().__init__('robot_controller')
        
        self.add_on_set_parameters_callback(
            self.parameter_callback
        )
        
        # Navigation destination
        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 7.0)

        # Speed limits
        self.declare_parameter('max_linear_speed', 2.0)
        self.declare_parameter('max_angular_speed', 1.5)

        # Controller gains
        self.declare_parameter('linear_gain', 1.0)
        self.declare_parameter('angular_gain', 4.0)

        # Goal completion tolerance
        self.declare_parameter('goal_tolerance', 0.1)

        # Start with movement disabled
        self.declare_parameter('enabled', False)

        # Store robot's current position
        self.current_pose = None
        
        self.goal_reached = False
        
        
        self.status_service = self.create_service(
            GetRobotStatus,
            '/get_robot_status',
            self.get_robot_status_callback
        )
        self.stop_service = self.create_service(
            Trigger,
            '/stop_robot',
            self.stop_robot_callback
        )
        
        self.reset_client_group = MutuallyExclusiveCallbackGroup()

        self.reset_client = self.create_client(
            Empty,
            '/reset',
            callback_group=self.reset_client_group
        )
        
        self.reset_service = self.create_service(
            Trigger,
            '/reset_robot',
            self.reset_robot_callback
        )
        
        self.status_publisher = self.create_publisher(
             RobotStatus,
            '/robot_status',
            10
        )

        # Create publisher
        self.velocity_publisher = self.create_publisher(
            Twist,
            '/turtle1/cmd_vel',
            10
        )
        
        

        # Create subscriber
        self.pose_subscription = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10
        )

        # Create control loop
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )
        
        self.status_timer = self.create_timer(
           1.0,
           self.publish_status
        )

        self.get_logger().info(
            'RoboNav controller initialized'
        )

    def pose_callback(self, message):

        self.current_pose = message


    def control_loop(self):

        message = Twist()

        # Wait until robot position is available
        if self.current_pose is None:
            return

        # Stop when navigation is disabled
        if not self.get_parameter('enabled').value:

            self.goal_reached = False
            self.velocity_publisher.publish(message)

            return

        # Calculate navigation commands
        linear, angular, distance, reached = calculate_navigation(

            current_x=self.current_pose.x,
            current_y=self.current_pose.y,
            current_theta=self.current_pose.theta,

            goal_x=self.get_parameter('goal_x').value,
            goal_y=self.get_parameter('goal_y').value,

            max_linear_speed=self.get_parameter(
                'max_linear_speed'
            ).value,

            max_angular_speed=self.get_parameter(
                'max_angular_speed'
            ).value,

            linear_gain=self.get_parameter(
                'linear_gain'
            ).value,

            angular_gain=self.get_parameter(
                'angular_gain'
            ).value,

            goal_tolerance=self.get_parameter(
                'goal_tolerance'
            ).value
        )

        # Log goal completion once
        if reached and not self.goal_reached:

            self.get_logger().info(
                f'Goal reached. Remaining distance: '
                f'{distance:.3f}'
            )

        self.goal_reached = reached

        # Publish movement command
        message.linear.x = float(linear)
        message.angular.z = float(angular)

        self.velocity_publisher.publish(message)

    

    def parameter_callback(self, parameters):

        limits = {
            'goal_x': (0.5, 10.5),
            'goal_y': (0.5, 10.5),
            'max_linear_speed': (0.1, 3.0),
            'max_angular_speed': (0.1, 3.0),
            'linear_gain': (0.1, 5.0),
            'angular_gain': (0.1, 10.0),
            'goal_tolerance': (0.01, 0.5),
        }

        for parameter in parameters:

            if parameter.name in limits:

                minimum, maximum = limits[parameter.name]

                if (
                    not isinstance(parameter.value, float)
                    or not math.isfinite(parameter.value)
                    or not minimum <= parameter.value <= maximum
                ):

                    return SetParametersResult(
                        successful=False,
                        reason=(
                            f'{parameter.name} must be '
                            f'a double between {minimum} '
                            f'and {maximum}'
                        )
                    )

        return SetParametersResult(
            successful=True
        )



    def build_robot_status(self):

        if self.current_pose is None:
            return None

        message = RobotStatus()

        message.robot_name = 'turtle1'

        message.x = float(self.current_pose.x)
        message.y = float(self.current_pose.y)
        message.theta = float(self.current_pose.theta)

        message.linear_velocity = float(
            self.current_pose.linear_velocity
        )

        message.angular_velocity = float(
            self.current_pose.angular_velocity
        )

        message.enabled = self.get_parameter(
            'enabled'
        ).value

        if not message.enabled:

            message.status = 'DISABLED'

        elif self.goal_reached:

            message.status = 'GOAL_REACHED'

        elif (
            abs(message.linear_velocity) > 0.01
            or abs(message.angular_velocity) > 0.01
        ):

            message.status = 'MOVING'

        else:

            message.status = 'IDLE'

        return message


    def publish_status(self):

        message = self.build_robot_status()

        if message is not None:

            self.status_publisher.publish(message)


    def get_robot_status_callback(
        self,
        request,
        response
    ):

        robot_status = self.build_robot_status()

        # Check whether robot data is available
        if robot_status is None:

            response.success = False

            response.message = (
                'Robot position is not available yet'
            )

            return response

        # Read the current destination
        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value

        # Calculate remaining distance
        dx = goal_x - robot_status.x
        dy = goal_y - robot_status.y

        distance = math.hypot(dx, dy)

        # Construct the service response
        response.success = True

        response.message = (
            'Robot status retrieved successfully'
        )

        response.robot_status = robot_status

        response.goal_x = float(goal_x)
        response.goal_y = float(goal_y)

        response.distance_remaining = float(distance)

        response.goal_reached = self.goal_reached

        self.get_logger().info(
            'Robot status service called'
        )

        return response



    def stop_robot_callback(self, request, response):

        # Disable navigation programmatically
        results = self.set_parameters([
            Parameter(
                'enabled',
                Parameter.Type.BOOL,
                False
            )
        ])

        # Check whether the update was accepted
        if not results[0].successful:

            response.success = False
            response.message = results[0].reason

            return response

        # Clear navigation completion state
        self.goal_reached = False

        # Immediately publish zero velocity
        stop_message = Twist()

        self.velocity_publisher.publish(
            stop_message
        )

        # Construct service response
        response.success = True

        response.message = (
            'Robot navigation stopped successfully'
        )

        self.get_logger().info(
            'Stop robot service called'
        )

        return response



    async def reset_robot_callback(self, request, response):

        # Step 1: Disable navigation
        results = self.set_parameters([
            Parameter(
                'enabled',
                Parameter.Type.BOOL,
                False
            )
        ])

        if not results[0].successful:

            response.success = False
            response.message = results[0].reason

            return response

        # Step 2: Clear navigation state
        self.goal_reached = False

        # Step 3: Stop robot movement
        self.velocity_publisher.publish(Twist())

        # Step 4: Check simulator service availability
        if not self.reset_client.service_is_ready():

            response.success = False
            response.message = (
                'Turtlesim reset service is unavailable'
            )

            return response

        # Step 5: Create reset request
        reset_request = Empty.Request()

        try:

            # Step 6: Send asynchronous request
            future = self.reset_client.call_async(
                reset_request
            )

            # Step 7: Wait for service completion
            await future

        except Exception as error:

            response.success = False
            response.message = f'Reset failed: {error}'

            return response

        # Step 8: Clear stored robot position
        self.current_pose = None

        # Step 9: Return successful response
        response.success = True
        response.message = (
            'Robot reset successfully'
        )

        self.get_logger().info(
            'Robot reset successfully'
        )

        return response


def main(args=None):

    rclpy.init(args=args)

    node = RobotController()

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
