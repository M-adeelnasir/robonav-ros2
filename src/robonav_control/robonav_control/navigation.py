
import math


def normalize_angle(angle):
    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def calculate_navigation(
    current_x,
    current_y,
    current_theta,
    goal_x,
    goal_y,
    max_linear_speed,
    max_angular_speed,
    linear_gain,
    angular_gain,
    goal_tolerance
):

    # Calculate position difference
    dx = goal_x - current_x
    dy = goal_y - current_y

    # Calculate remaining distance
    distance = math.hypot(dx, dy)

    # Check whether goal has been reached
    if distance <= goal_tolerance:
        return 0.0, 0.0, distance, True

    # Calculate desired orientation
    target_angle = math.atan2(dy, dx)

    # Calculate heading error
    angle_error = normalize_angle(
        target_angle - current_theta
    )
    
    # 

    # Calculate angular velocity
    angular_velocity = angular_gain * angle_error

    # Limit angular velocity
    angular_velocity = max(
        -max_angular_speed,
        min(max_angular_speed, angular_velocity)
    )

    # Rotate first if heading error is too large
    if abs(angle_error) > 0.2:

        linear_velocity = 0.0

    else:

        # Proportional linear control
        linear_velocity = min(
            max_linear_speed,
            linear_gain * distance
        )

    return (
        linear_velocity,
        angular_velocity,
        distance,
        False
    )
