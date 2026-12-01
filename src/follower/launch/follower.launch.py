from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Which car this is, and which car it follows:
    #   ros2 launch follower follower.launch.py car:=follower1 front:=leader
    #   ros2 launch follower follower.launch.py car:=follower2 front:=follower1
    car = LaunchConfiguration('car')
    front = LaunchConfiguration('front')

    args = [
        DeclareLaunchArgument('car', default_value='follower1',
                              description='Name of this car (topic namespace)'),
        DeclareLaunchArgument('front', default_value='leader',
                              description='Name of the car in front'),
    ]

    # Every node runs in the namespace of the car, so the topic 'sonar_dist'
    # becomes /follower1/sonar_dist on follower 1 and /follower2/sonar_dist on follower 2.
    def node(executable, params=None):
        return Node(
            package='follower',
            executable=executable,
            name=executable,
            namespace=car,
            output='screen',
            parameters=params or [],
        )

    nodes = [
        node('distance3'),
        node('mpc', [{
            'front_car': front,
            # ---- SPEED LIMIT (follower) ----
            'max_throttle': 0.60,
            'start_throttle_max': 0.65,
        }]),
        node('motor_driver', [{
            'max_power_limit': 0.40,
            'max_pwm': 1650,
        }]),
        node('pixy2_driver'),
        node('servo_driver'),
        node('speed'),
    ]

    return LaunchDescription(args + nodes)