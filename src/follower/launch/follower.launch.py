import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # Examples:
    #   ros2 launch follower follower.launch.py car:=follower1 front:=leader controller:=mpc2
    #   ros2 launch follower follower.launch.py car:=follower2 front:=follower1 controller:=mpc2
    #   controller:=mpc  -> the previous group's MPC
    car = LaunchConfiguration('car')
    front = LaunchConfiguration('front')
    controller = LaunchConfiguration('controller')
    use_mpc2 = PythonExpression(["'", controller, "' == 'mpc2'"])
    mpc2_yaml = os.path.join(get_package_share_directory('follower'), 'config', 'mpc2.yaml')

    args = [
        DeclareLaunchArgument('car', default_value='follower1'),
        DeclareLaunchArgument('front', default_value='leader'),
        DeclareLaunchArgument('controller', default_value='mpc2',
                              description="'mpc2' (new) or 'mpc' (previous group)"),
    ]

    def node(executable, params=None, condition=None):
        return Node(package='follower', executable=executable, name=executable,
                    namespace=car, output='screen', parameters=params or [],
                    condition=condition)

    nodes = [
        node('distance3'),
        # new controller
        node('mpc2', [mpc2_yaml], condition=IfCondition(use_mpc2)),
        # previous group's controller
        node('mpc', [{'front_car': front, 'max_throttle': 0.60, 'start_throttle_max': 0.65}],
             condition=UnlessCondition(use_mpc2)),
        node('motor_driver', [{'max_power_limit': 0.40, 'max_pwm': 1650}]),
        node('pixy2_driver',[{'x_center': 179.0}] ),
        node('servo_driver', [{'middle_offset': -12.0}]),
        node('speed'),
    ]
    return LaunchDescription(args + nodes)
