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
    car = LaunchConfiguration('car')
    front = LaunchConfiguration('front')
    controller = LaunchConfiguration('controller')
    rear = LaunchConfiguration('rear')
    offset = LaunchConfiguration('offset')
    x_center = LaunchConfiguration('x_center')
    mpc2_rear = PythonExpression(["'", controller, "' == 'mpc2' and '", rear, "' != ''"])
    mpc2_front_only = PythonExpression(["'", controller, "' == 'mpc2' and '", rear, "' == ''"])
    use_mpc2 = PythonExpression(["'", controller, "' == 'mpc2'"])
    mpc2_yaml = os.path.join(get_package_share_directory('follower'), 'config', 'mpc2.yaml')

    args = [
        DeclareLaunchArgument('car', default_value='follower1'),
        DeclareLaunchArgument('front', default_value='leader'),
        DeclareLaunchArgument('rear', default_value=''),
        DeclareLaunchArgument('offset', default_value='-12.0'),
        DeclareLaunchArgument('x_center', default_value =PythonExpression(["'158.0' if '", LaunchConfiguration('car'), "' == 'follower2' else '179.0'"])),
        DeclareLaunchArgument('controller', default_value='mpc2',
                              description="'mpc2' (new) or 'mpc' (previous group)"),
    ]

    def node(executable, params=None, condition=None):
        return Node(package='follower', executable=executable, name=executable,
                    namespace=car, output='screen', parameters=params or [],
                    condition=condition)

    nodes = [
        node('distance3'),
        
        # new controller, with or without a car behind
        node('mpc2', [mpc2_yaml, {'rear_topic': rear}], condition=IfCondition(mpc2_rear)),
        node('mpc2', [mpc2_yaml], condition=IfCondition(mpc2_front_only)),
        # previous group's controller
        
        node('motor_driver', [{'max_power_limit': 0.40, 'max_pwm': 1650}]),
        node('pixy2_driver',[{'x_center': x_center}]),
        node('servo_driver', [{'middle_offset': offset}]),
        node('speed'),
    ]
    return LaunchDescription(args + nodes)
