import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    # --- NODE 1 CONFIGURATION ---
    node1 = Node(
        package='follower1',       # The name of the package where the node is defined
        executable='distance3', # The name of the executable (defined in setup.py or CMakeLists.txt)
        name='distance3',      # (Optional) Overwrite the node name
        output='screen',                # Logs output to the console
        parameters=[
            {'param_name': 'value'}     # (Optional) Dictionary for parameters
        ]
    )

    # --- NODE 2 CONFIGURATION ---
    node2 = Node(
        package='follower1',       # Can be the same package as Node 1
        executable='mpc',
        name='mpc',
        output='screen',
        parameters=[{'max_throttle': 0.60, 'start_throttle_max': 0.65}],   # 1500 + 0.60*0.40*500 = 1620 us
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node3 = Node(
        package='follower1',       # Can be the same package as Node 1
        executable='motor_driver',
        name='motor_driver',
        output='screen',
        parameters=[{'max_power_limit': 0.40, 'max_pwm': 1650}],
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node4 = Node(
        package='follower1',       # Can be the same package as Node 1
        executable='pixy2_driver',
        name='pixy2_driver',
        output='screen',
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node5 = Node(
        package='follower1',       # Can be the same package as Node 1
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node6 = Node(
        package='follower1',       # Can be the same package as Node 1
        executable='speed',
        name='speed',
        output='screen',
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    # --- RETURN LAUNCH DESCRIPTION ---
    return LaunchDescription([
        node1,
        node2,
        node3,
        node4,
        node5,
        node6,
    ])