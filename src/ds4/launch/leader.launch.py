import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    # --- NODE 1 CONFIGURATION ---
    node1 = Node(
        package='joy',       # The name of the package where the node is defined
        executable='joy_node', # The name of the executable (defined in setup.py or CMakeLists.txt)
        name='joy_name',      # (Optional) Overwrite the node name
        output='screen',                # Logs output to the console
        parameters=[
            {'param_name': 'value'}     # (Optional) Dictionary for parameters
        ]
    )

    # --- NODE 2 CONFIGURATION ---
    node2 = Node(
        package='ds4',       # Can be the same package as Node 1
        executable='ds4_pub',
        name='ds4_pub',
        output='screen',
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node3 = Node(
        package='ds4',       # Can be the same package as Node 1
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        parameters=[{'middle_offset': 3.0}],
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node4 = Node(
        package='ds4',       # Can be the same package as Node 1
        executable='motor_driver',
        name='motor_driver',
        output='screen',
        parameters=[{'max_power': 0.10}]
        # remappings=[                  # (Optional) Remap topics if necessary
        #     ('/old_topic', '/new_topic')
        # ]
    )

    node5 = Node(
        package='ds4',       # Can be the same package as Node 1
        executable='speed',
        name='speed',
        namespace='leader',
        output='screen',
        
    )


    # --- RETURN LAUNCH DESCRIPTION ---
    return LaunchDescription([
        node1,
        node2,
        node3,
        node4,
        node5
    ])