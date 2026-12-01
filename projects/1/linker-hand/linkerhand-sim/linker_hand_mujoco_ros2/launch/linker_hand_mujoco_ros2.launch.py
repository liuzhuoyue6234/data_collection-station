from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hand_type',
            default_value='right',
            description='Hand side: right or left'
        ),
        DeclareLaunchArgument(
            'hand_joint',
            default_value='L6',
            description='Hand joint model: L6, L7, L10, L20, L21'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run in headless streaming mode (port 8081) or desktop 3D viewer'
        ),
        DeclareLaunchArgument(
            'topic_hz',
            default_value='30',
            description='Topic publish rate'
        ),
        DeclareLaunchArgument(
            'is_touch',
            default_value='true',
            description='Touch sensor flag'
        ),
        DeclareLaunchArgument(
            'dual_hands',
            default_value='true',
            description='Dual hands mode (Left Inspire Hand + Right Linker Hand)'
        ),
        Node(
            package='linker_hand_mujoco_ros2',
            executable='linker_hand_mujoco_ros2_node',
            name='linker_hand_mujoco_ros2_node',
            output='screen',
            parameters=[{
                'hand_type': LaunchConfiguration('hand_type'),
                'hand_joint': LaunchConfiguration('hand_joint'),
                'headless': LaunchConfiguration('headless'),
                'topic_hz': LaunchConfiguration('topic_hz'),
                'is_touch': LaunchConfiguration('is_touch'),
                'dual_hands': LaunchConfiguration('dual_hands'),
            }],
        ),
    ])
