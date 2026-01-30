from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    reference_frame_arg = DeclareLaunchArgument(
        'reference_frame',
        default_value='/map',
        description='Reference frame for pose data'
    )

    units_arg = DeclareLaunchArgument(
        'units',
        default_value='mm',
        description='Units for position measurements (mm, cm, dm, m)'
    )

    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='1000',
        description='Publishing rate in Hz'
    )

    # Left device node
    left_omni_node = Node(
        package='omni_common',
        executable='omni_state',
        name='omni_state',
        namespace='left_device',
        output='screen',
        parameters=[{
            'device_name': 'Left Device',
            'omni_name': 'phantom',
            'publish_rate': LaunchConfiguration('publish_rate'),
            'reference_frame': LaunchConfiguration('reference_frame'),
            'units': LaunchConfiguration('units'),
        }]
    )

    # Right device node
    right_omni_node = Node(
        package='omni_common',
        executable='omni_state',
        name='omni_state',
        namespace='right_device',
        output='screen',
        parameters=[{
            'device_name': 'Right Device',
            'omni_name': 'phantom',
            'publish_rate': LaunchConfiguration('publish_rate'),
            'reference_frame': LaunchConfiguration('reference_frame'),
            'units': LaunchConfiguration('units'),
        }]
    )

    return LaunchDescription([
        reference_frame_arg,
        units_arg,
        publish_rate_arg,
        left_omni_node,
        right_omni_node
    ])
