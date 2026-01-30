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

    omni_name_arg = DeclareLaunchArgument(
        'omni_name',
        default_value='phantom',
        description='Namespace for ROS topics'
    )

    device_name_arg = DeclareLaunchArgument(
        'device_name',
        default_value='Default Device',
        description='Hardware device name configured in Geomagic Touch setup'
    )

    # Create the node
    omni_state_node = Node(
        package='omni_common',
        executable='omni_state',
        name='omni_state',
        namespace=LaunchConfiguration('omni_name'),
        output='screen',
        parameters=[{
            'device_name': LaunchConfiguration('device_name'),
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
        omni_name_arg,
        device_name_arg,
        omni_state_node
    ])
