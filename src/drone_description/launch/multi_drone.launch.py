from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('drone_description')
    default_urdf = os.path.join(pkg_share, 'urdf', 'drone.urdf')
    default_world = os.path.join(pkg_share, 'worlds', 'drone_world.sdf')

    urdf_arg = DeclareLaunchArgument(
        'urdf_path',
        default_value=default_urdf,
        description='Path to the drone URDF file'
    )

    world_arg = DeclareLaunchArgument(
        'world_path',
        default_value=default_world,
        description='Path to the Gazebo world file'
    )

    urdf_path = LaunchConfiguration('urdf_path')
    world_path = LaunchConfiguration('world_path')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': ['-r ', world_path]}.items()
    )

    spawn_drone1 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'drone_world', '-name', 'drone1', '-file', urdf_path, '-x', '0.0', '-y', '0.0', '-z', '0.5'],
        namespace='drone1',
        output='screen'
    )

    spawn_drone2 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'drone_world', '-name', 'drone2', '-file', urdf_path, '-x', '2.0', '-y', '0.0', '-z', '0.5'],
        namespace='drone2',
        output='screen'
    )

    # Bridge camera image to ROS 2.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image'],
        output='screen'
    )

    delayed_spawning = TimerAction(
        period=5.0,
        actions=[spawn_drone1, spawn_drone2]
    )

    return LaunchDescription([
        urdf_arg,
        world_arg,
        gazebo,
        bridge,
        delayed_spawning
    ])