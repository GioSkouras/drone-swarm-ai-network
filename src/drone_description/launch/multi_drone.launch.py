import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('drone_description')
    default_urdf = os.path.join(pkg_share, 'urdf', 'drone.urdf')
    default_world = os.path.join(pkg_share, 'worlds', 'drone_world.sdf')

    urdf_arg = DeclareLaunchArgument('urdf_path', default_value=default_urdf)
    world_arg = DeclareLaunchArgument('world_path', default_value=default_world)
    urdf_path = LaunchConfiguration('urdf_path')
    world_path = LaunchConfiguration('world_path')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': ['-r ', world_path]}.items()
    )

    doc = xacro.process_file(default_urdf)
    robot_desc = doc.toprettyxml(indent=' ')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='drone1',
        parameters=[{'robot_description': robot_desc,
                     'use_sim_time': True,
                     'frame_prefix': 'drone1/'}]
    )

    spawn_drone1 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'drone_world',
                   '-name', 'drone1',
                   '-file', urdf_path,
                   '-x', '-200.0',
                   '-y', '-200.0',
                   '-z', '5.0'],
        namespace='drone1'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/model/drone1/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/hero_car/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/hero_car/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',  # 🆕 drone odometry
            '/world/drone_world/set_pose@ros_gz_interfaces/srv/SetEntityPose',
        ],
        remappings=[
            ('/model/drone1/cmd_vel', '/drone1/cmd_vel'),
            ('/model/hero_car/cmd_vel', '/hero_car/cmd_vel'),
            ('/model/hero_car/odometry', '/odom'),
            ('/model/drone1/odometry', '/drone1/odom'),                  # 🆕 remap
        ],
        output='screen'
    )

    delayed_spawning = TimerAction(period=5.0, actions=[spawn_drone1])

    return LaunchDescription([
        urdf_arg,
        world_arg,
        gazebo,
        robot_state_publisher_node,
        bridge,
        delayed_spawning
    ])
