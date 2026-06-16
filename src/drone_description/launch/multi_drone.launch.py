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

    # Load URDF via xacro
    doc = xacro.process_file(default_urdf)
    robot_desc = doc.toprettyxml(indent='  ')

    # Robot State Publisher for drone1 (publishes TF)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace='drone1',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
            'frame_prefix': 'drone1/' # Adds 'drone1/' prefix to link names
        }]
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

    # Bridges
    bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                # Clock for time sync
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                
                '/model/drone1/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/drone1/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
                '/model/drone1/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                '/model/drone1/imu@sensor_msgs/msg/Imu@gz.msgs.IMU',
                '/model/drone1/navsat@sensor_msgs/msg/NavSatFix@gz.msgs.NavSat',

                '/model/drone2/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/drone2/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
                '/model/drone2/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                '/model/drone2/imu@sensor_msgs/msg/Imu@gz.msgs.IMU',
                '/model/drone2/navsat@sensor_msgs/msg/NavSatFix@gz.msgs.NavSat',

                '/model/ambulance/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car1/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car2/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car3/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car4/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car5/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car6/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car7/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/car8/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
            ],
            remappings=[
                ('/model/drone1/cmd_vel', '/drone1/cmd_vel'),
                ('/model/drone2/cmd_vel', '/drone2/cmd_vel'),
                
                # Map Gazebo TF to ROS /tf
                ('/model/drone1/tf', '/tf'),
                ('/model/drone2/tf', '/tf'),
                
                ('/model/ambulance/cmd_vel', '/ambulance/cmd_vel'),
                ('/model/car1/cmd_vel', '/car1/cmd_vel'),
                ('/model/car2/cmd_vel', '/car2/cmd_vel'),
                ('/model/car3/cmd_vel', '/car3/cmd_vel'),
                ('/model/car4/cmd_vel', '/car4/cmd_vel'),
                ('/model/car5/cmd_vel', '/car5/cmd_vel'),
                ('/model/car6/cmd_vel', '/car6/cmd_vel'),
                ('/model/car7/cmd_vel', '/car7/cmd_vel'),
                ('/model/car8/cmd_vel', '/car8/cmd_vel'),
            ],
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
        robot_state_publisher_node,
        bridge,
        delayed_spawning
    ])