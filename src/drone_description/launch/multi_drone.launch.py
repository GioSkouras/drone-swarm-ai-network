import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    #paths to package gia na piasoume urdf,world kai ola ta assets.
    pkg_dir = get_package_share_directory('drone_description')
    default_urdf = os.path.join(pkg_dir, 'urdf', 'drone.urdf')
    default_drone2_urdf = os.path.join(pkg_dir, 'urdf', 'drone2.urdf')
    default_world = os.path.join(pkg_dir, 'worlds', 'drone_world.sdf')

    #args gia na mporei na allaxei urdf h world xwris na peiraksoume to file.
    urdf_arg = DeclareLaunchArgument('urdf_path', default_value=default_urdf)
    world_arg = DeclareLaunchArgument('world_path', default_value=default_world)
    urdf_path = LaunchConfiguration('urdf_path')
    world_path = LaunchConfiguration('world_path')

    #ksekinima tou gzbo mesa apo to ros_gz_sim, me to world pou dialexame.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': ['-r ', world_path]}.items()
    )

    #diavazoume ta urdf gia na ftiaksoume to robot_description pou thelei to state publisher.
    xacro_doc = xacro.process_file(default_urdf)
    robot_desc = xacro_doc.toprettyxml(indent=' ')
    drone2_xacro_doc = xacro.process_file(default_drone2_urdf)
    drone2_robot_desc = drone2_xacro_doc.toprettyxml(indent=' ')

    #state  publisher gia to prwto drone,gia na vgazei frames kai transforms sto ros.
    drone1_robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='drone1',
        parameters=[{'robot_description': robot_desc,
                     'use_sim_time': True,
                     'frame_prefix': 'drone1/'}]
    )

    # Idio setup gia to deutero drone, me diko tou namespace gia na min xete ta topics.
    drone2_robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='drone2',
        parameters=[{'robot_description': drone2_robot_desc,
                     'use_sim_time': True,
                     'frame_prefix': 'drone2/'}]
    )

    #spawn tou prwtou drone sto world se sygkekrimeno simio kai ypsos.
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

    #spawn tou deuteriou drone,ligotero konta gia na einai diaforetiki arxiki thesi.
    spawn_drone2 = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'drone_world',
                   '-name', 'drone2',
                   '-file', default_drone2_urdf,
                   '-x', '-185.0',
                   '-y', '-200.0',
                   '-z', '5.0'],
        namespace='drone2'
    )

    #bridge gia na pernane simantika topics apo gazbo se ros  kai antistrofa.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',#einai to clock pou stelnei to gazebo sto ros 2 gia na sinxroniszete to sim me to ros
            '/drone1/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',#einai to image raw pou stelnei to gazebo sto ros gia na sinxroniszete to sim me to ros
            '/drone2/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/model/drone1/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',#to cmd_vel to stelnei to ros sto gazbo gia na kinithoun ta drones
            '/model/drone2/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/hero_car/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',#to cmd_vel to stelnei to ros sto gazebo gia na kinithoun ta drones
            '/model/hero_car/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',#to odometry pou stelnei to gazebo sto ros gia na sinxroniszete to sim me to ros
            '/model/drone1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone2/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/world/drone_world/set_pose@ros_gz_interfaces/srv/SetEntityPose',#to set_pose to stelnei to ros sto gazebo gia na allaksei thesi ta drones
        ],
        remappings=[
            ('/drone1/camera/image_raw', '/camera/image_raw'),
            ('/model/drone1/cmd_vel', '/drone1/cmd_vel'),
            ('/model/drone2/cmd_vel', '/drone2/cmd_vel'),
            ('/model/hero_car/cmd_vel', '/hero_car/cmd_vel'),
            ('/model/hero_car/odometry', '/odom'),
            ('/model/drone1/odometry', '/drone1/odom'),
            ('/model/drone2/odometry', '/drone2/odom'),
        ],
        output='screen'
    )

    #pernei ligo xrono to gazebo na ksipnisei prin ginei to spawn ton drones.
    delayed_spawning = TimerAction(period=5.0, actions=[spawn_drone1, spawn_drone2])

    return LaunchDescription([
        urdf_arg,
        world_arg,
        gazebo,
        drone1_robot_state_publisher_node,
        drone2_robot_state_publisher_node,
        bridge,
        delayed_spawning
    ])
