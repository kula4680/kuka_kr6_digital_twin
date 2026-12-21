import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    description_package = get_package_share_directory(
        'kuka_kr6_description'
    )

    gazebo_package = get_package_share_directory(
        'ros_gz_sim'
    )

    # Opis robota przeznaczony wyłącznie dla Gazebo
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            os.path.join(
                description_package,
                'urdf',
                'kuka_gazebo.urdf.xacro'
            )
        ]),
        value_type=str
    )

    # Gazebo Harmonic
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_package,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': 'empty.sdf -r --physics-engine gz-physics-dartsim-plugin'
            #'gz_args': 'empty.sdf -r --physics-engine gz-physics-bullet-featherstone-plugin'
        }.items()
    )

    # Most zegara Gazebo -> ROS 2
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    # Robot State Publisher
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True}
        ],
        output='screen'
    )

    # Wstawienie robota do Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'kuka_kr6r900sixx_robot',
            '-z', '0.0'
        ],
        output='screen'
    )

    # Joint State Broadcaster
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # Kontroler ramienia KUKA
    load_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'kuka_arm_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # Kontroler chwytaka Robotiq
    load_gripper = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # Po wstawieniu robota uruchom broadcaster
    start_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_jsb]
        )
    )

    # Po broadcasterze uruchom kontrolery ramienia i chwytaka
    start_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_jsb,
            on_exit=[
                load_arm,
                load_gripper
            ]
        )
    )

    return LaunchDescription([
        gazebo_launch,
        clock_bridge,
        rsp_node,
        spawn_entity,
        start_jsb,
        start_controllers
    ])