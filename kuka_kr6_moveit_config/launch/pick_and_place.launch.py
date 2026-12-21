from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # Ładujemy tylko główne konfiguracje i OMPL
    moveit_config = (
        MoveItConfigsBuilder("kuka_kr6r900sixx_robot", package_name="kuka_kr6_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Składamy słownik zawierający TYLKO bezpieczne i wymagane parametry
    moveit_py_parameters = {}
    moveit_py_parameters.update(moveit_config.robot_description)
    moveit_py_parameters.update(moveit_config.robot_description_semantic)
    moveit_py_parameters.update(moveit_config.robot_description_kinematics)
    moveit_py_parameters.update(moveit_config.planning_pipelines)

    algorithm_node = Node(
        package='kuka_kr6_algorithm',
        executable='pick_and_place_node',
        output='screen',
        parameters=[
            moveit_py_parameters,
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([algorithm_node])