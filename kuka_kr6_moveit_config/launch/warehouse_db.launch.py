from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_warehouse_db_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("kuka_kr6r900sixx_robot", package_name="kuka_kr6_moveit_config").to_moveit_configs()
    return generate_warehouse_db_launch(moveit_config)
