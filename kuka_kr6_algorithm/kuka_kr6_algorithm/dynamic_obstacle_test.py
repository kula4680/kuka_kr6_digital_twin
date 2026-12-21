import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory

from moveit_configs_utils import MoveItConfigsBuilder
from moveit.planning import MoveItPy
from moveit.utils import create_params_file_from_dict

from geometry_msgs.msg import PoseStamped
import time
import subprocess

from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

class DynamicObstacleTest(Node):

    def __init__(self):
        super().__init__('dynamic_obstacle_test')

        self.get_logger().info('Inicjalizacja MoveItPy...')

        moveit_config = (
            MoveItConfigsBuilder(
                "kuka_kr6r900sixx_robot",
                package_name="kuka_kr6_moveit_config"
            )
            .planning_pipelines(pipelines=["ompl"])
            .to_moveit_configs()
        )

        moveit_config_dict = moveit_config.to_dict()

        moveit_config_dict["planning_pipelines"] = {
            "pipeline_names": ["ompl"]
        }

        moveit_config_dict["plan_request_params"] = {
            "planning_pipeline": "ompl",
            "planner_id": "RRTConnectkConfigDefault",
            "planning_attempts": 5,
            "planning_time": 5.0,
            "max_velocity_scaling_factor": 0.2,
            "max_acceleration_scaling_factor": 0.2,
        }

        moveit_config_dict["use_sim_time"] = True

        moveit_params_file = create_params_file_from_dict(
            moveit_config_dict,
            "/**"
        )

        self.moveit = MoveItPy(
            node_name="dynamic_obstacle_moveit",
            launch_params_filepaths=[moveit_params_file]
        )

        self.arm = self.moveit.get_planning_component("kuka_arm")
        
        self.psm = self.moveit.get_planning_scene_monitor()
        scene_context = self.psm.read_only()

        self.get_logger().info(
            f"Typ read_only: {type(scene_context)}"
        )

        self.get_logger().info(
            f"Metody read_only: "
            f"{[m for m in dir(scene_context) if not m.startswith('_')]}"
        )
        
        with self.psm.read_only() as scene:
            self.get_logger().info(
                f"Metody PlanningScene: "
                f"{[m for m in dir(scene) if not m.startswith('_')]}"
            )
        
        self.collision_object_pub = self.create_publisher(
            CollisionObject,
            "/collision_object",
            10
        )

        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/kuka_arm_controller/follow_joint_trajectory"
        )

        self.active_goal_handle = None
        self.cancel_timer = None
        self.obstacle_timer = None
        self.replanning_started = False
        self.replan_timer = None

        self.get_logger().info("Oczekiwanie na kontroler KUKA...")

        if not self.trajectory_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Kontroler KUKA nie jest dostępny!")

        self.get_logger().info("Kontroler KUKA jest dostępny.")
        self.get_logger().info("Inicjalizacja zakończona.")

    def plan_to_pose(
        self,
        x,
        y,
        z,
        qx=0.0,
        qy=1.0,
        qz=0.0,
        qw=0.0
    ):

        self.get_logger().info(
            f"Planowanie ruchu: X={x}, Y={y}, Z={z}"
        )

        pose_goal = PoseStamped()
        pose_goal.header.frame_id = "world"

        pose_goal.pose.position.x = x
        pose_goal.pose.position.y = y
        pose_goal.pose.position.z = z

        pose_goal.pose.orientation.x = qx
        pose_goal.pose.orientation.y = qy
        pose_goal.pose.orientation.z = qz
        pose_goal.pose.orientation.w = qw

        self.arm.set_start_state_to_current_state()

        self.arm.set_goal_state(
            pose_stamped_msg=pose_goal,
            pose_link="robotiq_tcp"
        )

        start_time = time.time()
        plan_result = self.arm.plan()
        planning_time = time.time() - start_time

        if not plan_result:
            self.get_logger().error(
                "Nie udało się zaplanować trajektorii."
            )
            return None

        self.get_logger().info(
            f"Planowanie zakończone sukcesem. "
            f"Czas: {planning_time:.4f} s"
        )

        return plan_result.trajectory

    def add_obstacle(self):

        obstacle = CollisionObject()

        obstacle.header.frame_id = "world"
        obstacle.id = "dynamic_obstacle"

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.4, 0.4, 0.4]

        obstacle.primitives.append(primitive)

        obstacle_pose = PoseStamped()
        obstacle_pose.header.frame_id = "world"

        obstacle_pose.pose.position.x = 0.55
        obstacle_pose.pose.position.y = 0.0
        obstacle_pose.pose.position.z = 0.15

        obstacle_pose.pose.orientation.w = 1.0

        obstacle.primitive_poses.append(
            obstacle_pose.pose
        )

        obstacle.operation = CollisionObject.ADD

        self.collision_object_pub.publish(obstacle)

        self.get_logger().info(
            "Dodano przeszkodę dynamic_obstacle do Planning Scene."
        )

    def add_gazebo_obstacle(self):

        sdf = """
        <sdf version="1.9">
        <model name="dynamic_obstacle">
            <static>true</static>
            <pose>0.55 0 0.15 0 0 0</pose>
            <link name="link">
            <collision name="collision">
                <geometry>
                <box>
                    <size>0.4 0.4 0.4</size>
                </box>
                </geometry>
            </collision>
            <visual name="visual">
                <geometry>
                <box>
                    <size>0.4 0.4 0.4</size>
                </box>
                </geometry>
                <material>
                <ambient>1 0 0 1</ambient>
                <diffuse>1 0 0 1</diffuse>
                </material>
            </visual>
            </link>
        </model>
        </sdf>
        """

        command = [
            "gz", "service",
            "-s", "/world/empty/create",
            "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", 'sdf: "' + sdf.replace("\n", "").replace('"', '\\"') + '"'
        ]

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=5
            )

            if result.returncode == 0 and "data: true" in result.stdout:
                self.get_logger().info(
                    "Dodano fizyczną przeszkodę do Gazebo."
                )
            else:
                self.get_logger().error(
                    f"Nie udało się dodać przeszkody do Gazebo. "
                    f"Kod: {result.returncode}, "
                    f"stdout: {result.stdout}, "
                    f"stderr: {result.stderr}"
                )

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "Przekroczono czas oczekiwania na usługę Gazebo."
            )

    def replan_trajectory(self):
        if self.replan_timer is not None:
            self.replan_timer.cancel()
            self.replan_timer = None

        if self.replanning_started:
            return

        self.replanning_started = True

        self.get_logger().warn(
            "Rozpoczynam ponowne planowanie z uwzględnieniem przeszkody."
        )

        trajectory = self.plan_to_pose(0.1, 0.1, 0.5)

        if trajectory is not None:
            self.log_trajectory(trajectory, "NOWA TRAJEKTORIA")

        if trajectory is None:
            self.get_logger().error(
                "Ponowne planowanie nie powiodło się."
            )
            return

        # Weryfikacja trajektorii w aktualnej Planning Scene
        with self.psm.read_only() as scene:
            invalid_index = []

            path_valid = scene.is_path_valid(
                trajectory,
                "kuka_arm",
                verbose=True,
                invalid_index=invalid_index
            )

        if path_valid:
            self.get_logger().info(
                "WERYFIKACJA: Trajektoria jest wolna od kolizji."
            )
        else:
            self.get_logger().error(
                f"WERYFIKACJA: Trajektoria zawiera kolizję! "
                f"Nieprawidłowy punkt: {invalid_index}"
            )

        self.get_logger().info(
            "Ponowne planowanie zakończone sukcesem."
        )

        self.execute_trajectory(trajectory)

    def execute_trajectory(self, trajectory):

        goal = FollowJointTrajectory.Goal()

        goal.trajectory = (
            trajectory.get_robot_trajectory_msg().joint_trajectory
        )

        if not goal.trajectory.points:
            self.get_logger().error("Trajektoria nie zawiera punktów.")
            return None

        self.get_logger().info(
            f"Wysyłanie trajektorii do kontrolera. "
            f"Liczba punktów: {len(goal.trajectory.points)}"
        )

        send_goal_future = self.trajectory_client.send_goal_async(goal)

        send_goal_future.add_done_callback(
            self.goal_response_callback
        )

        return send_goal_future

    def add_obstacle_during_motion(self):
        self.obstacle_timer.cancel()
        self.obstacle_timer = None

        self.get_logger().warn("Pojawienie się dynamicznej przeszkody!")

        self.add_gazebo_obstacle()
        time.sleep(0.5)
        self.add_obstacle()

        self.get_logger().warn(
            "Przeszkoda dodana. Anulowanie aktualnej trajektorii."
        )

        self.cancel_trajectory()

    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Kontroler odrzucił trajektorię.")
            return

        self.get_logger().info("Kontroler zaakceptował trajektorię.")

        self.active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.execution_result_callback)
        
        if not self.replanning_started:
            self.obstacle_timer = self.create_timer(
                1.0,
                self.add_obstacle_during_motion
            )

    def execution_result_callback(self, future):

        result = future.result()

        self.get_logger().info(
            f"STATUS ACTION: {result.status}"
        )

        self.get_logger().info(
            f"ERROR CODE: {result.result.error_code}"
        )

        if result.status == 4:
            self.get_logger().info(
                "Trajektoria wykonana poprawnie."
            )

        elif result.status == 5:
            self.get_logger().warn(
                "Pierwsza trajektoria została anulowana."
            )

            if not self.replanning_started:
                self.replan_timer = self.create_timer(
                    0.5,
                    self.replan_trajectory
                )

        else:
            self.get_logger().error(
                f"Trajektoria zakończona ze statusem: "
                f"{result.status}, "
                f"kod błędu: {result.result.error_code}"
            )

        if self.cancel_timer is not None:
            self.cancel_timer.cancel()
            self.cancel_timer = None

        self.active_goal_handle = None

    def cancel_trajectory(self):
        if self.cancel_timer is not None:
            self.cancel_timer.cancel()
            self.cancel_timer = None

        if self.active_goal_handle is None:
            self.get_logger().warn(
                "Brak aktywnej trajektorii do anulowania."
            )
            return

        self.get_logger().warn(
            "Anulowanie aktualnie wykonywanej trajektorii!"
        )

        cancel_future = (
            self.active_goal_handle.cancel_goal_async()
        )

        cancel_future.add_done_callback(
            self.cancel_response_callback
        )


    def cancel_response_callback(self, future):

        cancel_response = future.result()

        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info(
                "Kontroler przyjął żądanie anulowania trajektorii."
            )
        else:
            self.get_logger().warn(
                "Kontroler nie anulował trajektorii."
            )

    def log_trajectory(self, trajectory, label):

        joint_trajectory = (
            trajectory.get_robot_trajectory_msg().joint_trajectory
        )

        self.get_logger().info(
            f"--- {label} ---"
        )

        self.get_logger().info(
            f"Liczba punktów: {len(joint_trajectory.points)}"
        )

        for i, point in enumerate(joint_trajectory.points):
            positions = [
                round(position, 4)
                for position in point.positions
            ]

            self.get_logger().info(
                f"Punkt {i}: {positions}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = DynamicObstacleTest()
        trajectory = node.plan_to_pose(0.1, 0.1, 0.5)

        if trajectory is not None:
            node.log_trajectory(trajectory, "PIERWSZA TRAJEKTORIA")

        if trajectory is not None:
            node.get_logger().info(
                f"Test planowania zakończony. "
                f"Liczba punktów trajektorii: "
                f"{len(trajectory.get_robot_trajectory_msg().joint_trajectory.points)}"
            )

            node.get_logger().info(
                "Sprawdź, czy przestrzeń ruchu robota jest wolna."
            )

            node.get_logger().info(
                "Wykonanie trajektorii rozpocznie się za 5 sekund."
            )

            time.sleep(5)

            node.execute_trajectory(trajectory)


        else:
            node.get_logger().error("Test planowania nie powiódł się.")
        
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f"Błąd: {error}")

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()