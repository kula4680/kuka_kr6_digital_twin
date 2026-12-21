import time
import csv
import copy
from statistics import mean
from rclpy.parameter import Parameter
from tf2_ros import TransformException
import math

from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from moveit_configs_utils import MoveItConfigsBuilder
from moveit.planning import MoveItPy
from moveit.utils import create_params_file_from_dict

from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration


class PickAndPlaceBenchmark(Node):

    def __init__(self):
        super().__init__(
            "pick_and_place_benchmark",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )
        self.get_logger().info("Inicjalizacja środowiska MoveIt 2...")

        # --------------------------------------------------
        # Konfiguracja klienta akcji chwytaka
        # --------------------------------------------------

        self.gripper_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory"
        )

        # --------------------------------------------------
        # Konfiguracja MoveIt 2
        # --------------------------------------------------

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

        # Przygotowanie pliku parametrów MoveItPy
        moveit_params_file = create_params_file_from_dict(
            moveit_config_dict,
            "/**"
        )

        # Uruchomienie MoveItPy
        self.moveit_core = MoveItPy(
            node_name="pick_and_place_node",
            launch_params_filepaths=[moveit_params_file]
        )

        self.get_logger().info("MoveItPy został utworzony.")

        # --------------------------------------------------
        # Grupy planowania
        # --------------------------------------------------

        self.arm = self.moveit_core.get_planning_component(
            "kuka_arm"
        )

        self.gripper = self.moveit_core.get_planning_component(
            "gripper"
        )

        self.get_logger().info("MoveIt gotowy.")

        # Odczyt rzeczywistej pozycji TCP z TF
        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=True
        )

        self.error_results = []
        self.last_tf_stamp = 0.0
        # Nazwa aktualnie testowanego solvera
        self.solver_name = "BioIK"

    # ======================================================
    # Sterowanie chwytakiem Robotiq 2F-85
    # ======================================================

    def operate_gripper(self, target_position):

        if not 0.0 <= target_position <= 0.7929:
            self.get_logger().error(
                f"Nieprawidłowa pozycja chwytaka: {target_position}"
            )
            return False

        self.get_logger().info(
            f"Chwytak: pozycja docelowa {target_position} rad"
        )

        if not self.gripper_action_client.wait_for_server(
            timeout_sec=5.0
        ):
            self.get_logger().error(
                "Nie znaleziono serwera akcji chwytaka."
            )
            return False

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = [
            "robotiq_robotiq_85_left_knuckle_joint"
        ]

        point = JointTrajectoryPoint()
        point.positions = [target_position]
        point.time_from_start.sec = 3

        goal.trajectory.points.append(point)

        # Wysłanie celu
        send_goal_future = self.gripper_action_client.send_goal_async(
            goal
        )

        # Oczekiwanie bez uruchamiania drugiego executora
        deadline = time.monotonic() + 5.0

        while not send_goal_future.done():

            if time.monotonic() >= deadline:
                self.get_logger().error(
                    "Przekroczono czas oczekiwania na odpowiedź chwytaka."
                )
                return False

            time.sleep(0.01)

        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error(
                "Kontroler odrzucił komendę chwytaka."
            )
            return False

        self.get_logger().info(
            "Komenda chwytaka zaakceptowana."
        )

        # Oczekiwanie na zakończenie ruchu
        result_future = goal_handle.get_result_async()

        deadline = time.monotonic() + 10.0

        while not result_future.done():

            if time.monotonic() >= deadline:
                self.get_logger().error(
                    "Przekroczono czas wykonania ruchu chwytaka."
                )
                return False

            time.sleep(0.01)

        result = result_future.result().result

        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f"Błąd wykonania ruchu chwytaka: {result.error_string}"
            )
            return False

        self.get_logger().info(
            f"Chwytak osiągnął pozycję {target_position} rad."
        )

        return True

    # ======================================================
    # Planowanie i wykonywanie ruchu ramienia KUKA
    # ======================================================

    def move_to_pose(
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

        # Przygotowanie celu TCP
        pose_goal = PoseStamped()
        pose_goal.header.frame_id = "world"

        pose_goal.pose.position.x = x
        pose_goal.pose.position.y = y
        pose_goal.pose.position.z = z

        pose_goal.pose.orientation.x = qx
        pose_goal.pose.orientation.y = qy
        pose_goal.pose.orientation.z = qz
        pose_goal.pose.orientation.w = qw

        # Ustawienie stanu początkowego i celu
        self.arm.set_start_state_to_current_state()

        self.arm.set_goal_state(
            pose_stamped_msg=pose_goal,
            pose_link="robotiq_tcp"
        )

        # Planowanie trajektorii
        start_time = time.time()
        plan_result = self.arm.plan()
        planning_time = time.time() - start_time

        if not plan_result:
            self.get_logger().error(
                "Nie udało się zaplanować trajektorii."
            )
            return False

        self.get_logger().info(
            f"Planowanie zakończone sukcesem. "
            f"Czas: {planning_time:.4f} s"
        )

        # Zapamiętanie timestampu TF przed ruchem
        # Pobranie aktualnej pozycji TCP przed ruchem

        initial_position = self.get_tcp_position()

        if initial_position is None:
            self.get_logger().error(
                "Nie można pobrać początkowej transformacji TCP. "
                "Przerywam pomiar."
            )
            return False

        # Timestamp pobrany bezpośrednio z początkowej transformacji
        previous_tf_stamp = initial_position[3]

        self.get_logger().info(
            f"Timestamp TF przed ruchem: {previous_tf_stamp:.6f}"
        )

        self.get_logger().info(
            f"Timestamp TF przed ruchem: {previous_tf_stamp:.6f}"
        )


        # Wykonanie trajektorii
        self.get_logger().info(
            "Wysyłam trajektorię do kuka_arm_controller..."
        )

        execution_result = self.moveit_core.execute(
            plan_result.trajectory,
            controllers=["kuka_arm_controller"]
        )

        if execution_result:
            self.get_logger().info(
                "Ruch robota wykonany pomyślnie."
            )

            # Oczekiwanie na aktualizację TF do pozycji docelowej
            # --------------------------------------------------
            # Pomiar uchybu pozycji TCP
            # --------------------------------------------------

            actual_position = self.wait_for_stable_tcp(
                min_stamp=previous_tf_stamp
            )

            if actual_position is None:

                self.get_logger().warning(
                    "Nie udało się ustabilizować pozycji TCP. "
                    "Pomiar pominięty."
                )

                return True

            # Rzeczywista pozycja TCP
            actual_x, actual_y, actual_z = actual_position

            # Uchyb w poszczególnych osiach
            error_x = x - actual_x
            error_y = y - actual_y
            error_z = z - actual_z

            # Całkowity uchyb przestrzenny
            total_error = math.sqrt(
                error_x**2 +
                error_y**2 +
                error_z**2
            )

            # Zapis wyników
            self.error_results.append({

                "solver": self.solver_name,

                "target_x": x,
                "target_y": y,
                "target_z": z,

                "actual_x": actual_x,
                "actual_y": actual_y,
                "actual_z": actual_z,

                "error_x_mm": error_x * 1000,
                "error_y_mm": error_y * 1000,
                "error_z_mm": error_z * 1000,

                "total_error_mm": total_error * 1000

            })

            # Wyświetlenie wyników
            self.get_logger().info(
                f"SOLVER: {self.solver_name} | "
                f"UCHYB TCP: "
                f"X={error_x*1000:.3f} mm, "
                f"Y={error_y*1000:.3f} mm, "
                f"Z={error_z*1000:.3f} mm, "
                f"CAŁKOWITY={total_error*1000:.3f} mm"
            )

            return True

        self.get_logger().error(
            "Wykonanie trajektorii nie powiodło się."
        )

        return False


    def run_ik_benchmark(self, repetitions=50):

        self.get_logger().info("ROZPOCZYNAM BENCHMARK IK")

        robot_model = self.moveit_core.get_robot_model()

        targets = [
            ("above_A", 0.5, 0.2, 0.30),
            ("pick_A", 0.5, 0.2, 0.07),
            ("above_B", -0.8, -0.3, 0.30),
            ("place_B", -0.8, -0.3, 0.07),
        ]

        results = []

        for name, x, y, z in targets:

            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z

            pose.orientation.x = 0.0
            pose.orientation.y = 1.0
            pose.orientation.z = 0.0
            pose.orientation.w = 0.0

            times = []
            successes = 0

            for i in range(repetitions):

                robot_state = RobotState(robot_model)
                robot_state.set_to_default_values()

                start = time.perf_counter()

                success = robot_state.set_from_ik(
                    "kuka_arm",
                    pose,
                    "robotiq_tcp",
                    0.2
                )

                elapsed = time.perf_counter() - start

                times.append(elapsed)

                if success:
                    successes += 1

            result = {
                "target": name,
                "successes": successes,
                "attempts": repetitions,
                "success_rate": successes / repetitions * 100,
                "average_time_ms": mean(times) * 1000,
                "min_time_ms": min(times) * 1000,
                "max_time_ms": max(times) * 1000,
            }

            results.append(result)

            self.get_logger().info(
                f"{name}: {successes}/{repetitions} sukcesów | "
                f"Skuteczność: {result['success_rate']:.1f}% | "
                f"Średni czas: {result['average_time_ms']:.3f} ms"
            )

        filename = "ik_benchmark_bio_ik.csv"

        with open(filename, "w", newline="") as file:

            writer = csv.DictWriter(
                file,
                fieldnames=results[0].keys()
            )

            writer.writeheader()
            writer.writerows(results)

        self.get_logger().info(
            f"Wyniki benchmarku zapisano w {filename}"
        )

    def save_error_results(self):

        if not self.error_results:
            self.get_logger().warning("Brak wyników pomiaru uchybu.")
            return

        filename = f"gazebo_error_{self.solver_name.lower().replace('-', '_')}.csv"

        with open(filename, "w", newline="") as file:

            writer = csv.DictWriter(
                file,
                fieldnames=self.error_results[0].keys()
            )

            writer.writeheader()
            writer.writerows(self.error_results)

        self.get_logger().info(
            f"Wyniki pomiarów zapisano w {filename}"
        )


    # ======================================================
    # Oczekiwanie na ustabilizowanie pozycji TCP
    # ======================================================

    def wait_for_stable_tcp(
        self,
        min_stamp,
        timeout=15.0,
        stable_samples=10,
        stability_threshold=0.0005
    ):
        deadline = time.monotonic() + timeout

        last_stamp = min_stamp
        positions = []

        self.get_logger().info(
            "Oczekiwanie na aktualną i ustabilizowaną pozycję TCP..."
        )

        while time.monotonic() < deadline:

            sample = self.get_tcp_position()

            if sample is None:
                time.sleep(0.01)
                continue

            x, y, z, stamp = sample

            # Przyjmujemy wyłącznie nowe transformacje
            if stamp <= last_stamp:
                time.sleep(0.01)
                continue

            last_stamp = stamp

            positions.append((x, y, z))

            if len(positions) > stable_samples:
                positions.pop(0)

            if len(positions) < stable_samples:
                continue

            # Średnia pozycja TCP
            mean_position = tuple(
                mean(p[i] for p in positions)
                for i in range(3)
            )

            # Maksymalna odległość między dowolnymi próbkami
            max_spread = 0.0

            for i in range(len(positions)):
                for j in range(i + 1, len(positions)):

                    distance = math.sqrt(
                        sum(
                            (positions[i][k] - positions[j][k]) ** 2
                            for k in range(3)
                        )
                    )

                    max_spread = max(max_spread, distance)

            if max_spread <= stability_threshold:

                self.get_logger().info(
                    "Pozycja TCP ustabilizowana."
                )

                self.get_logger().info(
                    f"Średnia pozycja TCP: "
                    f"X={mean_position[0]:.6f}, "
                    f"Y={mean_position[1]:.6f}, "
                    f"Z={mean_position[2]:.6f}"
                )

                self.get_logger().info(
                    f"Rozrzut próbek: {max_spread * 1000:.4f} mm"
                )

                return mean_position

            time.sleep(0.01)

        self.get_logger().error(
            "Nie udało się ustabilizować pozycji TCP."
        )

        self.get_logger().error(
            f"Ostatni timestamp: {last_stamp:.6f}"
        )

        self.get_logger().error(
            f"Wymagany timestamp: większy niż {min_stamp:.6f}"
        )

        return None

    def get_tcp_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "world",
                "robotiq_tcp",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1)
            )

            position = transform.transform.translation
            stamp = transform.header.stamp

            timestamp = stamp.sec + stamp.nanosec * 1e-9

            if timestamp <= 0.0:
                return None

            return (
                position.x,
                position.y,
                position.z,
                timestamp
            )

        except TransformException as error:
            self.get_logger().debug(
                f"Nie udało się odczytać TCP: {error}"
            )
            return None

    # ======================================================
    # Test ramienia i chwytaka
    # ======================================================

    def run_benchmark(self):

        # 1. Ustawienie robota nad sześcianem
        if not self.move_to_pose(0.5, 0.2, 0.3):
            return

        # 2. Otwarcie chwytaka
        if not self.operate_gripper(0.0):
            return

        time.sleep(1.0)

        # 3. Opuszczenie chwytaka do pozycji chwytania
        if not self.move_to_pose(0.5, 0.2, 0.07):
            return

        # 4. Zamknięcie chwytaka do wybranego kąta
        if not self.operate_gripper(0.4):
            return

        time.sleep(1.0)

        # 5. Podniesienie chwytaka z sześcianem
        if not self.move_to_pose(0.5, 0.2, 0.3):
            return

        self.get_logger().info("Zakończono sekwencję chwytania.")

        # 6. Transport klocka do punktu B
        if not self.move_to_pose(-0.8, -0.3, 0.3):
            return

        # 7. Opuszczenie klocka w punkcie B
        if not self.move_to_pose(-0.8, -0.3, 0.07):
            return

        time.sleep(0.5)

        # 8. Otwarcie chwytaka - zwolnienie klocka
        if not self.operate_gripper(0.0):
            return

        time.sleep(1.0)

        # 9. Podniesienie chwytaka
        if not self.move_to_pose(-0.8, -0.3, 0.3):
            return

        # 10. Powrót do pozycji HOME
        # Na razie przyjmujemy pozycję nad punktem A
        if not self.move_to_pose(0.5, 0.2, 0.3):
            return

        self.get_logger().info("PICK AND PLACE ZAKOŃCZONE!")
        self.save_error_results()


def main(args=None):

    rclpy.init(args=args)

    benchmark_node = None

    try:
        benchmark_node = PickAndPlaceBenchmark()
        benchmark_node.run_benchmark()
        #benchmark_node.run_ik_benchmark(repetitions=50)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        if benchmark_node is not None:
            benchmark_node.get_logger().error(
                f"Wystąpił błąd: {error}"
            )
        else:
            print(f"Błąd inicjalizacji: {error}")

    finally:
        if benchmark_node is not None:
            benchmark_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()