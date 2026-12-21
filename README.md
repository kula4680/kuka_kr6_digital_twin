# KUKA KR6 R900 Sixx – Digital Twin (ROS 2 Jazzy)

Implementacja cyfrowego bliźniaka sześcioosiowego manipulatora antropomorficznego **KUKA KR6 R900 Sixx** z dwuszczękowym chwytakiem równoległym **Robotiq 2F-85** w środowisku **ROS 2 Jazzy Jalisco**, **Gazebo Harmonic** (silnik fizyczny DART) oraz **MoveIt 2**.

Repozytorium stanowi uzupełnienie pracy inżynierskiej zrealizowanej na Wydziale Inżynierii Mechanicznej i Robotyki AGH w Krakowie.

## Struktura repozytorium
- `kuka_kr6_description/` – opis struktury kinematycznej i dynamicznej (URDF/Xacro), siatki `.dae` / `.stl`, konfiguracja `controllers.yaml` oraz skrypty `display.launch.py` i `gazebo.launch.py`.
- `kuka_kr6_moveit_config/` – konfiguracja MoveIt 2 (`kuka_kr6r900sixx_robot.srdf`, pliki YAML, skrypty uruchomieniowe z integracją chwytaka).
- `kuka_kr6_algorithm/` – pakiet badawczy w Pythonie (`MoveItPy`) zawierający węzły `pick_and_place.py` (sekwencja *Pick and Place* i benchmark solverów IK) oraz `dynamic_obstacle_test.py` (test reakcji na dynamiczną przeszkodę i *replanning*).
- `results/` – surowe dane pomiarowe `.csv` z eksperymentów symulacyjnych:
  - `ik_benchmark_*.csv` – czasy wyznaczania rozwiązań IK (`kdl`, `trac_ik`, `bio_ik`, `pick_ik`),
  - `gazebo_error_*.csv` – uchyby pozycjonowania punktu TCP w Gazebo.

## Wymagania i zależności zewnętrzne
- System: **Ubuntu 24.04 LTS**
- Middleware i narzędzia: **ROS 2 Jazzy Jalisco**, **Gazebo Harmonic**, **MoveIt 2**, `gz_ros2_control`, `ros_gz_bridge`
- Pakiet zewnętrzny chwytaka: `robotiq_description` z oficjalnego repozytorium [PickNikRobotics/ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper) (nie jest kopiowany bezpośrednio do tego repozytorium, aby zachować rozdział autorstwa i licencji).

## Budowanie przestrzeni roboczej
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Zależność zewnętrzna (chwytak Robotiq 2F-85)
git clone [https://github.com/PickNikRobotics/ros2_robotiq_gripper.git](https://github.com/PickNikRobotics/ros2_robotiq_gripper.git)

# Pakiety z niniejszego repozytorium
git clone [https://github.com/kula4680/kuka_kr6_digital_twin.git](https://github.com/kula4680/kuka_kr6_digital_twin.git) temp_repo
cp -r temp_repo/kuka_kr6_description temp_repo/kuka_kr6_moveit_config temp_repo/kuka_kr6_algorithm .
rm -rf temp_repo

cd ~/ros2_ws
colcon build
source install/setup.bash

Uruchamianie

    Wstępna wizualizacja modelu w RViz2:
    Bash

    ros2 launch kuka_kr6_description display.launch.py

    Pełna symulacja w Gazebo Harmonic z MoveIt 2:
    Bash

    ros2 launch kuka_kr6_moveit_config demo_gazebo.launch.py

    Scenariusz Pick and Place / testy badawcze:
    Bash

    ros2 launch kuka_kr6_algorithm pick_and_place.launch.py

Uwagi techniczne

    Po zmianach w plikach Xacro/YAML należy przebudować przestrzeń roboczą (colcon build) i unikać pozostawiania zagnieżdżonych katalogów build/ lub install/ wewnątrz src/.

    Eksperyment z dynamiczną przeszkodą wykorzystuje programowo wywoływane dodanie obiektu do Gazebo oraz publikację na /collision_object w MoveIt 2 (bez czujników wizyjnych w pętli).
