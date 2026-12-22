# InverseKinematicsRP

How to use it:

## Build

```bash
cd ~/InverseKinematicsRP
source /opt/ros/jazzy/setup.bash
colcon build --packages-select manipulator_ik
```

Install packages if missing

```bash
sudo apt install ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui
```

## Usage

Open four terminals

### Terminal 1 (`robot_state_publisher`)

Source and boot the Robot State Publisher with an initial URDF

```bash
cd ~/InverseKinematicsRP
source /opt/ros/jazzy/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat src/manipulator_ik/Robots/3R-Planar-URDF.urdf)"
```

### Terminal 2 (RViz)

Boot Up RViz2

```bash
source /opt/ros/jazzy/setup.bash
rviz2
```

Impostae `Fixed Frame` su `base_link`. Aggiungi `RobotModel`, scegli la sorgente `Topic` e imposta `/robot_description`.

### Terminal 3 (Node IK)

After booting `robot_state_publisher` if using Rviz

```bash
cd ~/InverseKinematicsRP
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run manipulator_ik manipulator_ik_node 3R-Planar-URDF
```

Choose model from `src/manipulator_ik/Robots/` and use the name without extension
Rviz needs an URDF, but a DH model is usable too for the way i coded it.

### Terminal 4 (Targets and commands)

Changing the Target Position in `src/manipulator_ik/src/targetPosition.yaml`. 
Example for a 3R planar

```yaml
position: {x: 2.0, y: 0.1, z: 0.0}
```

Stanford uses `orientation` with `roll`, `pitch`, `yaw` in radians.

The Update happens calling a specific Trigger Service

```bash
cd ~/InverseKinematicsRP
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /EE_pos_update std_srvs/srv/Trigger "{}"
```

If converges Rviz shows the convergent configuration
To change the model it is possible to update the parameter

```bash
ros2 param set /manipulator_ik model_name RRP-flv-URDF
```
_publisher_gui` al posto del nodo IK. Gli slider muovono il robot senza chiamare il service.
