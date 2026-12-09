# ROS 2 Assignment 3 — Autonomous Pick-and-Place with Action Servers & Kinematics

This workspace builds directly on **ROS 2 Assignment 2** (`arm_description`, `arm_gazebo`, `arm_controller`, `arm_hardware_bridge`, and Arduino `firmware`) and adds autonomous pick-and-place execution using:

1. **Custom Action Interface (`arm_interfaces/action/PickAndPlace.action`)**
2. **Denavit–Hartenberg (DH) Forward Kinematics (FK)** and **Analytical Inverse Kinematics (IK)** (`arm_controller/kinematics.py`)
3. **Autonomous Pick-and-Place Action Server (`arm_controller/pick_and_place_server.py`)** advertising `/pick_and_place`
4. **Updated 4-DOF Arm + Articulated Parallel Gripper URDF** matching the Assignment 3 link dimensions (`7.1 cm`, `10 cm`, `12.8 cm`, `7 cm`, `11 cm`)

---

## Workspace Structure

```text
ROS2_Assignment3/
├── firmware/
│   └── arm_servo_controller/arm_servo_controller.ino
└── src/
    ├── arm_interfaces/              # Custom PickAndPlace.action interface
    │   └── action/PickAndPlace.action
    ├── arm_description/             # Updated URDF (Lab 3 dimensions + gripper + ee_tip) & RViz config
    ├── arm_gazebo/                  # Gazebo world, gz_bridge.yaml, and launch files
    │   └── launch/
    │       ├── pick_and_place.launch.py  # One-command full autonomous stack
    │       ├── sim.launch.py
    │       └── full_pipeline.launch.py
    ├── arm_controller/              # Kinematics, Action Server, Trajectory Adapter, and Lab 2 GUI
    │   └── arm_controller/
    │       ├── kinematics.py
    │       ├── pick_and_place_server.py
    │       ├── gz_trajectory_adapter.py
    │       ├── trajectory_publisher.py
    │       └── arm_gui.py
    └── arm_hardware_bridge/         # Arduino serial bridge (/arm_controller/joint_trajectory -> serial)
```

---

## How to Build and Run (WSL Ubuntu)

### 1. Build the Workspace

```bash
cd ~/ROS2_Assignment3
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Autonomous Repeating Pick-and-Place (Single Command)

**Starts Gazebo + RViz2 + Action Server + Serial Bridge + Continuous Pick-and-Place Loop (repeats automatically until `Ctrl+C`):**

```bash
source /opt/ros/lyrical/setup.bash
source ~/ROS2_Assignment3/install/setup.bash
ros2 launch arm_gazebo pick_and_place.launch.py
```

**With a physical Arduino connected (e.g. `/dev/ttyACM0`):**

```bash
ros2 launch arm_gazebo pick_and_place.launch.py dry_run:=false serial_port:=/dev/ttyACM0
```

**Customize pick/drop coordinates or cycle delay by running the repeating client standalone:**

```bash
ros2 run arm_controller pick_and_place_client --ros-args   -p pick_x:=0.1 -p pick_y:=0.0 -p pick_z:=0.2   -p drop_x:=0.2 -p drop_y:=0.1 -p drop_z:=0.05   -p cycle_delay_sec:=1.5
```

### 3. Manual One-Shot CLI Goal (Optional)

If you want to disable the automatic loop and send goals manually via CLI, launch with `auto_loop:=false` in Terminal 1:

```bash
ros2 launch arm_gazebo pick_and_place.launch.py auto_loop:=false
```

Then send a goal from Terminal 2:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ROS2_Assignment3/install/setup.bash

ros2 action send_goal /pick_and_place \
  arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2},
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
    drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05},
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" \
  --feedback
```

You will observe live feedback cycling through all 4 phases:
- `status: 0` — Moving to object (`distance` decreasing in mm toward `pick_pose`)
- `status: 1` — Gripping the object (`distance: 0`, gripper closes)
- `status: 2` — Moving the object (`distance` decreasing in mm toward `drop_pose`)
- `status: 3` — Dropping the object (`distance: 0`, gripper opens)
- Final result: `success: true`

Sending an unreachable target (e.g. `x: 1.0`) aborts the goal cleanly with `success: false`.

---

## Topics & Action Interface

| Interface | Type | Direction (Action Server) | Purpose |
|---|---|---|---|
| `/pick_and_place` | `arm_interfaces/action/PickAndPlace` | Action Server | Receives `pick_pose`/`drop_pose`, streams `status` & `distance` (mm), returns `success` |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Publish | Commands `joint1..joint4` (consumed by both Gazebo adapter and Arduino serial bridge) |
| `/gripper_controller/command` | `std_msgs/msg/Float64` | Publish | Commands simulated gripper (`0.0` = open, `1.0` = closed) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Subscribe | Live joint angles used by FK for feedback and arrival detection |

---

## Bonus: DH Parameters, Forward Kinematics, and Analytical IK Derivation

### Link Dimensions

| Link | Length | Description |
|---|---|---|
| Base | `0.071 m` (7.1 cm) | Height from working plane to `joint1` |
| `L1` | `0.100 m` (10.0 cm) | Base yaw column to shoulder `joint2` ($d_1 = 0.071 + 0.100 = 0.171\text{ m}$) |
| `L2` | `0.128 m` (12.8 cm) | Shoulder (`joint2`) to elbow (`joint3`) |
| `L3` | `0.070 m` (7.0 cm) | Elbow (`joint3`) to wrist (`joint4`) |
| End Effector ($L_e$) | `0.110 m` (11.0 cm) | Wrist (`joint4`) to gripper tip (`ee_tip`) |

All four revolute joints (`joint1`..`joint4`) operate within $[-\pi/2, +\pi/2]$ rad ($\pm 90^\circ$).

### Standard Denavit–Hartenberg (DH) Table

Using standard DH transforms $T_i = \text{Rot}_z(\theta_i)\,\text{Trans}_z(d_i)\,\text{Trans}_x(a_i)\,\text{Rot}_x(\alpha_i)$:

| Frame $i$ | $a_i$ (m) | $\alpha_i$ (rad) | $d_i$ (m) | $\theta_i$ (rad) |
|---|---|---|---|---|
| 1 (`joint1`, base yaw) | `0.000` | $-\pi/2$ | `0.171` | $q_1$ |
| 2 (`joint2`, shoulder pitch) | `0.128` | `0.0` | `0.000` | $q_2 - \pi/2$ |
| 3 (`joint3`, elbow pitch) | `0.070` | `0.0` | `0.000` | $q_3$ |
| 4 (`joint4`, wrist pitch) | `0.000` | `0.0` | `0.000` | $q_4$ |
| E (`ee_tip`, fixed) | `0.110` | `0.0` | `0.000` | `0.0` |

Multiplying $T_{\text{total}} = T_{01} T_{12} T_{23} T_{34} T_{4E}$ yields the exact end-effector position:

$$r = L_2 \sin(q_2) + L_3 \sin(q_2 + q_3) + L_e \sin(q_2 + q_3 + q_4)$$
$$x = r \cos(q_1), \quad y = r \sin(q_1)$$
$$z = d_1 + L_2 \cos(q_2) + L_3 \cos(q_2 + q_3) + L_e \cos(q_2 + q_3 + q_4)$$

**Home check ($q = [0, 0, 0, 0]$):** $x = 0$, $y = 0$, $z = 0.171 + 0.128 + 0.070 + 0.110 = 0.479\text{ m}$ (exact match with the URDF).

### Analytical Inverse Kinematics (Geometric Decomposition)

Given a target position $(x, y, z)$:

1. **Workspace Reachability Check:**
   Compute $\Delta z = z - d_1$ and $r = \sqrt{x^2 + y^2}$. If $\sqrt{r^2 + \Delta z^2} > L_2 + L_3 + L_e = 0.308\text{ m}$, the target is unreachable and IK returns `None` (causing the action server to abort with `success=False`).

2. **Base Yaw ($q_1$) & Singularity Handling:**
   - If $r < 10^{-6}\text{ m}$ (overhead singularity along the $Z$-axis), $q_1$ holds its current angle.
   - Otherwise $q_1 = \text{atan2}(y, x)$. If $|q_1| > \pi/2$, the solver also evaluates the flipped base yaw $q_1 \mp \pi$ with signed radial coordinate $-r$.

3. **Wrist Decoupling:**
   For an end-effector pitch angle $\phi = q_2 + q_3 + q_4$ (measured from $+Z$ toward $+r$), the wrist (`joint4`) lies at:
   $$r_w = r - L_e \sin(\phi), \qquad z_w = \Delta z - L_e \cos(\phi)$$

4. **Closed-Form 2-Link Planar IK for $(q_2, q_3, q_4)$:**
   With $D^2 = r_w^2 + z_w^2$:
   $$\cos(q_3) = \frac{D^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
   For both elbow-up and elbow-down branches ($q_3 = \pm \arccos(\cos q_3)$):
   $$q_2 = \text{atan2}(r_w, z_w) - \text{atan2}\!\left(L_3 \sin q_3,\; L_2 + L_3 \cos q_3\right)$$
   $$q_4 = \phi - q_2 - q_3$$

5. **Branch & Redundancy Selection:**
   Every candidate is filtered by joint limits $[-\pi/2, \pi/2]$, table clearance ($z_{\text{elbow}}, z_{\text{wrist}} \ge 0.02\text{ m}$), and FK verification ($\| \text{FK}(q) - p_{\text{target}} \| < 0.5\text{ mm}$). Among all valid analytical solutions, the solver selects the configuration minimizing joint motion, proximity to joint limits, and proximity to the elbow singularity ($\sin q_3 \approx 0$).
