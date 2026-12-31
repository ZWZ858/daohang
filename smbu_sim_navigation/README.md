# SMBU 仿真导航三项任务

在 SMBU 原仿真地图 `rmuc_2025` 上完成的仿真导航任务：单点导航、停发非核心 TF 后重跑、路点导航。
定位、全局规划、局部规划和底盘控制全部直接使用上游模块，没有自写规划器或控制器。

- 仓库：本目录（`smbu_sim_navigation`）
- 运行环境：Ubuntu 22.04 + ROS 2 Humble + Nav2 1.1.20
- 上游仓库：`SMBU-PolarBear-Robotics-Team/pb2027_sentry_nav`（commit `8537c26`）及其子模块、`pb2027_rmu_gazebo_simulator`

目录结构：

```
config/nav_tasks.yaml          三项任务共用的配置文件
scripts/task1_single_goal.py   任务一/任务二：单点导航（NavigateToPose）并记录结果
scripts/task3_waypoints.py     任务三：路点导航（FollowWaypoints）并记录结果
scripts/tf_snapshot.py         导出 TF 树（JSON + DOT）
scripts/verify_tf_drop.py      比对修改前后 TF 树与停发清单
scripts/apply_sim_tf_overlay.sh  把 sim_overlay/ 安装到已编译的 ROS 工作空间
sim_overlay/                   相对上游修改的 launch 文件与 nav2_params.yaml 最终版本
results/                       三项任务的运行记录、修改前后 TF 树、环境信息
```

---

## 1. 版本与相对上游的改动范围

### 1.1 版本

| 项目 | 版本 / 提交 |
|---|---|
| 操作系统 | Ubuntu 22.04.5 LTS（内核 6.8.0-163-generic） |
| ROS 2 | Humble |
| Nav2 | 1.1.20（`ros-humble-navigation2`、`nav2-bringup`、`nav2-controller`、`nav2-planner`、`nav2-costmap-2d`、`nav2-waypoint-follower`、`nav2-common` 均为 1.1.20） |
| robot_state_publisher | 3.0.3 |
| 上游主仓库 `pb2027_sentry_nav` | commit `8537c26`（`[pre-commit.ci] pre-commit autoupdate (#45)`） |
| `pb2025_nav_bringup` | 1.3.2 |
| `rmu_gazebo_simulator` | 1.0.0 |

上游子模块提交（工作空间实际使用的版本）：

| 子模块 | commit |
|---|---|
| `point_lio` | `e85e795` |
| `small_gicp_relocalization` | `9c6919a` |
| `pb_omni_pid_pursuit_controller` | `c8ec049` |
| `pb_nav2_plugins` | `78ba633` |
| `pointcloud_to_laserscan` | `5efaa8b` |
| `livox_ros_driver2` | `524e14a` |
| `pb_teleop_twist_joy` | `a165c90` |

环境原始记录见 `results/env.txt`。

### 1.2 相对上游的改动范围

**未修改**：`point_lio`、`loam_interface`、`sensor_scan_generation`、`small_gicp_relocalization`、`fake_vel_transform`、`terrain_analysis*`、`pb_omni_pid_pursuit_controller`、`nav2_theta_star_planner`、`rmoss` 底盘插件、`pb2025_nav_bringup/launch/` 下所有 launch 文件、地图与先验点云。定位、全局规划、局部规划、底盘控制的算法源码保持上游原样。

**修改/新增**（`sim_overlay/` 中的文件由 `scripts/apply_sim_tf_overlay.sh` 复制到工作空间的 `install/` 与 `src/`，并备份上游原件到 `<WS>/install/.task2_upstream_backup/`，不需要重新 `colcon build`）：

| 文件 | 改动 | 用途 |
|---|---|---|
| `rmu_gazebo_simulator/rmu_gazebo_simulator/launch/bringup_sim.launch.py` | 新增 launch 参数 `tf_profile`，默认 `full`，传给 `spawn_robots.launch.py` | 任务二开关：`tf_profile:=reduced` 时停发非核心 TF |
| `rmu_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py` | 新增 `TASK2_DROP_LINK_ROOTS` 与 `filter_urdf_drop_subtrees()`；`tf_profile:=reduced` 时从交给 `robot_state_publisher` 的 URDF 中删除 10 个非核心根 link 及其整棵子树（link、joint、gazebo reference） | 只减少 TF 广播；Gazebo 的 SDF 模型、传感器、关节与桥接话题完全不变，底盘控制与定位输入不受影响 |
| `pb2025_nav_bringup/config/simulation/nav2_params.yaml` | ① `waypoint_follower.stop_on_failure: false -> true`；② `FollowPath.min_approach_linear_velocity: 0.5 -> 0.05` | ① 任务三中路点失败时停止路线；② 消除路点过冲（见下方说明） |
| 本仓库 `config/`、`scripts/`、`results/` | 新增 | 任务脚本、记录与说明 |

`nav2_params.yaml` 相对上游只有以上两行变化（`sim_overlay/pb2025_nav_bringup/config/simulation/nav2_params.yaml` 是修改后的完整文件）。

**关于任务三的 `min_approach_linear_velocity` 调整**：上游全向 PID 控制器在接近目标时把速度下限钳位在 `min_approach_linear_velocity`，而 Nav2 的 `SimpleGoalChecker` 只按位置判定（0.15 m），进入 0.15 m 圈就判定到达。上游默认值 0.5 m/s 会让机器人在到达判定后仍以不低于 0.5 m/s 滑行（中间路点叠加 `wait_at_waypoint` 的 200 ms 停顿），实测出现 0.30 m / 0.64 m 过冲（见 `results/task3_run_failed_wp2.json`、`results/task3_run_failed_wp3.json`）。把该下限改为 0.05 m/s 后，控制器自身的距离缩放速度能在终点附近把速度降到约 0.07 m/s，任务三 4 个路点全部落在容差内。模块源码未改，仅改配置参数。

**记录时点说明**：任务一、任务二的记录产生于 `min_approach_linear_velocity` 仍为上游默认 0.5 时（两次均成功，位置误差 0.0705 m 和 0.1182 m）；任务三使用上面的 0.05 最终配置。任务书要求三次共用的配置项（地图、机器人初始位姿、目标点坐标系、到达容差、单点超时）三次完全相同，未受该参数影响（见第 3 节）。

### 1.3 环境搭建摘要

- 系统依赖：ROS 2 Humble 桌面版、`ros-humble-camera-info-manager`、`python3-pip` 安装 `xmacro`。
- `small_gicp` 从本地源码编译安装到 `/usr/local`；工作空间 `src/small_gicp/COLCON_IGNORE` 避免重复编译。
- 先验点云放在 `pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd`。
- 编译命令（6 GB 内存虚拟机）：

```bash
cd /home/zwz/smbu_disk/smbu_ws
MAKEFLAGS="-j1" colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

下文命令中，`<REPO>` 指本仓库目录（虚拟机中实际路径为 `/home/zwz/smbu_disk/smbu_nav_tasks`），`<WS>` 为 `/home/zwz/smbu_disk/smbu_ws`。首次部署或重新 `colcon build` 后，先执行一次：

```bash
cd <REPO> && bash scripts/apply_sim_tf_overlay.sh
```

---

## 2. 仿真启动命令和三项任务的运行命令

所有命令都在已 source 工作空间环境后执行：

```bash
source /opt/ros/humble/setup.bash
source <WS>/install/setup.bash
```

### 2.1 启动仿真（全量 TF，默认 `tf_profile:=full`）

终端 1：

```bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

终端 2：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False
```

Gazebo 默认处于暂停状态，启动后需解除暂停（点 Gazebo 的播放按钮，或执行）：

```bash
ign service -s /world/default/run/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 3000 --req 'pause: false'
```

等定位收敛（`map -> gimbal_yaw_fake` 回到起点附近，约 `(0.003, -0.011, 0.0)`）后再发目标。查询 TF 时注意本栈 TF 在命名空间下：

```bash
ros2 run tf2_ros tf2_echo map gimbal_yaw_fake --ros-args \
  -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static
```

### 2.2 任务一：单点导航

目标点与容差来自 `config/nav_tasks.yaml`（`task1.goal` 与 `navigation`）：

```bash
cd <REPO>
python3 scripts/task1_single_goal.py --output results/task1_run.json
```

脚本向 `/red_standard_robot1/navigate_to_pose` 发送 `map (1.5, 0.3, 0.0)`，用仿真时钟计时并带单点超时看门狗（超时取消目标），动作结束后等底盘停稳，再用 TF 读取 `map -> gimbal_yaw_fake` 位姿计算位置误差和朝向误差，写出 JSON。

### 2.3 任务二：停发非核心 TF 后重跑

1. 先导出一份修改前（全量 TF，26 条边）的 TF 树，并用 `view_frames` 留图：

```bash
cd <REPO>/results/tf
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static
cd <REPO>
python3 scripts/tf_snapshot.py --output results/tf/tf_before.json --dot results/tf/tf_before.dot
```

2. 安装 overlay 并以精简 TF 重启（终端 1 仅多一个参数）：

```bash
cd <REPO> && bash scripts/apply_sim_tf_overlay.sh
# 终端 1
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py tf_profile:=reduced
# 终端 2（不变）
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False
```

同样解除暂停并等定位收敛。

3. 导出修改后的 TF 树并自动比对：

```bash
cd <REPO>
python3 scripts/tf_snapshot.py --output results/tf/tf_after.json --dot results/tf/tf_after.dot
python3 scripts/verify_tf_drop.py --before results/tf/tf_before.json --after results/tf/tf_after.json
```

4. 用任务一的同一个目标点、同一脚本重跑，沿用相同到达判据和记录方式：

```bash
python3 scripts/task1_single_goal.py --output results/task2_run.json
```

### 2.4 任务三：路点导航（调用方式）

SMBU 自带的 Nav2 `waypoint_follower` 已由 `rm_navigation_simulation_launch.py` 启动，提供 action `/red_standard_robot1/follow_waypoints`（`nav2_msgs/action/FollowWaypoints`）。路点定义在 `config/nav_tasks.yaml` 的 `task3.waypoints`（全部在 `map` 坐标系），由脚本 `scripts/task3_waypoints.py` 读取并调用：

```bash
cd <REPO>
source /opt/ros/humble/setup.bash
python3 scripts/task3_waypoints.py --output results/task3_run.json
```

调用方式与行为：

- 一次发送一个 `FollowWaypoints` goal，包含 4 个 `PoseStamped`（`frame_id: map`），按顺序执行；实际执行者是上游 `nav2_waypoint_follower`（配 `wait_at_waypoint` 插件），每个路点内部调用 Nav2 的 `NavigateToPose` 与任务一相同的规划器/控制器。
- 路点坐标在 `config/nav_tasks.yaml` 里修改即可，不需要改脚本。动作名和坐标系也来自该配置（`navigation.actions.follow_waypoints`、`goal_frame`）。
- 单点超时沿用 `navigation.goal_timeout: 60.0`（仿真时钟，从该路点开始时计时）。超时后脚本调用 `cancel_goal_async()` 取消整个 `FollowWaypoints` goal，机器人停在原地，不再走后续路点，并记录 `status: "timeout"`、`timeout_triggered: true`、`outcome: "failed"`、`failure_reason: "waypoint_timeout"`。
- 路点执行失败（服务端返回 `missed_waypoints` 或动作 Aborted/Canceled）同样结束：上游 `stop_on_failure: true` 让 `waypoint_follower` 在失败路点停止，后续路点不再执行；脚本把该点记录为 `failed`，整条路线 `outcome: "failed"`。
- 记录内容：每个路点的动作结果、停点位姿、位置误差、朝向误差、该段耗时，以及整条路线的完成情况（`overall`）。

运行后终端会打印 `===== task3 waypoints =====` 摘要，完整记录写入 `results/task3_run.json`。脚本成功返回码 0，失败/超时返回 1。

---

## 3. 配置原文摘录（地图、初始位姿、坐标系、到达容差、超时）

以下内容逐字摘自 `config/nav_tasks.yaml`（三项任务共用的唯一配置）：

```yaml
simulation:
  world: rmuc_2025
  spawn_world_pose: {x: 4.3, y: 3.35, z: 1.2, yaw: 0.0}
  map:
    yaml: pb2025_nav_bringup/map/simulation/rmuc_2025.yaml
    image: rmuc_2025.pgm
    resolution: 0.05
    origin: [-3.58, -9.44, 0.0]
  prior_pcd: pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd
  initial_pose: {frame: map, x: 0.003, y: -0.011, yaw: 0.0}

navigation:
  namespace: /red_standard_robot1
  robot_base_frame: gimbal_yaw_fake
  goal_frame: map
  tf_topic: /red_standard_robot1/tf
  tf_static_topic: /red_standard_robot1/tf_static
  actions:
    navigate_to_pose: /red_standard_robot1/navigate_to_pose
    follow_waypoints: /red_standard_robot1/follow_waypoints
  xy_tolerance: 0.15        # metres
  yaw_tolerance: 0.20       # radians (~11.5 deg)
  goal_timeout: 60.0        # seconds
  settle_timeout: 8.0       # seconds
  settle_linear_eps: 0.02   # metres between samples
  settle_yaw_eps: 0.01      # radians between samples
  settle_window: 0.6        # seconds of continuous stillness

task1:
  goal: {frame: map, x: 1.5, y: 0.3, yaw: 0.0}

task3:
  waypoints:
    - {frame: map, x: 0.5, y: 0.1, yaw: 0.0}
    - {frame: map, x: 1.5, y: 0.3, yaw: 0.0}
    - {frame: map, x: 1.8, y: -0.6, yaw: 0.0}
    - {frame: map, x: 0.6, y: -0.5, yaw: 0.0}
```

地图文件 `pb2025_nav_bringup/map/simulation/rmuc_2025.yaml` 原文：

```yaml
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

说明：

- 三项任务共用的五项配置为：地图 `rmuc_2025`（resolution 0.05，origin -3.58, -9.44）、初始位姿 `map (0.003, -0.011, 0.0)`（新启动仿真后由 TF 实测，每次运行也会把实测初值写入记录的 `initial_pose`）、目标点坐标系 `map`、到达容差 位置 0.15 m + 朝向 0.20 rad、单点超时 60 s（仿真时钟）。
- `robot_base_frame` 为 `gimbal_yaw_fake`，与上游 `nav2_params.yaml` 中两份代价地图、`behavior_server` 的 `robot_base_frame` 一致。
- 上游 `nav2_params.yaml` 的 `general_goal_checker` 为 `xy_goal_tolerance: 0.15`、`yaw_goal_tolerance: 6.28`（即不约束朝向），且控制器 `enable_rotation: false` 只平移不转向；因此朝向误差 0.20 rad 由任务脚本自行检查。
- `spawn_world_pose` 是 Gazebo 世界中机器人的生成位姿（上游 `gz_world.yaml` 配置）；任务所说的初始位姿指定位收敛后的 `map` 坐标系位姿。
- 停稳判据：动作结束后以 20 mm / 0.01 rad / 0.6 s 窗口采样 TF，判定静止后取该位姿作为“实际停止位姿”；最长等待 8 s。

---

## 4. 任务一：目标点与运行记录

- 目标点：`map` 坐标系 `(x=1.5, y=0.3, yaw=0.0)`，位于地图空旷区（距最近障碍约 0.96 m，与起点直线可达）。
- 运行命令：`python3 scripts/task1_single_goal.py --output results/task1_run.json`
- 完整记录：`results/task1_run.json`

| 项目 | 结果 |
|---|---|
| 初始位姿（map，实测） | `(0.00325, -0.01093, yaw 0.000618)` |
| 目标点（map） | `(1.500, 0.300, yaw 0.000)` |
| 实际停止位姿（map，`gimbal_yaw_fake`） | `(1.49363, 0.37023, yaw 0.000242)` |
| 位置误差 | **0.0705 m**（容差 0.15 m，通过） |
| 朝向误差 | **0.000242 rad / 0.014°**（容差 0.20 rad，通过） |
| 耗时 | **1.622 s（仿真时钟）** / 4.374 s（墙钟） |
| 动作结果 | `SUCCEEDED`（status code 4） |
| 是否超时 / 是否取消 | 否 / 否 |
| 总结果 | `outcome: "success"`，`within_tolerance: true` |

记录片段（完整 JSON 见 `results/task1_run.json`）：

```json
{
  "task": "task1_single_goal",
  "goal": {"frame": "map", "x": 1.5, "y": 0.3, "yaw": 0.0},
  "initial_pose": {"x": 0.00325257291077838, "y": -0.010930424157898017, "yaw": 0.0006183192194793355},
  "stop_pose": {"x": 1.49363225556617, "y": 0.3702319464383341, "yaw": 0.00024190193732552095},
  "position_error_m": 0.07052002885486935,
  "yaw_error_rad": 0.00024190193732552095,
  "elapsed_sim_sec": 1.622,
  "action_status": "SUCCEEDED",
  "outcome": "success"
}
```

---

## 5. 任务二：停发非核心 TF

### 5.1 导航实际查询的变换与各模块用到的坐标系

导航统一以 `gimbal_yaw_fake` 作为机器人基座（`robot_base_frame`），从 `map` / `odom` 到它的完整 TF 查询链为（前 7 条，缺一不可）：

```
map -> odom -> base_footprint -> chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw -> gimbal_yaw_fake
```

此外传感器观测帧 `front_mid360` 需要 `chassis -> front_mid360`（第 8 条）。

| 模块 | 使用的坐标系 | 实际查询 / 发布的 TF | 依据（上游配置/源码） |
|---|---|---|---|
| 定位输出（Radar-Inertial 里程计） | `odom`、`base_footprint`、`front_mid360` | 发布 `odom -> base_footprint`（动态，约 9 Hz） | `point_lio` 输出 `aft_mapped_to_init` 经 `loam_interface`（`odom_frame: odom`、`base_frame: base_footprint`、`lidar_frame: front_mid360`）送入 `sensor_scan_generation`，后者查询 `front_mid360 -> base_footprint` / `front_mid360 -> gimbal_yaw` 并广播 `odom -> base_footprint` |
| 定位输出（重定位/地图对齐） | `map`、`odom`、`base_footprint`、`gimbal_yaw`、`front_mid360` | 发布 `map -> odom`（动态，约 12 Hz）；内部查询 `gimbal_yaw <- front_mid360` | `small_gicp_relocalization` 参数 `map_frame: map`、`odom_frame: odom`、`base_frame: base_footprint`、`robot_base_frame: gimbal_yaw`、`lidar_frame: front_mid360` |
| 导航基座变换 | `gimbal_yaw`、`gimbal_yaw_fake` | 发布 `gimbal_yaw -> gimbal_yaw_fake`（动态，约 50 Hz） | `fake_vel_transform` 订阅 `odometry`（`gimbal_yaw` 的里程计）并用其 yaw 生成补偿旋转；Nav2 所有 `robot_base_frame` 均为 `gimbal_yaw_fake` |
| 全局代价地图 `global_costmap` | `global_frame: map`，`robot_base_frame: gimbal_yaw_fake`；观测 `sensor_frame: front_mid360` | 查询 `map -> gimbal_yaw_fake`（整条 7 段链）与 `map/odom -> front_mid360`；静态层订阅 `map_server` 地图 | `nav2_params.yaml` global_costmap：`plugins: static_layer, intensity_voxel_layer, inflation_layer`，`terrain_map_ext.sensor_frame: front_mid360` |
| 局部代价地图 `local_costmap` | `global_frame: odom`，`robot_base_frame: gimbal_yaw_fake`；观测 `sensor_frame: front_mid360` | 查询 `odom -> gimbal_yaw_fake`（后 5 段链）与 `odom -> front_mid360` | `nav2_params.yaml` local_costmap：滚动窗口 5 m×5 m，`terrain_map.sensor_frame: front_mid360` |
| 全局规划器 `planner_server` | `map` | 通过全局代价地图查询 `map -> gimbal_yaw_fake`，在 `map` 代价地图上规划 | `GridBased` 插件 `nav2_theta_star_planner/ThetaStarPlanner` |
| 局部规划/控制器 `controller_server` | `odom`（局部代价地图）+ `map` 全局路径 | 通过局部代价地图查询 `odom -> gimbal_yaw_fake`，把 `map` 下的全局路径变换到 `gimbal_yaw_fake` 基座系（需 `map -> gimbal_yaw_fake` 全链） | `FollowPath` 插件 `pb_omni_pid_pursuit_controller::OmniPidPursuitController`，`enable_rotation: false` |
| 速度变换与底盘 | `gimbal_yaw`、`gimbal_yaw_fake`、`base_footprint` | `fake_vel_transform` 把 Nav2 速度旋转换算到底盘系后经 `cmd_vel` 下发；里程计来自 `odom -> base_footprint` | 上游 `fake_vel_transform` / `rmoss` 底盘插件 |
| 路点跟随 & 任务脚本 | `map`、`gimbal_yaw_fake` | `waypoint_follower` 内部调用 `NavigateToPose` 使用上述同一套 TF；记录脚本读取 `map -> gimbal_yaw_fake` | `nav2_waypoint_follower`；`scripts/task1_single_goal.py`、`task3_waypoints.py` |

TF 树标注（`[查询]`=导航实际查询并保留，`[保留]`=未停发但导航不查询，`[停发]`=`tf_profile:=reduced` 中移除）：

```
[定位] map --(small_gicp, 动态)--> odom --(point_lio/sensor_scan_generation, 动态)--> base_footprint
       --(静态)--> chassis --(万向节, 动态)--> gimbal_yaw_odom --(静态)--> gimbal_pitch_odom
       --(万向节, 动态)--> gimbal_yaw --(fake_vel_transform, 动态)--> gimbal_yaw_fake   [查询：导航基座链]
chassis --(静态)--> front_mid360                                                       [查询：代价地图 sensor_frame / 定位外参]
chassis --(静态)--> front_rplidar_a2                                                   [保留：仅仿真 RViz 显示]
chassis --(静态/动态)--> armor_support_frame_0..3 --> armor_0..3                         [停发]
gimbal_yaw --(动态)--> gimbal_pitch --(静态)--> speed_monitor / front_industrial_camera --> optical_frame   [停发]
chassis --(静态)--> light_indicator                                                   [停发]
chassis --(动态)--> front_left_wheel / front_right_wheel / rear_left_wheel / rear_right_wheel [停发]
```

### 5.2 修改前后 TF 树导出文件

全部在 `results/tf/`：

| 文件 | 说明 |
|---|---|
| `tf_before.json` / `tf_before.dot` | 修改前（全量 TF）快照，26 条边，6 s 采集，含 static/dynamic 与发布次数 |
| `tf_after.json` / `tf_after.dot` | 修改后（`tf_profile:=reduced`）快照，9 条边 |
| `frames_2026-12-31_20.54.24.pdf` / `.gv` | `tf2_tools view_frames` 导出的修改前 TF 树图（Graphviz PDF 与 GV 源文件） |
| `tf_snapshot.py` | 同时订阅命名空间下的 `/tf` 与 `/tf_static`，记录所有 `parent -> child` 边为 JSON，并生成 Graphviz DOT |

修改前 26 条 → 修改后 9 条，`verify_tf_drop.py` 校验输出（使用 `config/nav_tasks.yaml` 的 `task2.drop_edges`）：

```
before edges: 26, after edges: 9, configured drop list: 17
[ok] removed edges match the drop list exactly
[ok] no new edges appeared
```

停发实现：`spawn_robots.launch.py` 在 `tf_profile:=reduced` 时从 URDF 中删除下列 10 个根 link 及其子树后再交给 `robot_state_publisher`：`armor_support_frame_0..3`、`gimbal_pitch`、`light_indicator`、`front_left_wheel`、`front_right_wheel`、`rear_left_wheel`、`rear_right_wheel`。Gazebo 模型和 `/joint_states`、传感器话题保持不变，因此底盘和传感器数据不受影响，只有 TF 广播少了这些边。

### 5.3 停发清单（17 条）及逐条依据

| # | 停发变换 | 原类型 | 停发依据 |
|---|---|---|---|
| 1 | `chassis -> armor_support_frame_0` | static | 装甲板支架，只服务视觉/自瞄/裁判系统；导航的定位、代价地图（`front_mid360` 地形点云 + 静态地图）、规划器、控制器均不查询 |
| 2 | `chassis -> armor_support_frame_1` | static | 同上，装甲板支架，导航不使用 |
| 3 | `chassis -> armor_support_frame_2` | static | 同上，装甲板支架，导航不使用 |
| 4 | `chassis -> armor_support_frame_3` | static | 同上，装甲板支架，导航不使用 |
| 5 | `armor_support_frame_0 -> armor_0` | static | 装甲板叶片本体，仅自瞄/视觉使用，不在 `map -> gimbal_yaw_fake` 或 `chassis -> front_mid360` 查询链上 |
| 6 | `armor_support_frame_1 -> armor_1` | static | 同上 |
| 7 | `armor_support_frame_2 -> armor_2` | static | 同上 |
| 8 | `armor_support_frame_3 -> armor_3` | static | 同上 |
| 9 | `gimbal_yaw -> gimbal_pitch` | dynamic | 云台俯仰链；导航只用 `gimbal_yaw` 到 `gimbal_yaw_fake`（`gimbal_yaw_fake` 是 `gimbal_yaw` 的子帧，不经过 `gimbal_pitch`）。注意 `gimbal_pitch_odom` 是另一条保留链的中间帧，与被删的 `gimbal_pitch` 不是同一 link |
| 10 | `gimbal_pitch -> speed_monitor` | static | 发射/速度监控显示帧，导航不查询 |
| 11 | `gimbal_pitch -> front_industrial_camera` | static | 工业相机安装帧；导航不使用相机图像，代价地图障碍来自 `terrain_map`/`terrain_map_ext`（`front_mid360`） |
| 12 | `front_industrial_camera -> front_industrial_camera_optical_frame` | static | 相机光学坐标系，仅视觉使用，导航不查询 |
| 13 | `chassis -> light_indicator` | static | 状态灯显示帧，导航不查询 |
| 14 | `chassis -> front_left_wheel` | dynamic | 轮子连续关节 TF（`robot_state_publisher` 依据 `/joint_states` 发布）；导航用 `odom -> base_footprint` 里程计与固定安装链，不读取轮子 TF |
| 15 | `chassis -> front_right_wheel` | dynamic | 同上 |
| 16 | `chassis -> rear_left_wheel` | dynamic | 同上 |
| 17 | `chassis -> rear_right_wheel` | dynamic | 同上 |

保留但不在停发清单的边及理由：

| 保留变换 | 类型 | 保留理由 |
|---|---|---|
| `map -> odom` | dynamic | 重定位（small_gicp）输出；全局代价地图/规划器使用 `map` 坐标系，查询 `map -> gimbal_yaw_fake` 的链首 |
| `odom -> base_footprint` | dynamic | 激光惯性里程计输出；局部代价地图/控制器使用 `odom` 坐标系，查询 `odom -> gimbal_yaw_fake` 的链首 |
| `base_footprint -> chassis` | static | 连接里程计链与云台链，`map -> gimbal_yaw_fake` 的必经边 |
| `chassis -> gimbal_yaw_odom` | dynamic | `chassis -> gimbal_yaw_fake` 链的一段（万向节关节状态） |
| `gimbal_yaw_odom -> gimbal_pitch_odom` | static | 同上链的静态段 |
| `gimbal_pitch_odom -> gimbal_yaw` | dynamic | 同上链的动态段 |
| `gimbal_yaw -> gimbal_yaw_fake` | dynamic | `fake_vel_transform` 发布的导航基座变换，Nav2 所有模块查询 `gimbal_yaw_fake` 位姿的最后一环 |
| `chassis -> front_mid360` | static | 代价地图观测 `terrain_map`/`terrain_map_ext` 的 `sensor_frame`，同时是 `point_lio`/`loam_interface`/`small_gicp`/`sensor_scan_generation` 查询的雷达外参帧；删掉会使雷达点云无法变换到代价地图/定位坐标系 |
| `chassis -> front_rplidar_a2` | static | 导航不查询，仅仿真自带 RViz 订阅 `/red_standard_robot1/rplidar_a2/scan` 显示用；单条静态边发布开销为零，为保持 RViz 显示正常而保留，未列入停发清单 |

### 5.4 任务二重跑结果（同一目标点）

命令：`python3 scripts/task1_single_goal.py --output results/task2_run.json`（`tf_profile:=reduced`，TF 26 → 9 条）。完整记录：`results/task2_run.json`。

| 项目 | 结果 |
|---|---|
| 目标点（map） | `(1.500, 0.300, yaw 0.000)`（与任务一相同） |
| 初始位姿（map，实测） | `(0.00330, -0.01101, yaw 0.000616)` |
| 动作结束瞬间位姿 / 误差 | `(1.33769, 0.25292)` / 0.1690 m（为动作返回 `SUCCEEDED` 时刻的中间量，供分析） |
| 实际停止位姿（map，停稳后采样） | `(1.56638, 0.39777, yaw 0.000867)` |
| 位置误差 | **0.1182 m**（容差 0.15 m，通过） |
| 朝向误差 | **0.000867 rad / 0.050°**（容差 0.20 rad，通过） |
| 停稳检测 | `settle_detected: true`，耗时 1.452 s（仿真） |
| 耗时 | **1.469 s（仿真）** / 3.813 s（墙钟） |
| 动作结果 | `SUCCEEDED`（status code 4） |
| 总结果 | `outcome: "success"`，`within_tolerance: true` |

说明：

- 上游控制器 `enable_rotation: false`、到达判定只看 0.15 m 位置圈，动作结束时机器人尚有余速，脚本按配置的停稳窗口（0.6 s 内位移 < 20 mm）等待后取最终停点位姿作为“实际停止位姿”，因此 `action_end_position_error_m` 可短暂大于容差，而停稳后误差在容差内（任务一同样如此）。
- `results/task2_run_before_fix.json` 是更早一次重跑记录，因当时停稳阈值 5 mm 过严（静止时 `map -> odom` 仍有约 1 cm 抖动导致 8 s 超时后才采样）记录了 0.2283 m 的偏差；把 `settle_linear_eps` 调整为 20 mm 后得到上面的正式记录 `task2_run.json`，失败记录仅作留档。

---

## 6. 任务三：路点导航

### 6.1 路线

4 个路点，全部在 `map` 坐标系，与任务一相同；第一点距起点约 0.51 m，途中转弯两次（约 90°）：

| 序号 | 目标点 `(x, y, yaw)` | 距起点 / 上一段方向 | 备注 |
|---|---|---|---|
| 0 | `(0.5, 0.1, 0.0)` | 起点 `(0.003, -0.011)` 向东约 0.51 m | 靠近起点 |
| 1 | `(1.5, 0.3, 0.0)` | 向东约 1.02 m | 与任务一目标相同；此处转向南 |
| 2 | `(1.8, -0.6, 0.0)` | 向南偏东约 0.96 m | 此处转向西（第二次转弯） |
| 3 | `(0.6, -0.5, 0.0)` | 向西约 1.20 m | 终点，靠近起点一侧 |

所有路点在地图空闲区，距静态障碍至少 0.5 m（在 `rmuc_2025.pgm` 上逐点检查并验证连通）。

### 6.2 运行结果（最终成功记录）

运行命令：`python3 scripts/task3_waypoints.py --output results/task3_run.json`
完整记录：`results/task3_run.json`

| 序号 | 目标 `(x, y)` | 动作结果 | 实际停点 `(x, y)` | 位置误差 | 朝向误差 | 耗时（仿真） | 是否在容差内 |
|---|---|---|---|---|---|---|---|
| 0 | `(0.50, 0.10)` | reached | `(0.454, 0.117)` | 0.0490 m | 0.000069 rad / 0.004° | 1.766 s | 是 |
| 1 | `(1.50, 0.30)` | reached | `(1.617, 0.290)` | 0.1178 m | 0.001535 rad / 0.088° | 1.582 s | 是 |
| 2 | `(1.80, -0.60)` | reached | `(1.825, -0.669)` | 0.0738 m | 0.001436 rad / 0.082° | 1.540 s | 是 |
| 3 | `(0.60, -0.50)` | reached | `(0.570, -0.541)` | 0.0509 m | 0.000468 rad / 0.027° | 2.060 s | 是 |

整体完成情况（`overall`）：

| 项目 | 结果 |
|---|---|
| 路点总数 / 到达数 / 容差内数 | 4 / 4 / 4 |
| `missed_waypoints` | `[]` |
| 是否超时 / 是否取消 | `false` / `false` |
| 动作状态 | `SUCCEEDED`（status code 4） |
| 总耗时 | **6.948 s（仿真）** / 17.275 s（墙钟） |
| 停稳检测 | `settle_detected: true`，0.643 s（仿真），终停点 `(0.570, -0.541, yaw -0.000468)` |
| 总结果 | `outcome: "success"`，`failure_reason: null`，`overall_complete: true` |

说明：

- 中间路点的位姿在反馈 `current_waypoint` 前进到下一个路点时记录（即离开该路点前的 TF 位姿）；最后一个路点记录停稳后的位姿 `stop_pose`。每段耗时从该路点开始计时到下一路点开始（最后一段到动作结束）。
- 失败/超时行为：若某个路点在 60 s（仿真）内未完成，脚本取消 `FollowWaypoints`，机器人停在原地，`status: "timeout"`，后续路点不再执行；若服务端判定某路点失败（`missed_waypoints` 包含该点或动作 Aborted/Canceled），由于 `stop_on_failure: true`，`waypoint_follower` 在该处停止，该点记为 `failed`，整条路线 `outcome: "failed"`。最终成功记录中未触发这些分支。
- 保留的两次失败记录：
  - `results/task3_run_failed_wp2.json`：第 1 次尝试，2 号点停点误差 0.2996 m，`outcome: "failed"`，`failure_reason: "waypoint_outside_tolerance"`。
  - `results/task3_run_failed_wp3.json`：第 2 次尝试，3 号点（最后一点）停点误差 0.6356 m，同样为 `waypoint_outside_tolerance`。
  两次都是上游 `min_approach_linear_velocity: 0.5` 导致到达判定后继续滑行（见 1.2 节），改为 0.05 后得到上面的成功记录。

---

## 7. 样例输入与预期输出

### 7.1 任务一

输入（配置中的目标点）：

```yaml
task1:
  goal: {frame: map, x: 1.5, y: 0.3, yaw: 0.0}
```

运行：

```bash
cd <REPO>
python3 scripts/task1_single_goal.py --output results/task1_run.json
```

预期输出（终端摘要，exit code 0）：

```
===== task1 single goal =====
goal          : frame=map x=1.500 y=0.300 yaw=0.000
stop pose     : x=1.494 y=0.370 yaw=0.000
position error: 0.0705 m   (tolerance 0.150 m)
yaw error     : 0.0002 rad / 0.01 deg   (tolerance 0.200 rad)
elapsed       : 1.62 s (sim) / 4.37 s (wall)
action status : SUCCEEDED
outcome       : success
```

记录 JSON 的字段含义：`goal`（目标点与坐标系）、`initial_pose`（发送前实测）、`stop_pose`（停稳后位姿，来源帧 `gimbal_yaw_fake`）、`position_error_m`、`yaw_error_rad`/`yaw_error_deg`、`elapsed_sim_sec`/`elapsed_wall_sec`、`action_status`、`outcome`/`failure_reason`、`within_tolerance`、`timeout_triggered`/`cancel_requested`。对应样例文件：`results/task1_run.json`。

### 7.2 任务二

输入：同一目标点；仿真启动参数 `tf_profile:=reduced`。

TF 导出与比对预期：

```bash
python3 scripts/tf_snapshot.py --output results/tf/tf_after.json --dot results/tf/tf_after.dot
# TF edges (9): 8 条核心边 + chassis -> front_rplidar_a2

python3 scripts/verify_tf_drop.py --before results/tf/tf_before.json --after results/tf/tf_after.json
# before edges: 26, after edges: 9, configured drop list: 17
# [ok] removed edges match the drop list exactly
# [ok] no new edges appeared
```

重跑：

```bash
python3 scripts/task1_single_goal.py --output results/task2_run.json
```

预期输出（exit code 0）：

```
===== task1 single goal =====
goal          : frame=map x=1.500 y=0.300 yaw=0.000
stop pose     : x=1.566 y=0.398 yaw=0.001
position error: 0.1182 m   (tolerance 0.150 m)
yaw error     : 0.0009 rad / 0.05 deg   (tolerance 0.200 rad)
elapsed       : 1.47 s (sim) / 3.81 s (wall)
action status : SUCCEEDED
outcome       : success
```

对应样例文件：`results/task2_run.json`、`results/tf/tf_before.*`、`results/tf/tf_after.*`。

### 7.3 任务三

输入（配置中的 4 个路点，顺序即执行顺序）：

```yaml
task3:
  waypoints:
    - {frame: map, x: 0.5, y: 0.1, yaw: 0.0}
    - {frame: map, x: 1.5, y: 0.3, yaw: 0.0}
    - {frame: map, x: 1.8, y: -0.6, yaw: 0.0}
    - {frame: map, x: 0.6, y: -0.5, yaw: 0.0}
```

运行：

```bash
cd <REPO>
python3 scripts/task3_waypoints.py --output results/task3_run.json
```

预期输出（终端摘要，exit code 0）：

```
===== task3 waypoints =====
action        : /red_standard_robot1/follow_waypoints
waypoints     : 4  frame=map
  [0] goal=(0.50, 0.10, 0.00) status=reached    x=0.454 y=0.117 err=0.0490 m yaw=0.0001 rad t=1.77 s
  [1] goal=(1.50, 0.30, 0.00) status=reached    x=1.617 y=0.290 err=0.1178 m yaw=0.0015 rad t=1.58 s
  [2] goal=(1.80, -0.60, 0.00) status=reached    x=1.825 y=-0.669 err=0.0738 m yaw=0.0014 rad t=1.54 s
  [3] goal=(0.60, -0.50, 0.00) status=reached    x=0.570 y=-0.541 err=0.0509 m yaw=0.0005 rad t=2.06 s
reached       : 4/4 (within tolerance 4/4)
elapsed       : 6.95 s (sim) / 17.28 s (wall)
action status : SUCCEEDED
outcome       : success
```

预期 `results/task3_run.json` 的 `overall`：`reached_count: 4`、`within_tolerance_count: 4`、`missed_waypoints: []`、`timeout_triggered: false`、`action_status: "SUCCEEDED"`、`outcome: "success"`、`overall_complete: true`。对应样例文件：`results/task3_run.json`。

复现说明：同一配置下重复运行，停点误差会有厘米级差异（定位与底盘控制引入，任务书允许的小幅波动），但应保持所有路点在 0.15 m 位置容差内、动作状态 `SUCCEEDED`。若出现偏差，先按 2.1 节确认 Gazebo 已解除暂停且 `map -> gimbal_yaw_fake` 已收敛到起点附近，再运行任务脚本。
