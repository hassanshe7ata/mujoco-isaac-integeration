# ROS 2 interfaces

Generated on 5 December 2026 from the running systems (`scripts/ros_report.sh`), with `scripts/stack.sh` (marker active)
and `scripts/isaac.sh` running. Regenerate it after changes; open the live graph with `scripts/rqt_graph.sh`.

## 1. Physics project (ROS domain 89, CycloneDDS, loopback)

### rqt_graph: nodes and topics

![rqt_graph nodes and topics](ros/rqt_graph_nodes_topics.png)

### rqt_graph: nodes only

![rqt_graph nodes](ros/rqt_graph_nodes.png)

### Nodes

| Node | Role |
|---|---|
| `mujoco_sim, controller_manager, frankahardwareinterface` | MuJoCo physics behind ros2_control, 1 kHz |
| `cartesian_impedance_controller` | CRISP controller, active (900 N/m, 30 Nm/rad) |
| `joint_impedance_controller, gravity_compensation` | CRISP controllers, inactive |
| `joint_trajectory_controller` | trajectory controller |
| `joint_state_broadcaster, pose_broadcaster, twist_broadcaster, franka_robot_state_broadcaster` | publish the robot state |
| `safety_gate` | limits targets, trips on speed and force |
| `franka_gripper, crisp_py_franka_hand_adapter` | Franka Hand actions |
| `robot_state_publisher, joint_state_publisher` | robot TF |
| `robot_client` | the commanding script: peg_task.py, 09_rviz_goal.py or peg_viewer.py (one at a time) |
| `rviz2, transform_listener_impl_*` | RViz window and its helpers |
| `target_viz` | ASU: draws target against actual hand in RViz |
| `peg_isaac_bridge` | ours: state -> body poses for Isaac; never commands the robot |
| `isaac_renderer` | ours: the Isaac Sim window; only subscribes and draws |

### Topics

Action feedback and status topics are left out of this table (see Actions).

| Topic | Type | What it carries | Published by | Subscribed by |
|---|---|---|---|---|
| `/clicked_point` | `geometry_msgs/PointStamped` | RViz tool (unused). | rviz2 | - |
| `/current_pose` | `geometry_msgs/PoseStamped` | Measured hand (TCP) pose. | pose_broadcaster | target_viz, safety_gate, robot_client |
| `/current_twist` | `geometry_msgs/TwistStamped` | Measured hand velocity. | twist_broadcaster | robot_client |
| `/dynamic_joint_states` | `control_msgs/DynamicJointState` | All ros2_control state interfaces. | joint_state_broadcaster | - |
| `/fr3_target_markers` | `visualization_msgs/MarkerArray` | Target against actual hand, for RViz. | target_viz | rviz2 |
| `/franka/joint_states` | `sensor_msgs/JointState` | Arm joint position, velocity, effort (1 kHz). | joint_state_broadcaster | peg_isaac_bridge, safety_gate, robot_client, joint_state_publisher |
| `/franka_gripper/joint_states` | `sensor_msgs/JointState` | Finger positions; their sum is the opening. | franka_gripper | peg_isaac_bridge, joint_state_publisher, crisp_py_franka_hand_adapter |
| `/franka_robot_state_broadcaster/current_pose` | `geometry_msgs/PoseStamped` | Hand pose as libfranka reports it. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/desired_end_effector_twist` | `geometry_msgs/TwistStamped` | Desired hand velocity, libfranka style. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/desired_joint_states` | `sensor_msgs/JointState` | Desired joints, libfranka style. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/external_joint_torques` | `sensor_msgs/JointState` | Estimated external joint torques (from contacts); the gate trips on them. | franka_robot_state_broadcaster | safety_gate |
| `/franka_robot_state_broadcaster/external_wrench_in_base_frame` | `geometry_msgs/WrenchStamped` | The same in the base frame. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/external_wrench_in_stiffness_frame` | `geometry_msgs/WrenchStamped` | Estimated force at the hand; the gate trips above 15 N. | franka_robot_state_broadcaster | safety_gate |
| `/franka_robot_state_broadcaster/last_desired_pose` | `geometry_msgs/PoseStamped` | Last desired pose, libfranka style. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/measured_joint_states` | `sensor_msgs/JointState` | Measured joints, libfranka style. | franka_robot_state_broadcaster | - |
| `/franka_robot_state_broadcaster/robot_state` | `franka_msgs/FrankaRobotState` | Full libfranka-style state. | franka_robot_state_broadcaster | - |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz tool (unused). | rviz2 | - |
| `/gripper/gripper_position_controller/commands` | `std_msgs/Float64MultiArray` | crisp_py hand adapter input (unused here). | - | crisp_py_franka_hand_adapter |
| `/gripper/joint_states` | `sensor_msgs/JointState` | crisp_py hand adapter output (unused here). | crisp_py_franka_hand_adapter | - |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz tool (unused). | rviz2 | - |
| `/joint_states` | `sensor_msgs/JointState` | Arm and fingers merged, for robot_state_publisher. | joint_state_publisher | robot_state_publisher |
| `/joint_trajectory_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | Trajectory controller state, watched by the gate. | joint_trajectory_controller | safety_gate |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Trajectory input (unused by this task). | - | joint_trajectory_controller |
| `/lab_goal/feedback` | `visualization_msgs/InteractiveMarkerFeedback` | Your drag, from RViz to the script. | rviz2 | robot_client |
| `/lab_goal/update` | `visualization_msgs/InteractiveMarkerUpdate` | The draggable marker, from the script to RViz. | robot_client | rviz2 |
| `/mj/body_tf` | `tf2_msgs/TFMessage` | Pose of every MuJoCo body, 30 Hz, stamped with the joint state it came from. | peg_isaac_bridge | isaac_renderer |
| `/mujoco/object_markers` | `visualization_msgs/MarkerArray` | Table area and parts as RViz markers. | mujoco_sim | rviz2 |
| `/mujoco_hand/command` | `std_msgs/Float64MultiArray` | Finger command from the gripper node to the simulator. | franka_gripper | mujoco_sim |
| `/mujoco_hand/state` | `std_msgs/Float64MultiArray` | Finger state back from the simulator. | mujoco_sim | franka_gripper |
| `/robot_description` | `std_msgs/String` | URDF with the fin-ray hand. | robot_state_publisher | rviz2, safety_gate, joint_state_publisher, controller_manager |
| `/safety_gate/status` | `std_msgs/String` | JSON: PASS / HOLD / TRIPPED, reason, clip and trip counters. | safety_gate | robot_client |
| `/safety_gate/workspace_markers` | `visualization_msgs/MarkerArray` | Workspace wireframe for RViz. | safety_gate | rviz2 |
| `/target_joint` | `sensor_msgs/JointState` | Joint-space target from a script (used by homing and joint scripts). | robot_client | safety_gate |
| `/target_joint_safe` | `sensor_msgs/JointState` | Same for joint targets. | safety_gate | cartesian_impedance_controller, gravity_compensation, joint_impedance_controller |
| `/target_pose` | `geometry_msgs/PoseStamped` | Cartesian target of the hand (base frame) from whichever script commands. This is the action a recorder should log. | robot_client | rviz2, target_viz, safety_gate |
| `/target_pose_safe` | `geometry_msgs/PoseStamped` | The target after limits; the only pose target the controllers read. | safety_gate | rviz2, cartesian_impedance_controller, gravity_compensation, joint_impedance_controller |
| `/target_stiffness` | `std_msgs/Float64MultiArray` | Stiffness the script asks for. | robot_client | cartesian_impedance_controller, gravity_compensation, joint_impedance_controller |
| `/target_wrench` | `geometry_msgs/WrenchStamped` | Feed-forward force at the hand. | robot_client | cartesian_impedance_controller, gravity_compensation, joint_impedance_controller |
| `/tf` | `tf2_msgs/TFMessage` | Transforms: robot links, and loose parts as base -> object/<name>. | robot_state_publisher, mujoco_sim | transform_listener_impl_588876ec5b50, transform_listener_impl_588876e2f170, peg_isaac_bridge |
| `/tf_static` | `tf2_msgs/TFMessage` | Fixed transforms of the robot. | robot_state_publisher | transform_listener_impl_588876ec5b50, transform_listener_impl_588876e2f170 |

`/lab_goal/*` exists only while the RViz marker script runs.

### Actions

| Action | Type | Server | Used by |
|---|---|---|---|
| `/franka_gripper/grasp` | `franka_msgs/action/Grasp` | franka_gripper | task and manual grasp |
| `/franka_gripper/move` | `franka_msgs/action/Move` | franka_gripper | open |
| `/franka_gripper/homing`, `/franka_gripper/gripper_action` | Homing, GripperCommand | franka_gripper | unused here |
| `/joint_trajectory_controller/follow_joint_trajectory` | FollowJointTrajectory | joint_trajectory_controller | safety_gate, joint scripts |
| `/safety_gate/follow_joint_trajectory` | FollowJointTrajectory | safety_gate | checked trajectories |

Service you will use: `/safety_gate/reset` (`std_srvs/srv/Trigger`), wrapped by `scripts/reset_gate.sh`.

### QoS of the topics a recorder or policy would touch

| Topic | Publisher QoS | Subscriber QoS |
|---|---|---|
| `/target_pose` | robot_client: reliable, volatile | rviz2: best_effort, volatile; target_viz: best_effort, volatile; safety_gate: best_effort, volatile |
| `/franka/joint_states` | joint_state_broadcaster: reliable, volatile | peg_isaac_bridge: best_effort, volatile; safety_gate: best_effort, volatile; robot_client: best_effort, volatile; joint_state_publisher: reliable, volatile |
| `/franka_gripper/joint_states` | franka_gripper: reliable, volatile | peg_isaac_bridge: best_effort, volatile; joint_state_publisher: reliable, volatile; crisp_py_franka_hand_adapter: reliable, volatile |
| `/tf` | robot_state_publisher: reliable, volatile; mujoco_sim: reliable, volatile | transform_listener_impl_588876ec5b50: reliable, volatile; transform_listener_impl_588876e2f170: reliable, volatile; peg_isaac_bridge: reliable, volatile |
| `/mj/body_tf` | peg_isaac_bridge: best_effort, volatile | isaac_renderer: best_effort, volatile |

### Measured rate and delay

Each topic measured alone for 6 s with a Python best-effort subscriber.

| Topic | Rate | Age at receipt, median / 95 % |
|---|---|---|
| `/target_pose` | 49.9 Hz | 1.7 / 6.6 ms |
| `/target_pose_safe` | 96.7 Hz | 1.6 / 5.8 ms |
| `/franka/joint_states` | 717.2 Hz | 1.9 / 6.8 ms |
| `/current_pose` | 249.8 Hz | 1.9 / 7.6 ms |
| `/franka_gripper/joint_states` | 97.4 Hz | 1.5 / 5.6 ms |
| `/tf` | 119.3 Hz | 1.8 / 7.2 ms |
| `/safety_gate/status` | 10.0 Hz | - |
| `/mj/body_tf` | 30.0 Hz | 5.5 / 10.5 ms |

### Message definitions

`ros2 interface show` for every message and action above: [ros/interfaces.txt](ros/interfaces.txt).
`ros2 node info` for every node (publishers, subscribers, services, actions): [ros/node_info.txt](ros/node_info.txt).

The physics project publishes **no camera topic**: the Isaac window shows the wrist D405 only. Camera publishing and
recording were archived for the VLA stack integration (`~/Desktop/mujoco-isaac-recording-archive`).

## 2. Isaac_Lab project (its own action graphs, ROS 2 Humble, Fast DDS)

rqt_graph does not draw these publishers (OmniGraph's node names begin with `_`, which ROS treats as hidden), so this
picture is drawn from the same ROS queries. Node details: [ros/isaac_lab_node_info.txt](ros/isaac_lab_node_info.txt).

![Isaac_Lab topics](ros/isaac_lab_graph.png)

| Topic | Type | Direction | What it carries |
|---|---|---|---|
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | Isaac publishes | colour intrinsics |
| `/camera/camera/color/image_rect_raw` | `sensor_msgs/Image` | Isaac publishes | D405 colour 848x480 |
| `/camera/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Isaac publishes | depth intrinsics |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/Image` | Isaac publishes | depth, 32FC1 metres |
| `/camera/camera/depth/points` | `sensor_msgs/PointCloud2` | Isaac publishes | point cloud |
| `/clock` | `rosgraph_msgs/Clock` | Isaac publishes | simulation time |
| `/isaac_joint_commands` | `sensor_msgs/JointState` | Isaac subscribes | joint targets into Isaac |
| `/isaac_joint_states` | `sensor_msgs/JointState` | Isaac publishes | joint states out of Isaac |
| `/tf_static` | `tf2_msgs/TFMessage` | Isaac publishes | fr3_hand -> camera_color_optical_frame |

### The wrist camera action graph (`/World/ActionGraphs/ROS_D405`)

Since the camera change it publishes D435 lens values (848x480, fx = fy = 612.3); names still say `d405`.

```
OnPlaybackTick -> RunOnce -> IsaacCreateRenderProduct (848x480, cameraPrim = .../fr3_hand/d405_optical_frame/D405)
                                 |-> ROS2CameraHelper  rgb        -> color/image_rect_raw
                                 |-> ROS2CameraHelper  depth      -> depth/image_rect_raw
                                 |-> ROS2CameraHelper  depth_pcl  -> depth/points
                                 |-> ROS2CameraInfoHelper x2      -> color/camera_info, depth/camera_info
OnPlaybackTick -> ROS2PublishRawTransformTree (static)            -> tf_static: fr3_hand -> camera_color_optical_frame
```

The graph only renders and publishes. The camera prim has no rigid body, mass or joint: it is a child of the
`d405_optical_frame` transform under `fr3_hand`. The URDF masses (holder 26.8 g, D405 58 g) sit on `camera_holder_link`
and `d405_camera_link`, joined by fixed joints inside the articulation. Under random target jumps (joint speeds up to
5.2 rad/s) the camera's pose in the hand changed by 0.000 mm.
