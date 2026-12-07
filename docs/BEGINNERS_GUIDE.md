# Beginner's guide: what this project is, how every part works, and how to use it

This guide assumes you know **nothing** about robots, simulators or ROS. Every strange word is explained the first
time it appears, and all of them are collected in the dictionary in section 1. Diagrams are included; every picture
is a normal image file in `docs/guide/`.

How to read it:
* Want to **run** something? Jump to section 14 (commands) and section 15 (recipes: "I want to ...").
* Want to **understand** it? Read sections 2 to 5 first; they build the mental picture everything else hangs on.
* Looking for **one file** or **one topic name**? Sections 11 and 8 list every one.

Honesty note: this describes the files on disk on 6 December 2026. Things I tested myself are marked **tested**.
Things I only read are marked **read, not run**. Values nobody measured are marked **assumed**.

---

## Contents

1. [Dictionary: every word you may not know](#1-dictionary)
2. [The goal, in plain English](#2-the-goal-in-plain-english)
3. [The big picture](#3-the-big-picture)
4. [What runs where (programs, containers, windows)](#4-what-runs-where)
5. [The scene and its coordinates](#5-the-scene-and-its-coordinates)
6. [ROS explained from zero](#6-ros-explained-from-zero)
7. [Every node](#7-every-node)
8. [Every topic, service and action](#8-every-topic-service-and-action)
9. [The safety gate](#9-the-safety-gate)
10. [The controller and the scripted task](#10-the-controller-and-the-scripted-task)
11. [Every file in the folder, one by one](#11-every-file-in-the-folder)
12. [Cameras and the Isaac window](#12-cameras-and-the-isaac-window)
13. [The twin service and the two-step recording (new on 6 December)](#13-the-twin-service-and-the-two-step-recording)
14. [Every command](#14-every-command)
15. [Recipes: "I want to ..."](#15-recipes)
16. [Settings, key by key](#16-settings-key-by-key)
17. [Tests: what is checked](#17-tests)
18. [What went wrong along the way, and why](#18-what-went-wrong-and-why)
19. [What is not finished or not verified](#19-what-is-not-finished)
20. [Troubleshooting](#20-troubleshooting)

---

## 1. Dictionary

### Robot words

| Word | Plain-English meaning |
|---|---|
| **Robot arm / FR3** | A mechanical arm with 7 rotating joints, made by Franka Robotics. "FR3" is the model name. Think of it as a human arm: shoulder, elbow, wrist. |
| **Joint** | A place where the arm bends or turns. The FR3 has 7, named `fr3_joint1` to `fr3_joint7`. Each is described by one number: its angle in **radians** (3.14 radians = a half turn). |
| **Link** | A rigid piece of the arm between joints. |
| **Gripper / hand** | The part at the end that grabs things. Yours is a Franka Hand with custom **fin-ray** fingers (soft-looking triangular fingers that wrap around objects). |
| **Finger joint** | The sliding motion of each finger. The "opening" of the hand is the sum of both fingers' positions. |
| **TCP** (tool centre point) | The one point we treat as "where the hand is": the spot between the finger pads. |
| **Pose** | A position (x, y, z) plus an orientation (which way it faces). Together: where something is and how it is turned. |
| **Quaternion** | Four numbers that describe an orientation. Used because they are better than angles for computers. You rarely need to read them. Written (x, y, z, w) or (w, x, y, z); the order matters and the project says which. |
| **Workspace** | The region the hand is allowed to reach. |
| **Controller** | A program that decides how much force each joint motor should use to move the arm to where you want. |
| **Impedance control** | A controller style where the arm acts like a **spring**: you give a target, the arm is pulled toward it with a chosen stiffness (here 900 newtons per metre). If something blocks it, it pushes softly instead of crashing through. |
| **CRISP** | The name of the specific impedance-controller software (from TU Munich) that your teammate's stack uses. |
| **End effector** | Another word for the hand/tool at the end of the arm. |
| **Peg-in-hole** | A classic robot test: pick up a cylinder (peg) and push it into a hole in a block. |
| **Demonstration / episode** | One complete recorded attempt at the task (about 40 seconds). A VLA is trained on many. |
| **Domain randomisation** | Changing things between episodes (part positions, lights, colours) so a model learns the task, not one exact picture. |

### AI words

| Word | Meaning |
|---|---|
| **VLA** (vision-language-action model) | An AI that looks at camera pictures, reads an instruction like "put the peg in the hole", and outputs robot actions. |
| **SmolVLA** | A small public VLA model from Hugging Face, trained on community robot data. We copied how its training cameras were arranged. |
| **LeRobot** | Hugging Face's format and toolkit for robot training data. Your VLA stack (not this folder) will convert to it. |
| **Policy** | The thing that decides actions; a VLA is a policy. |
| **Scripted demonstration** | A robot attempt made by a hand-written program (not a human, not an AI). `peg_task.py` is one. |

### Simulation words

| Word | Meaning |
|---|---|
| **Simulator** | A program that pretends to be the real world. |
| **Physics engine** | The part that calculates forces, contacts and motion. Here: **MuJoCo**. |
| **MuJoCo** | A fast, accurate physics engine popular in robotics. In this project it is "the truth": all motion is calculated by it. |
| **Isaac Sim** | NVIDIA's simulator, strong at realistic pictures (ray tracing). In this project it only draws. |
| **Digital twin** | A simulated copy of a real thing, kept faithful enough to stand in for it. |
| **Headless** | Running without a window. MuJoCo here is headless: it computes silently. |
| **Real time** | One simulated second takes one real second. Ours is real-time (measured ratio 1.00004). |
| **Rendering** | Turning a 3D scene into a 2D picture. |
| **Ray tracing / path tracing** | A way of rendering by following light rays, giving realistic reflections and shadows. Isaac's default "RTX Real-Time" already does some. |
| **Mesh** | A 3D shape made of thousands of tiny triangles. File types: STL, OBJ. |
| **USD / `.usda`** | The 3D scene file format Isaac uses (`.usda` = the readable text version). |
| **URDF** | A text file describing a robot: links, joints, meshes. |
| **XML (MuJoCo model)** | MuJoCo's own description of the robot and world. |
| **Collision** | Two shapes touching. Simulators detect it and push the shapes apart. |
| **Friction** | How much surfaces grip each other. Bigger number = grippier. |
| **Seed** | A whole number that picks one repeatable random arrangement. Seed 0 is the fixed standard layout; seed 3 is always the same "random" layout 3. |

### Camera words

| Word | Meaning |
|---|---|
| **Wrist camera** | A camera fixed to the robot's hand, so it moves with the arm. Real model: RealSense D405 (or D435; see section 12). |
| **Environment camera** | A camera fixed in the room (not on the robot), looking at the work table. |
| **Field of view (FOV)** | How wide the camera sees, in degrees. |
| **Intrinsics** (`fx`, `fy`, `cx`, `cy`) | Numbers describing the lens: focal length in pixels (`fx`, `fy`) and the picture centre (`cx`, `cy`). |
| **Optical frame** | The camera's own coordinate system: z points out of the lens, x to the picture's right, y down the picture. |
| **Depth image** | A picture where each pixel is a distance instead of a colour. |

### Software words

| Word | Meaning |
|---|---|
| **Terminal** | The text window where you type commands. |
| **Shell script (`.sh`)** | A text file of terminal commands. `scripts/stack.sh` is one. |
| **Python script (`.py`)** | A program written in Python. |
| **YAML (`.yaml`)** | A settings file: `name: value` lines. `config/scene.yaml` is one. |
| **JSON** | Another settings/data text format with `{ "name": value }`. |
| **`.npz`** | A file holding numeric tables (arrays) for Python. The episode recordings use it. |
| **Docker / container** | A sealed box holding a program together with its own copy of Linux and every library it needs. Containers run the same everywhere. Here the robot stack runs in a Docker container so your machine need not have ROS Jazzy. |
| **Image (Docker)** | The saved template a container starts from. Ours: `asu-fr3:0.1.0-dev`. |
| **Git** | Version tracking for files. This folder is a git repository with nothing committed yet. |
| **Repository (repo)** | A project folder tracked by git. `ASU-FR3` is your teammate's repo. |
| **Commit (pinned commit)** | One saved version in git. We "pin" `d281737`: always use exactly that version of ASU-FR3, even if newer ones appear. |
| **pytest** | The program that runs the automatic checks (tests). |
| **Log file** | A text file where a program writes what it is doing. Ours are in `output/`. |
| **Ctrl-C** | Pressing Control and C in a terminal stops the running program. |

### ROS words (explained fully in section 6)

| Word | Meaning |
|---|---|
| **ROS 2** | Robot Operating System: not an operating system but a toolkit for programs ("nodes") to send each other messages. |
| **Node** | One running program in ROS. |
| **Topic** | A named channel messages are sent on, like a radio frequency. |
| **Message** | One piece of data on a topic (for example one hand position). |
| **Publisher / subscriber** | The sender / the listener of a topic. |
| **Service** | Ask a question, get one answer (like a phone call). |
| **Action** | A long-running request with progress updates, such as "close the gripper to 25 mm" (like ordering a pizza: confirmation, progress, done). |
| **QoS** | Quality of service: delivery rules (guaranteed vs "best effort"). |
| **Domain ID** | A number (here **89**) that separates ROS networks so programs only see their own group. |
| **DDS / CycloneDDS** | The messaging engine under ROS. We configure it to use only the computer's internal loop (`lo`), so nothing leaks onto the network. |
| **Jazzy / Humble** | Versions of ROS 2. The robot stack uses Jazzy (inside Docker); the older Isaac_Lab project used Humble on the host. |
| **`/tf` (transform)** | The topic that says where every part is relative to every other part. |
| **RViz** | ROS's 3D viewer window: shows the robot and lets you drag a target. |
| **rqt_graph** | A ROS tool that draws all nodes and topics as a diagram. |
| **ros2_control** | The ROS framework that connects controllers to (real or simulated) hardware. |
| **Hz (hertz)** | Times per second. 50 Hz = 50 times a second. |

---

## 2. The goal in plain English

You have a **real robot arm** in a lab, with a gripper and a camera on its wrist. You want to train an AI (a VLA)
to do tasks with it, such as pushing a peg into a hole. Training an AI needs thousands of examples, and doing
thousands of real demonstrations is slow and risky. So we build a **simulated copy** of the lab, a *digital twin*:

* a physics simulation of the robot, table and parts that behaves like the real things, and
* a realistic picture of the lab, so that the camera images the AI sees look like the real camera's.

Then a **program** performs the task over and over in the simulation, with parts in different positions each
time, and we record what the cameras see and what the robot does. Those recordings are the AI's textbook.

### Why two simulators?

Each is good at one job:

* **MuJoCo** is excellent at physics, and your teammate has already tuned a MuJoCo model of your exact arm (its
  weights and friction were *identified* from the real robot). So MuJoCo decides **how things move**.
* **Isaac Sim** produces very realistic pictures. So Isaac decides **how things look**.

The rule we kept: **MuJoCo moves things, Isaac only copies the poses and draws**. If both simulated physics, they
would disagree and the twin would be wrong.

### Why the real robot's own control software?

The real robot is driven by a controller called CRISP plus a safety layer. We run that **same** software against
the simulated arm, so commands that work in simulation are the commands that will work on the real robot.

---

## 3. The big picture

![The whole system](guide/01_big_picture.png)

**Analogy: a puppet theatre filmed by a camera.**

| In the picture | Theatre analogy |
|---|---|
| MuJoCo | the real stage with real gravity and real wooden puppets |
| CRISP controller | the puppet's muscles: it pulls the puppet toward where you point |
| Safety gate | a bodyguard who refuses dangerous orders |
| Commander (RViz marker or script) | the puppeteer deciding where to move |
| RViz | the puppeteer's control desk |
| Bridge | a messenger who reports every puppet's position, 30 times a second |
| Isaac Sim window | a film crew with a beautiful camera and a lab set; they copy the positions the messenger reports |

Follow one command through it:
1. You drag the green ball in RViz, or the scripted task decides to move the hand.
2. The **commander** publishes the wanted hand pose on `/target_pose` (50 times a second).
3. The **safety gate** checks it; if fine it republishes it on `/target_pose_safe` (about 100 times a second).
4. The **CRISP controller** turns "hand should be there" into torques (turning forces) for the 7 joints, 1000 times a second.
5. **MuJoCo** applies the torques, calculates the motion and contacts, and reports joint angles.
6. The **bridge** reads those angles and part positions, works out where every body is, and sends them to Isaac on `/mj/body_tf`.
7. The **Isaac window** moves its meshes to those poses and draws the lab and two cameras.

---

## 4. What runs where

| Thing | What it is | Where it runs | Window? |
|---|---|---|---|
| **The stack** | MuJoCo + CRISP + safety gate + gripper server + RViz | Docker container `peg-lab-mujoco-stack-1` (image `asu-fr3:0.1.0-dev`, ROS Jazzy) | RViz only |
| **The commander** | `09_rviz_goal.py` (marker), or `peg_task.py` (scripted), or `peg_viewer.py` (MuJoCo window) | inside the stack container | marker in RViz, or a MuJoCo window |
| **The bridge** | `crisp/bridge.py` | its own container `peg-lab-bridge` | none |
| **The Isaac window** | `isaac/live_view.py` | directly on the machine, using Isaac Sim in `~/isaacsim` | yes |
| **The twin service** | `twin/twin_node.py` (ROS side) + `twin/agent.py` (host side) | container `peg-lab-twin` + a host Python process | none |
| **Tests** | pytest | a temporary container | none |

Machine used (**measured**): AWS g5.2xlarge cloud computer, 8 CPU cores, one NVIDIA A10G graphics card, 30 GB memory, Ubuntu 22.04.

All ROS programs use **domain 89** and CycloneDDS over the loopback interface, so they talk to each other and to nothing else.
The file `config/cyclone_lo.xml` says that.

### How the files get to the container

`./run.sh setup` makes a folder `build/asu` (a copy of your teammate's repository, at the pinned commit). Then
`crisp/stage.py` makes `build/stack`, which is `build/asu` plus our model, table, parts and scripts. The container
runs **from `build/stack`**. Your project folder is also mounted into containers as `/p`.

---

## 5. The scene and its coordinates

![Scene from above](guide/02_scene_topdown.png)

### The coordinate frame (every position in this guide uses it)

* **Origin (0, 0, 0)**: on the arm table's top, directly under the robot's base.
* **x**: forward, away from the robot into the room.
* **y**: to the robot's left.
* **z**: up.
* Distances in metres. (0.45 means 45 cm.)
* **Isaac** uses the same directions but its origin is on the floor, so Isaac's z = this z + **0.90 m** (the table height). The setting is `isaac_offset`.

### What is in the scene

| Item | Size and place | Source |
|---|---|---|
| Arm table | 160 x 100 cm, top 90 cm from the floor, spans x -0.80 to +0.20, y -1.26 to +0.34 | your measurements |
| Side table | 62 x 62 cm (white top 60 x 60), 90 cm high, touching the arm table, centred on the robot, spans x 0.20 to 0.82, y -0.31 to +0.31 | your measurements |
| Red peg | cylinder, radius 12.5 mm, length 80 mm, 50 g | **assumed** |
| Blue block | 80 x 80 x 40 mm, fixed, through-hole radius 13.5 mm (peg fits with 1 mm clearance, with 1.5 mm chamfer) | **assumed** |
| Spare pegs | green (lying down) and yellow (standing), same size as the red peg | **assumed** |
| Emergency stop | on the arm table at x -0.52, y -0.78, moved behind the robot so cameras do not see it | scene |
| Table cables | run straight back behind the base | scene |
| Room | walls, floor tiles, window with blue film, door, chairs, cabinet, PC, monitor, shelf | photos (+/-5 cm) or assumed |
| Ceiling lamps | two long tube lamps 1.20 x 0.12 m; the ceiling itself is not drawn so cameras can look in | **assumed** |

The **green dashed box** in the picture is where parts may start: part centres inside x 0.36 to 0.62 and y -0.22 to
+0.22, at least 0.13 m apart (room for the open hand). With **seed 0** the parts start at fixed standard places;
with any other seed they start at repeatable random places, and the block and spare pegs also get random turns, and
the hand's approach angle varies up to 25 degrees.

The **red dotted shape** is the safety gate's workspace (section 9).

### One table, two drawings

The tables are described once in `config/lab_config.yaml`. Isaac draws them as pretty boxes with wood texture;
MuJoCo uses the **same boxes** for collisions (`mj/lab_geometry.py` re-runs the drawing code and keeps the boxes).
So the hand cannot touch something in physics that is not in the picture, or the reverse.

---

## 6. ROS explained from zero

### The idea

Imagine a radio network. Different people (programs) can each **broadcast on a named channel** and anyone can
**tune in**. Nobody needs to know who is on the other end.

* The program = a **node**.
* The channel = a **topic**, with a name like `/target_pose`.
* One broadcast = a **message** of a fixed *type*, such as `geometry_msgs/PoseStamped` (a pose plus a timestamp).
* The sender is a **publisher**; a listener is a **subscriber**. Many of each can share one topic.

Examples from this project:
* The safety gate **publishes** `/target_pose_safe`; the controller **subscribes** to it.
* The MuJoCo node **publishes** the joint angles; the bridge, the gate and RViz **subscribe**.

### Three kinds of communication

| Kind | Like | Example here |
|---|---|---|
| **Topic** | a radio broadcast, continuous | `/franka/joint_states` (joint angles 700 times a second) |
| **Service** | a phone call: one question, one answer | `/safety_gate/reset` (clear a trip), `/twin/reset` (restart with a seed) |
| **Action** | ordering a pizza: you order, get progress, get "delivered" | `/franka_gripper/grasp` (close the hand to 25 mm with 20 N) |

### Message QoS (delivery rules), simply

* **Reliable**: every message must arrive, even if slower. Used for commands that must not be lost.
* **Best-effort**: fast, but a message may be dropped. Used for streams that refresh constantly.
* A subscriber must be compatible with the publisher; the interface doc lists each topic's QoS.

### Message type names

`sensor_msgs/JointState` means: package `sensor_msgs`, message `JointState`. In this project:

| Type | Carries |
|---|---|
| `geometry_msgs/PoseStamped` | one pose (position + orientation) with a time |
| `sensor_msgs/JointState` | names, angles, speeds and efforts of joints |
| `tf2_msgs/TFMessage` | many "frame A is at pose P relative to frame B" entries |
| `std_msgs/String` | text (we send JSON text for status) |
| `std_msgs/Float64MultiArray` | a list of numbers |
| `geometry_msgs/WrenchStamped` | a force and a torque with a time |
| `visualization_msgs/MarkerArray` | little shapes for RViz to draw |

### The picture ROS makes of itself: rqt_graph

`rqt_graph` draws nodes (ovals) and topics (lines or boxes). Real pictures from the running system (generated by `scripts/ros_report.sh`):

![rqt_graph: nodes and topics](ros/rqt_graph_nodes_topics.png)

It looks tangled because the stack has many nodes and about 40 topics. This simplified drawing shows the important chain:

![Simplified ROS graph](guide/04_ros_graph.png)

Read it as: robot_client (commander) -> `/target_pose` -> safety_gate -> `/target_pose_safe` -> controller -> MuJoCo -> joint states and `/tf`
-> bridge -> `/mj/body_tf` -> Isaac window. RViz listens to the targets and the state to draw the robot and the marker.

---

## 7. Every node

A node is one program in the ROS network. List from the running system (**measured** 5 Dec; source `docs/ROS_INTERFACES.md`):

| Node | In plain English | Who made it |
|---|---|---|
| `mujoco_sim` (also appears as `controller_manager`, `frankahardwareinterface`) | The physics. MuJoCo wrapped so ROS sees it as a robot: it receives torque commands and publishes sensor values, 1000 steps a second. | ASU-FR3 / CRISP |
| `cartesian_impedance_controller` | **The active controller.** Spring toward the target hand pose: 900 N/m position, 30 Nm/rad rotation. | CRISP |
| `joint_impedance_controller`, `gravity_compensation` | Other CRISP controllers, loaded but **not active**. | CRISP |
| `joint_trajectory_controller` | A controller that follows joint-angle paths; used by "go home" scripts, not by us. | ros2_control |
| `joint_state_broadcaster` | Publishes the arm's joint angles/speeds/efforts as `/franka/joint_states`. | ros2_control |
| `pose_broadcaster`, `twist_broadcaster` | Publish the hand's measured pose (`/current_pose`) and speed (`/current_twist`). | CRISP |
| `franka_robot_state_broadcaster` | Publishes the Franka-style state (external force estimates, desired pose...). The safety gate reads force from it. | franka_ros2 |
| `safety_gate` | The bodyguard (section 9). | ASU-FR3 |
| `franka_gripper` | Offers the gripper actions (`grasp`, `move`, ...) and publishes finger positions. | ASU-FR3 |
| `crisp_py_franka_hand_adapter` | A converter used by the CRISP Python library for the hand (unused here). | CRISP |
| `robot_state_publisher`, `joint_state_publisher` | Turn joint angles into the positions of every robot link (`/tf`). | ROS standard |
| `robot_client` | **The commander**: whichever script is running (`09_rviz_goal.py`, `peg_task.py` or `peg_viewer.py`). Only one at a time. | ASU / ours |
| `rviz2` and `transform_listener_impl_*` | The RViz window and its helpers. | ROS standard |
| `target_viz` | Draws the target against the actual hand as little markers in RViz. | ASU-FR3 |
| `peg_isaac_bridge` | **Ours.** Reads state, computes every MuJoCo body's pose, publishes `/mj/body_tf`. Never commands the robot. | this project |
| `isaac_renderer` | **Ours.** The Isaac window. Only listens and draws. | this project |
| `twin_node` (6 Dec) | **Added 6 Dec.** The `/twin/*` interface (section 13). | added 6 Dec |

---

## 8. Every topic, service and action

Grouped by purpose, with the plain meaning. "Rate" is how often messages arrive (**measured** 5 Dec). Full table
with QoS: [ROS_INTERFACES.md](ROS_INTERFACES.md).

### 8.1 Commands: telling the robot where to go

| Topic | Type | Meaning | Publisher -> subscriber | Rate |
|---|---|---|---|---|
| `/target_pose` | PoseStamped | **Where you want the hand**, in the base frame. This is the *action* a recorder should log. | commander -> safety_gate (RViz, target_viz) | 50 Hz |
| `/target_pose_safe` | PoseStamped | The same after the gate cleaned it. **The only pose target the controller reads.** | safety_gate -> controller | ~97 Hz |
| `/target_joint`, `/target_joint_safe` | JointState | The same idea in joint angles (used by "go home" scripts). | commander -> gate -> controllers | - |
| `/target_stiffness` | Float64MultiArray | How springy the arm should be. | commander -> controller | - |
| `/target_wrench` | WrenchStamped | An extra force to apply at the hand. | commander -> controller | - |

### 8.2 State: what the robot is doing now

| Topic | Type | Meaning | Rate |
|---|---|---|---|
| `/franka/joint_states` | JointState | The 7 arm joint angles, speeds, efforts. The most important sensor stream. | ~717 Hz (up to 1000 headless) |
| `/franka_gripper/joint_states` | JointState | The two finger positions; opening = their sum. | ~97 Hz |
| `/joint_states` | JointState | Arm + fingers merged, for the robot model. | ~1000 Hz |
| `/current_pose` | PoseStamped | Where the hand (TCP) actually is. | ~250 Hz |
| `/current_twist` | TwistStamped | How fast the hand is moving. | - |
| `/dynamic_joint_states` | DynamicJointState | Everything ros2_control knows about the joints. | - |
| `/franka_robot_state_broadcaster/...` (8 topics) | various | Franka-style details: estimated external forces on the hand and joints, last desired pose, full robot state. The gate trips on the external-force ones. | - |

### 8.3 Where everything is

| Topic | Meaning | Rate |
|---|---|---|
| `/tf` | Positions of every robot link, and of loose parts as `object/peg`, `object/spare_peg_green`... | ~119 Hz |
| `/tf_static` | Fixed positions of the robot (do not change). | once |
| `/robot_description` | The robot's body description (URDF text) with the fin-ray hand. | once |
| `/mj/body_tf` | **Ours**: the pose of every MuJoCo body, for the Isaac window. | 30 Hz |

### 8.4 Safety

| Name | Kind | Meaning |
|---|---|---|
| `/safety_gate/status` | topic, JSON text | `PASS`, `HOLD` or `TRIPPED`, the reason, and counters. 10 Hz. |
| `/safety_gate/workspace_markers` | topic | Draws the workspace box in RViz. |
| `/safety_gate/reset` | **service** | Clear a trip. Wrapped by `scripts/reset_gate.sh`. |
| `/safety_gate/follow_joint_trajectory` | **action** | A checked version of a joint path. |

### 8.5 The gripper

| Name | Kind | Meaning |
|---|---|---|
| `/franka_gripper/grasp` | action | Close until holding something: width, force (we use 25 mm, 20 N). |
| `/franka_gripper/move` | action | Open or close to a width. |
| `/franka_gripper/homing`, `/franka_gripper/gripper_action` | actions | Exist; unused here. |
| `/mujoco_hand/command`, `/mujoco_hand/state` | topics | Private link between the gripper server and the simulator. |

### 8.6 For RViz

| Topic | Meaning |
|---|---|
| `/lab_goal/update`, `/lab_goal/feedback` | The draggable green marker (sent to RViz) and your drag back. Exists only while the marker script runs. |
| `/fr3_target_markers` | Target vs actual hand, drawn by `target_viz`. |
| `/mujoco/object_markers` | Table area and parts as RViz shapes. |
| `/clicked_point`, `/goal_pose`, `/initialpose` | RViz's own tools; unused. |

### 8.7 The twin service (added 6 December, see section 13)

| Name | Kind | Meaning |
|---|---|---|
| `/twin/reset` | service (`rcl_interfaces/srv/SetParameters`) | Restart with a new layout: one parameter `seed`. Returns immediately; takes about 15 s to be ready (older note says 1-4 min). |
| `/twin/status` | topic, JSON | `READY`, `RESETTING`, `TRIPPED` or `DOWN`, plus seed and gate state. 2 Hz. |
| `/twin/episode_result` | service (`std_srvs/srv/Trigger`) | Did the peg end up in the hole? Returns success, depth, tilt, offset. |
| `/twin/health` | topic, JSON | For each state topic: its rate and age against the contract. 1 Hz. |

### 8.8 How fast each stream is

![Message rates](guide/03_rates.png)

Faster is smoother for the controller. The Isaac window only needs a few tens of poses a second to look fluid.
A heavy machine lowers these numbers (the joint states dropped to ~700 Hz while the Isaac window ran).

### 8.9 Delay (measured)

Messages arrive with a median age of about **2 ms** (95 % under 7 ms) on the control topics, and about 5-6 ms on
`/mj/body_tf`. So ROS message passing itself is fast. The 200-300 ms delay you noticed earlier is not explained by these numbers; the live window's own drawing (10-18 updates a second under heavy load) is the likelier source, but I did not measure end-to-end picture delay.

---

## 9. The safety gate

![Safety gate](guide/05_safety_gate.png)

**What it is.** A small program (from ASU-FR3) sitting between whoever commands and the controller. Think of an
airport security gate for commands.

**What it does to every target:**
1. *Clamps* it into an allowed region (a ring-shaped slice): distance from the base between **0.24 and 0.778 m**,
   angle within **+/-75 degrees** of straight ahead, height between **0.035 and 0.71 m**. (The red dotted
   region in the scene picture.)
2. *Limits the speed* of the target so the arm cannot be told to jump.
3. *Watches the robot.* If an **outside force over 15 N** is measured, or a joint nears its limit, it **trips**.

**States:** `PASS` (normal), `HOLD` (command was clipped), `TRIPPED` (arm freezes where it is).

**What a trip means for you.** It is normal when the hand pushes on something. The arm just holds still. To continue:
move your target to somewhere safe, then run `scripts/reset_gate.sh`. In manual mode the session stays open and the
marker comes back after the reset.

**One rule:** only **one program** may publish `/target_pose`. Two (for example RViz marker + task script) fight and the gate trips.

---

## 10. The controller and the scripted task

### 10.1 Impedance control as a spring

Picture the hand attached to the target point by an invisible spring. The stiffer the spring (900 N/m), the more
firmly the hand is pulled to the target; if the hand is blocked, it presses with a force equal to stiffness times
distance. That is why the arm is gentle with contact, and why the hand **sags a few millimetres** under its own
weight: the spring needs a little stretch to hold it.

The controller runs 1000 times a second and outputs a torque for each of the 7 joints.

### 10.2 The scripted peg-in-hole (`crisp/peg_task.py`)

![Task steps](guide/06_task_phases.png)

| Step | What happens |
|---|---|
| 1. open | Open the hand to 6 cm. |
| 2. approach | One continuous sweep over the peg and down so the grasp point is 6.5 cm above the peg's bottom. The aim is corrected while moving. |
| 3. grasp | Close with the `grasp` action: 25 mm target, 20 N per finger. |
| 4. lift | Lift 12 cm. If the peg was not lifted, the task stops with an error. |
| 5. transfer | Carry it over the blue block, high enough to pass over any spare peg, in one rounded path. |
| 6. align | Settle until the peg's bottom is within 0.8 mm (sideways) of the hole centre. |
| 7. insert | Push straight down at 8 mm per second, pausing if the peg catches, until 30 mm in. |
| 8. release | Open the hand. |
| 9. retract | Lift away 12 cm. |

**Success** (judged from the true peg pose): peg at least **20 mm** into the hole, tilt at most **3 degrees**,
bottom within **2.5 mm** (hole clearance 1.0 mm + 1.5 mm) of the hole centre.

**Why it is "cheating".** It reads the true peg and block positions from the simulator, like an operator who can
see perfectly. That is fine for producing demonstrations. A trained VLA must instead work from pictures.

**Why the motion is smooth.** The first version moved in stop-and-correct steps (18 separate motions per run) and
the hand visibly jerked. The new one uses rounded corners (3.5 cm), a smooth speed profile (minimum-jerk) and
corrects the aim while moving: 4-5 motions per run, peak acceleration 0.29 -> 0.13 m/s^2.

![Before and after motion](motion_before_after.png)

**Results (tested):** 16 random layouts succeeded, then 10 of 10 after the rewrite; worst result 0.97 mm from
centre; no safety trips; spare parts never moved.

### 10.3 Manual control

| Way | How |
|---|---|
| **RViz marker** (default) | Drag the arrows (one direction), the square (flat plane) or the ring (turn the hand) around the green ball. |
| **MuJoCo window** (`scripts/stack.sh --mujoco-window`) | `Ctrl` + right-drag moves the green target, `Ctrl` + left-drag turns it, `,` grasps, `.` opens. |
| **Gripper from a terminal** | `scripts/gripper.sh open`, `grasp`, `status`, `move 0.04`. |

Grasping and lifting by hand were checked. **Pushing the peg into the hole by hand did not succeed** in two
attempts by a script standing in for you.

---

## 11. Every file in the folder

Folder: `~/Desktop/mujoco-isaac-integeration/`. Convention: **"you run it"** = you type it; **"called by"** = another file starts it, you do not.

![Folder map](guide/10_folder_map.png)

### 11.1 The launcher and scripts (things you type)

| File | What it does | Notes |
|---|---|---|
| `run.sh` | **The one launcher.** All other commands go through it. It defines the helper functions (`mj` = run something in the stack's Docker image, `fr3` = run ASU's tool on the staged copy, `isaac_python` = run Python with Isaac Sim's own Python) and the command list (setup, stack, isaac, serve, record-states, replay, conform, smoke, up, down, test, fr3). | you run it; also sets `ROS_DOMAIN_ID=89` and accepts NVIDIA's license for Isaac via `OMNI_KIT_ACCEPT_EULA=YES` |
| `scripts/setup.sh` | Once per machine: fetch ASU-FR3 at the pinned commit, stage it, export the robot description for the controllers. | calls `run.sh setup` |
| `scripts/stack.sh` | Start MuJoCo (headless) + CRISP + RViz. Options: a seed number, `--task`, `--mujoco-window`. | calls `run.sh stack` |
| `scripts/isaac.sh` | Start the Isaac Sim window that follows the stack. Options: `--no-wrist`, `--view overview\|closeup`. | calls `run.sh isaac` |
| `scripts/gripper.sh` | Control the hand of the running stack: `open`, `close`, `grasp`, `status`, `move W`. (`grasp` is "close with force" using a lowered open-limit because ASU's tool treats anything under 7 cm as closed.) | calls `run.sh fr3 gripper` |
| `scripts/reset_gate.sh` | Show the safety gate state and clear a trip. | calls `run.sh fr3 gate` |
| `scripts/stop.sh` | Stop everything this project started: Isaac window, bridge, stack. | |
| `scripts/test.sh` | Run the offline automatic tests (about 20 s). | calls `run.sh test` |
| `scripts/serve.sh` | Start the twin as a service (section 13). | calls `run.sh serve` |
| `scripts/ros_report.sh` | Snapshot the running ROS graph into `output/ros_report/` (rqt_graph pictures, topic list, rates). | runs `crisp/peg_ros_report.py` |
| `scripts/rqt_graph.sh` | Open the live `rqt_graph` window (briefly allows the container to draw on your screen). | **not tried** by me |

### 11.2 Settings

| File | What it does |
|---|---|
| `config/scene.yaml` | **The file you will edit most.** Part sizes and positions, the task, camera lens and poses, motion speeds, which ASU version to use. Key by key in section 16. |
| `config/lab_config.yaml` | The lab: room, both tables, props, lamps. Shared by Isaac's drawing code and the MuJoCo collision boxes. Each value is tagged as given (your measurement), photo, or assumed. |
| `config/cyclone_lo.xml` | Tells the ROS messaging engine (CycloneDDS) to use only the computer's internal loop. |
| `contract/twin_contract.yaml` | The "promise" of the twin service: which topics, types, rates and maximum ages (section 13). Added 6 Dec. |

### 11.3 `mj/`: building the MuJoCo world (physics side)

| File | What it does | Called by |
|---|---|---|
| `mj/world.py` | **Builds the full MuJoCo world**: takes the ASU robot model, adds the table area, loose parts, a camera and a starting pose; offers the `World` helper class (reset to a layout, read gripper width, find parts). Contains no Isaac code. | `stage.py`, `bridge.py`, tests |
| `mj/lab_geometry.py` | Re-uses Isaac's table-drawing code, but instead of drawing it **records every collidable box**, so MuJoCo gets the same tables. | `world.py` |
| `mj/parts.py` | Decides where parts start for a seed (fixed for seed 0, random but repeatable otherwise), spaced at least 0.13 m apart. Also computes a part's resting pose (standing or lying). | `stage.py`, `world.py` |
| `mj/export_model.py` | Writes out every MuJoCo body's visible shapes (meshes, boxes) with colours, so Isaac draws exactly what the physics model contains. | `bridge.py` |
| `mj/control.py` | A small joint controller **only for the offline physics tests**, so tests run without ROS and give the same result each time. Never used for the task. | tests |

### 11.4 `crisp/`: running with the real controller stack

| File | What it does | Runs |
|---|---|---|
| `crisp/stage.py` | Makes `build/stack`: copies the ASU repo, writes our model and scene for the chosen seed, writes `peg_scene.json` (the layout), and makes a MuJoCo-window scene with a draggable target. | in Docker, at every start |
| `crisp/peg_task.py` | **The scripted peg-in-hole** (section 10.2). Classes: `Watcher` (listens to finger and part poses), `Gripper` (calls the grasp/move actions), `Motion` (smooth paths with live correction, insertion). Prints `TASK_RESULT` with success and numbers. | inside the stack |
| `crisp/peg_viewer.py` | The optional MuJoCo window for manual control with a draggable green target; goes through the same safety gate. | inside the stack |
| `crisp/bridge.py` | Reads joint/finger/part states, computes all body poses with the same MuJoCo model, publishes `/mj/body_tf` at 30 Hz. Re-reads the layout when you restart with another seed. `--export-only` just writes the shapes and exits. | container `peg-lab-bridge` |
| `crisp/peg_ros_report.py` | Collects the ROS graph into pictures and tables (used by `ros_report.sh`). | inside the stack |
| `crisp/replay_poses.py` | Stage 2a of recording (section 13): from a recorded episode computes the pose of every body, **without physics**. | Docker |

### 11.5 `isaac/`: the pictures

| File | What it does |
|---|---|
| `isaac/live_view.py` | **The Isaac window.** Opens Isaac Sim with the lab, adds the two viewports (environment camera, wrist camera), listens to `/mj/body_tf` and moves the meshes. Contains the camera-lag fix (section 12). Prints `LIVE_OK` when done. |
| `isaac/render_stage.py` | Builds the Isaac stage: lab room + one flat prim per MuJoCo body + cameras + lights. Has the `Mirror` class (applies poses, mirrors one finger's screws, places the delayed wrist camera). No physics objects, ever (a test checks it). |
| `isaac/replay_render.py` | Stage 2b: with no window, takes body poses and renders PNG pictures of both cameras, one per recorded row. Options `--max-frames`, `--quality realtime\|path`. |
| `isaac/lab/lab_environment.py` | Draws the lab room and the tables, props, lamps, from `lab_config.yaml`. (Copied from the first project.) |
| `isaac/lab/layout.py` | Calculates table and robot positions from the config; pure Python (no Isaac needed), so MuJoCo can reuse it. |
| `isaac/lab/usd_helpers.py` | Little helpers for drawing: materials, textured boxes, cylinders, cables. |

### 11.6 `twin/`: the service and recording tools (added 6 December; **read, not run** by me)

| File | What it does |
|---|---|
| `twin/twin_node.py` | ROS node that offers `/twin/reset`, `/twin/status`, `/twin/episode_result`, `/twin/health`. Never commands the robot. |
| `twin/agent.py` | Plain Python on the host: reads a reset request and restarts the stack by calling `run.sh up SEED`. |
| `twin/twin_client.py` | A Python class `TwinClient` for other programs: `reset(seed)`, `status()`, `episode_result()`, `health()`. |
| `twin/conformance.py` | Checks the running twin against the contract (types, QoS, rates, ages). `./run.sh conform`. |
| `twin/smoke_test.py` | End-to-end check of the `/twin/*` interface; resets to another seed and back (3-9 minutes). `./run.sh smoke`. |
| `twin/record_states.py` | Reference recorder: writes an episode `.npz` from the live twin at 30 Hz. |
| `twin/episode_check.py` | Validates an episode file before replay. |
| `twin/episode_format.md` | Describes the `twin_episode_v1` file (keys `t`, `q`, `fingers`, `seed`, `part_names`, `parts`). |

### 11.7 Tests

| File | Checks |
|---|---|
| `tests/conftest.py` | Shared setup: a fresh `World` for each test. |
| `tests/test_model.py` | Model correctness and geometry (section 17). |
| `tests/test_physics.py` | Physics behaves like textbook mechanics (section 17). |
| `tests/test_contract.py` | The contract file is well formed. |
| `tests/test_episode_format.py` | The episode checker accepts good files and rejects bad ones. |

### 11.8 Documents and pictures

| File | Content |
|---|---|
| `README.md` | Short entry point. (Predates the twin additions.) |
| `RUNBOOK.md` | Run guide: the two commands. |
| `docs/BEGINNERS_GUIDE.md` | This file. |
| `docs/COMPLETE_GUIDE.md` | The earlier, more technical complete guide. |
| `docs/ROS_INTERFACES.md` | Every node/topic with publishers, subscribers, QoS, rates. |
| `docs/CAMERAS.md` | Camera settings, positions, reasoning, SmolVLA findings. |
| `docs/SYSTEM_VERIFICATION.md` | What was tested and the design choices. |
| `docs/camera_*.png`, `docs/motion_before_after.png` | Pictures used in those documents. |
| `docs/ros/*` | `rqt_graph` pictures, `interfaces.txt` (message definitions), `node_info.txt` (each node's connections). |
| `docs/guide/*.png` | The 11 diagrams of this guide. |

### 11.9 Assets

| File | Content |
|---|---|
| `assets/robot/fr3_custom_gripper.urdf` | The robot description for Isaac: your URDF with white finger brackets, black-metal screws, adjusted camera frame. |
| `assets/textures/*.png` | Floor tile, wall tile, wood textures cut from your lab photos. |

### 11.10 Folders created for you (not in git)

| Folder | Content |
|---|---|
| `build/asu` | A copy of your teammate's repo at the pinned commit. Do not edit. |
| `build/stack` | The runnable staged copy (made by `stage.py`). Regenerated at each start, so edits here are lost. Contains `data/` where the container may write. |
| `build/*.npz`, `build/zz_*.py` | Leftover scratch files from experiments (safe to delete; not needed). |
| `output/` | Logs (`stack_seed_N.log`, `isaac_window.log`, `bridge.log`, `task.log`), `model.npz` (the shapes for Isaac), replays, conformance results, ROS report. |
| `usd/` | Isaac scene files generated at run time. |

### 11.11 Files of the teammate's stack you will meet (inside `build/stack`, not ours)

| Name | Meaning |
|---|---|
| `./fr3` | ASU's launcher. We call it as `./run.sh fr3 ...`. |
| `09_rviz_goal.py` | The RViz draggable-marker commander. |
| `lab_common.py`, `lab_config.py` | ASU's helper modules our scripts import. |
| `models/fr3_fric_gravcomp_v9f.xml` | The identified FR3 + fin-ray gripper MuJoCo model ("v9f"). |

### 11.12 The other projects on the Desktop

| Folder | What it is |
|---|---|
| `~/Desktop/Isaac_Lab` | The **first project**: lab in Isaac Sim with Isaac itself simulating physics and its own ROS camera graph (Humble). Still works. Main commands: `./run.sh open`, `sim`, `build`, `validate`, `render`. |
| `~/Desktop/mujoco-isaac-recording-archive` | A runnable copy of this project **with** the recording/rendering system, from before it was taken out. Kept for the VLA stack. |
| `~/Desktop/ASU-FR3` | Your teammate's own clone. |
| `~/Desktop/VLA_stack`, `~/Desktop/mujoco-isaac-integerated-VSI` | New since 6 Dec; I did not look inside. |

---

## 12. Cameras and the Isaac window

### 12.1 The two cameras

| | Wrist camera | Environment camera |
|---|---|---|
| Mounted on | the robot's hand (moves with it) | fixed in the room |
| Picture size | 848 x 480 | 640 x 480 |
| Lens (current main-project setting) | **D405**: 87 degree field of view, fx = fy = 446.8 | **assumed** D435 colour: fx = 615 (about 55 x 43 degrees) |
| Position | fixed in the hand frame at (0.0434, -0.0083, 0.0599) m, fitted by eye to your reference picture | in the base frame at (0.99, 0, 0.52) m, tilted 42.7 degrees down, looking at (0.48, 0, 0.05) |
| Setting in | `config/scene.yaml` -> `camera:` | `config/scene.yaml` -> `environment_camera:` |

![Environment view](camera_environment.png)

**Why the environment camera is there.** SmolVLA was trained on 481 community datasets, mostly with a small arm;
cameras were sorted into the order top, wrist, side, and no camera positions are published. We copied the
authors' own "top" view layout (camera facing the robot, work in the middle), then moved it closer and lower so
most of the picture is the work table: the room's share of the picture fell from about 53 % to 15 %; the new table
rose from 23 % to 61 %. All parts are in the picture for 300 random layouts; the peg is visible in 100 % of sampled
frames and the hole in 71 %.

For your VLA stack: environment picture = `camera1`, wrist picture = `camera2`.

**The wrist lens question (needs your decision).** On 5 December you said the lab camera is a **D435**, so I
changed the lens to the D435 values (69.4 degrees, fx = 612.3) and kept the D405 body. By 6 December the main
project's `scene.yaml` showed the **D405** values again; I did not change it back. `~/Desktop/Isaac_Lab` still has the
D435 lens. Pick one and make both agree.

![Wrist view](camera_wrist_d435.png)

**Start pose.** At the controller's default home pose the hand is above the environment picture. A "ready pose" with
the fingers in view was measured: joints (0, -0.1521, 0, -2.4724, 0, 2.3288, 0.7853), hand at (0.46, 0, 0.23); the
Cartesian target to ask for is (0.4645, 0, 0.2281). It is not set as a default anywhere.

![Ready pose](camera_ready_pose.png)

**Depth** is ideal in simulation (no noise or gaps). A real D435 cannot measure as close as the fingers.

### 12.2 How the Isaac window follows MuJoCo

Isaac builds a stage: the lab room plus **one flat object per MuJoCo body**, carrying the same meshes MuJoCo uses.
It has **no articulation and no physics**. Every 33 ms or so the bridge sends all body poses; the window writes
them into those objects in one go. So Isaac cannot disagree with MuJoCo about where anything is.

### 12.3 The camera-lag bug (why the wrist picture jerked)

![Camera lag](guide/08_camera_lag.png)

**Symptom:** the wrist picture jerked when the arm moved, and the gripper (which is fixed to the camera and should
never move in the picture) jumped about.

**Cause:** in the live window, Isaac applied a camera's new pose **one update before** it applied the meshes'
new poses. The picture combined a new camera pose with old mesh poses. Since the gripper is rigid to the camera,
it appeared to move; in fast motion the camera even ended up inside the hand and the picture went black.

**Fix:** the window creates its **own wrist camera** (not a child of the hand) and moves it one update after the
meshes. Now camera and meshes always agree. **Tested** by reading the screen with real window code and a replayed
fast motion: gripper displaced in 161 of 321 moving pictures before, 0 of 308 after. You also confirmed it by eye.

Two Isaac renderer settings (`hydraEngine.waitIdle`, `checkForHydraRenderComplete`) remain on in `live_view.py`; they
helped when saving pictures to files but were not enough alone on screen.

The first project (`Isaac_Lab`) was checked for the same lag with a hard arm swing: **none**.

### 12.4 Looks (only Isaac; never affects physics)

Black robot bands, fingers and bolts (the model's "0.2 grey" looks grey when drawn, so it is recoloured to real black
(0.012)), white hand shell and camera holder, black-metal screws with their heads toward the camera on **both**
fingers (one finger's screws are modelled the other way round and are mirrored through its bracket), lab textures
from your photos, and two tube lamps. All by eye.

### 12.5 Frame rate

The window redraws about 10-18 times a second. The machine is heavy: physics + RViz (drawn in software on the CPU)
+ Isaac on 8 cores gave load averages up to 27. Shrinking or minimising RViz helps. This is not a ROS problem; the
controller stays at 1 kHz (0-6 missed deadlines per headless run, 54-112 with Isaac open).

---

## 13. The twin service and the two-step recording

Added on 6 December by another session or person. **I read these files and ran the offline tests (66 passed); I did
not start the service.**

### 13.1 Why a service?

Your VLA program will run in a **different container**. It needs a fixed, documented way to say "restart with layout
seed 5", "is the twin ready?", "did the peg go in?". The twin offers that as ROS services/topics, and a
**contract file** states what is promised.

![Twin service](guide/11_twin_service.png)

How a reset works: your program calls `/twin/reset` with `seed=5`; `twin_node.py` writes a request file; `agent.py`
(on the host, because Docker is controlled from the host) runs `./run.sh up 5`, which restarts the stack with the new
layout; `/twin/status` shows `RESETTING` and then `READY`.

### 13.2 The contract (`contract/twin_contract.yaml`, version 0.2, draft)

Lists: the **state topics** (name, type, expected rate, maximum age), the **command interfaces**, the four
**lifecycle** items (`/twin/*`), and the replay inputs/outputs. `./run.sh conform` compares the running twin to it.
Note from the contract: rates are measured headless; with the Isaac window open the joint states drop to ~700 Hz,
and the checker fails below half the contract rate.

### 13.3 The two-step recording

Why separate recording from picture-making: drawing pictures slows physics. So:

![Two stages](guide/09_two_stage.png)

1. **Stage 1** record only robot **states** (joint angles, finger positions, part poses) at 30 Hz while the twin runs: `./run.sh record-states OUT.npz SECONDS`, or your VLA stack's own recorder.
2. **Stage 2** later, with no physics: `./run.sh replay EPISODE.npz` works out every body's pose from the states, then Isaac renders **one picture per recorded row** for both cameras. About 5 frames per second.

The episode file `twin_episode_v1` (`.npz`): `t` (times), `q` (N x 7 joint angles), `fingers`, `seed`, optionally `part_names` and `parts` (N x P x 7 poses).
The replay output folders are named `d405` and `d435` (wrist and environment) whatever lens the config uses.

---

## 14. Every command

Run from `~/Desktop/mujoco-isaac-integeration`. Easiest start: **two terminals**.

![Start sequence](guide/07_startup.png)

### 14.1 Everyday

| Command | What it does | What you see |
|---|---|---|
| `scripts/setup.sh` | **Once per machine.** Fetches ASU-FR3 at the pinned commit, builds the staged copy, exports the controller's robot description. | "ASU-FR3 at d281737 ...", "controller URDF exported" |
| `scripts/stack.sh` | Starts MuJoCo + CRISP + RViz with layout seed 0. Then you drag the hand. | RViz opens on the right half of the screen; "MANUAL CONTROL: in RViz drag the arrows..." |
| `scripts/stack.sh 3` | Same, with random layout 3. | |
| `scripts/stack.sh 3 --task` | Runs the scripted peg-in-hole first (about 40 s), prints `TASK_RESULT`, then gives you the marker. | `TASK_...` lines |
| `scripts/stack.sh --mujoco-window` | Drag in a MuJoCo window instead of RViz. | **not re-tested** after the split |
| `scripts/isaac.sh` | **Second terminal.** The Isaac window; main view = environment camera, wrist view beside it. First start can take minutes (shader compile). Close the window to stop. | "opening the Isaac Sim window ..." |
| `scripts/isaac.sh --no-wrist` | One view only (faster). | |
| `scripts/isaac.sh --view overview` (or `closeup`) | Main view from the room instead. | |
| `scripts/gripper.sh open` / `grasp` / `status` / `move 0.04` | The hand of the running stack. | |
| `scripts/reset_gate.sh` | Print the safety gate's state, then clear a trip. | |
| `scripts/stop.sh` | Stop the Isaac window, bridge and stack. | "stopped" |
| `scripts/test.sh` | Offline tests (~20 s). | "66 passed" (6 Dec) |

Either window may start first. To change layout: `Ctrl-C` the stack terminal and restart it with another seed; the
Isaac window stays open and re-reads the layout.

### 14.2 `run.sh` (the real launcher; scripts just call it)

| Command | Meaning |
|---|---|
| `./run.sh setup` | as `scripts/setup.sh` |
| `./run.sh stack [seed] [--task] [--mujoco-window]` | as `scripts/stack.sh` |
| `./run.sh isaac [--no-wrist] [--view overview\|closeup\|environment]` | as `scripts/isaac.sh` |
| `./run.sh up [seed]` | headless stack only (no RViz); used by the twin agent |
| `./run.sh down` | stop the stack |
| `./run.sh test [pytest options]` | run the tests |
| `./run.sh serve [seed]` | twin as a service |
| `./run.sh smoke [--no-reset]`, `./run.sh conform [seconds]` | live checks of the twin |
| `./run.sh record-states OUT.npz SECONDS` | record an episode of states |
| `./run.sh replay EPISODE.npz [OUTDIR] [--max-frames N] [--quality realtime\|path]` | states -> pictures |
| `./run.sh fr3 <args>` | any ASU `./fr3` command on the staged stack |

### 14.3 `./run.sh fr3 ...` (ASU's tools)

| Command | Meaning |
|---|---|
| `./run.sh fr3 ctl mujoco` | List controllers and which is active. |
| `./run.sh fr3 gate mujoco status` / `reset` | Safety gate state / clear a trip. |
| `./run.sh fr3 gripper mujoco open` / `status` / `move W` / `close --open-above 0.04` | The hand. |
| `./run.sh fr3 ros2 topic list -t` | Any `ros2` command inside the stack container (topic list with types). |
| `./run.sh fr3 ros2 topic echo --once --field pose.position /current_pose` | Read the hand position once. |
| `./run.sh fr3 ros2 topic hz /franka/joint_states` | Measure how fast a topic arrives. |
| `./run.sh fr3 run mujoco 09_rviz_goal.py` | Start the RViz marker by hand. |
| `./run.sh fr3 run mujoco peg_task.py` | Start the scripted task by hand. |
| `./run.sh fr3 logs mujoco` / `shell mujoco` / `monitor mujoco` | Follow the log / open a shell inside / live dashboard. |
| `./run.sh fr3 setk mujoco KPOS KROT` | Change stiffness live. |

### 14.4 Useful checks

```bash
docker ps --format '{{.Names}} {{.Status}}'   # peg-lab-mujoco-stack-1, peg-lab-bridge (peg-lab-twin if serving)
nvidia-smi                                      # graphics card alive? "driver/library mismatch" = reboot needed
cat /proc/loadavg                               # above ~8 on this machine = everything stutters
tail -f output/stack_seed_0.log                 # what the stack is doing
tail output/isaac_window.log output/bridge.log # the Isaac window and bridge
cat output/manual_control.log                   # the marker / MuJoCo-window script
```

### 14.5 The first project (`~/Desktop/Isaac_Lab`)

| Command | Meaning |
|---|---|
| `./run.sh open` | Open the lab in Isaac Sim's GUI (press Play to simulate). |
| `./run.sh sim` / `sim --demo` / `sim --headless` | Simulate; `--demo` sweeps a joint and the gripper. |
| `./run.sh build` / `build --reimport` | Regenerate the scene after editing `config/lab_config.yaml`; reimport re-converts the URDF. |
| `./run.sh validate` | 21 headless checks of dimensions, tracking, gripper. |
| `./run.sh render` | Save all camera views to `docs/renders/`. |
| `./run.sh textures` | Re-cut textures from the photos. |
| `./run.sh apply-camera CAPTURE` / `compare CAPTURE` | Load real camera intrinsics / render sim beside real images. |

I ran its tests on `ROS_DOMAIN_ID=78` so they never meet this project's domain 89.

### 14.6 Git (nothing is committed yet)

```bash
git config user.name "Your Name" && git config user.email "you@example.com"   # your own values first
git add -A -- . ':!.vscode' && git commit -m "message"
```

---

## 15. Recipes

| I want to ... | Do this |
|---|---|
| Run the system the first time | `scripts/setup.sh` once; then terminal A: `scripts/stack.sh`; terminal B: `scripts/isaac.sh` |
| Drive the arm by hand | In RViz drag the green marker's arrows/square/ring; watch Isaac copy it |
| Pick up the red peg by hand | `scripts/gripper.sh open`; bring the hand down so the peg is between the fingers, grasp point about 6.5 cm above the table; `scripts/gripper.sh grasp` |
| Watch the scripted task | `scripts/stack.sh 3 --task` (and `scripts/isaac.sh` in the other terminal) |
| Try a different part layout | `Ctrl-C` the stack, then `scripts/stack.sh 7` (any whole number) |
| Clear a safety trip | Move the target away from the obstacle, then `scripts/reset_gate.sh` |
| Stop everything | `Ctrl-C` in the stack terminal, close the Isaac window, or `scripts/stop.sh` |
| Change a part's size | Edit `peg:` or `block:` in `config/scene.yaml`, restart the stack |
| Change the camera lens or position | Edit `camera:` / `environment_camera:` in `config/scene.yaml`, restart the Isaac window |
| Move or resize the tables | Edit `config/lab_config.yaml` (`table:`, `side_table:`), restart both |
| See the ROS graph | `scripts/rqt_graph.sh` (live, untested) or `scripts/ros_report.sh` (saves pictures in `output/ros_report/`) |
| Check topic speed | `./run.sh fr3 ros2 topic hz /franka/joint_states` |
| Check nothing is broken | `scripts/test.sh` |
| Use the twin from a VLA program | `./run.sh serve`, then `TwinClient().reset(seed)` in your program (section 13) |
| Record a run then make pictures | `./run.sh record-states output/ep1.npz 40` while the twin is driven; then `./run.sh replay output/ep1.npz` |
| Update the ROS documents after a change | `scripts/ros_report.sh` while the stack runs |

---

## 16. Settings, key by key

### `config/scene.yaml`

| Section / key | Plain meaning |
|---|---|
| `physics.asu_repo`, `asu_commit` | Where to get your teammate's code and **which exact version** (`d281737`). |
| `physics.model`, `scene` | The MuJoCo robot model files (v9f). |
| `physics.timestep` | Physics step: 0.001 s (1 ms). |
| `isaac_offset` | Isaac's z = MuJoCo z + 0.90. |
| `appearance.*` | Looks only: `black`, `screw_metal`, `flip_screws`, `recolor` (white hand and camera holder). |
| `camera.*` | Wrist camera: size, `fx/fy/cx/cy`, `optical_xyz` (position in the hand), `optical_quat_xyzw` (orientation). |
| `environment_camera.*` | `eye` (where), `target` (what it looks at), size, `fx`. |
| `static.table_friction` | 0.6 |
| `peg.*` | `radius`, `length`, `mass`, `friction`, nominal `xy`, colour. |
| `block.*` | `size`, `hole_radius`, `chamfer` (the rounded edge at the hole mouth), `segments` (48 wedges form the round hole), `xy`, `yaw_deg`. |
| `parts.area`, `min_gap`, `spares` | Where parts may start; minimum spacing; the extra pegs (name, place, turn, lying or standing, colour). |
| `task.*` | `grasp_above_peg_bottom` 0.065, `insert_depth` 0.030, `grip_force` 20 N, `open_width` 0.06, `randomize_grasp_yaw_deg` 25, success limits (20 mm, 3 deg). |
| `crisp.*` | Motion: `yaw_deg`, `lin_speed` 0.08 m/s, `ang_speed` 0.4, `servo_rate`/`servo_max_speed` (how it corrects while moving), `corner_round` 0.035, `insert_speed` 0.008, `align_tolerance_mm` 0.8. |
| `harness.*` | Gains for the test-only joint controller. Not used for the task. |

Tags in comments: `[measured]` = your numbers, `[assumed]` = chosen for the demo; replace with real measurements.

### `config/lab_config.yaml`

`table` (arm table size, rim, legs, shelf, casters), `side_table` (with `enabled`), `robot` (placement and home pose),
`room` (walls, window, door, steps), `props` (monitor, emergency stop, cables, PC, keyboard... each with `enabled`),
`cameras` (used by the first project), `lighting` (`ceiling_lights`, `dome_intensity`), `physics`, `ros2`.

---

## 17. Tests

`scripts/test.sh` runs 66 automatic checks (**tested** 6 Dec, all pass). Each compares the simulation with
elementary physics or with itself.

| Test (file) | What it proves |
|---|---|
| Kinematics match the controller's URDF over 25 random poses (`test_model`) | The robot in physics has the same shape as the one the controller thinks it has. |
| Our additions leave the ASU robot unchanged | We only *added* table/parts to the teammate's model. |
| Arm parameters equal the identified v8f | The identified arm was not altered. |
| Joint limits, masses, no start penetration | Sanity. |
| Hole radius, side-table and arm-table dimensions | Geometry equals the config. |
| Environment camera frames the table, all parts visible in 300 layouts, room < 20 % | The camera framing claim. |
| Parts placed inside the area and spaced; parts rest where put | Randomisation is valid. |
| Free fall equals 1/2 g t^2 (`test_physics`) | Gravity and time are right. |
| Resting peg's contact force equals its weight | Contact forces are right. |
| Friction: a cube holds below 31 degrees, slides above | Coulomb friction with mu 0.6. |
| No drift without commands | The arm sits still. |
| Controller reaches joint targets within 2 mrad | Control works. |
| Gripper reaches 0, 0.035, 0.08 m widths | Fingers work. |
| Grip pull-out force near 40 N | Grip strength is physically sensible (2 fingers x 20 N x friction 1). |
| Hole accepts a peg at 0 and 1.5 mm offset, rejects 4 mm | The peg-in-hole is genuinely tight. |
| Stays finite under random commands | No numeric blow-up. |
| Contract and episode-format tests | The twin files are well formed. |

**Not covered:** the live window, RViz, the scripted task end to end (checked by hand), anything on the real robot.

---

## 18. What went wrong and why

| Problem | Real cause | Solution |
|---|---|---|
| Isaac hung at start | Waiting for NVIDIA's license prompt | `OMNI_KIT_ACCEPT_EULA=YES` in the scripts |
| Wrist image upside-down | Camera frame convention | Re-oriented to the URDF optical frame |
| Camera info ignored the image centre | Isaac lens offsets are not reported in `camera_info` | OpenCV pinhole lens schema |
| MoveIt aborted | Arm too soft in Isaac | Drive gains raised to 3000 / 100 |
| Peg wobbled standing | MuJoCo gives a cylinder-on-box one contact point | Eight small foot spheres, friction lowered to 0.4 |
| Live image showed the previous pose | Too few render subframes | 4 subframes |
| Controller URDF had the stock hand | `./fr3 urdf` ignored the custom hand | `setup` sets `FR3_CUSTOM_HAND` and the TCP explicitly |
| "Black" parts looked grey | Model's 0.2 colour renders grey | Recoloured to true black |
| Footage jerked (stage 1) | The first task moved in stop-and-correct steps | Continuous smooth motion |
| Footage jerked (stage 2) | The one-update camera lag (section 12.3) | Camera moved one update later |
| A safety trip closed the whole session | The control script exited and the wrapper tore down everything | Session now waits for reset and restarts control |
| "GPU driver/library mismatch", Isaac black | The driver auto-updated | Reboot; first start recompiles shaders (up to 5 minutes) |
| Rare Isaac crash at start (about twice) | A startup crash inside Isaac | Run it again; never start two Isaac programs at once |
| Machine overloaded in manual mode | RViz software drawing + physics + Isaac on 8 cores | Shrink RViz (not fundamentally fixed) |
| Bolts: nuts showing on one finger | One finger's screws modelled the other way round | Mirrored through that finger's bracket |
| Git commit impossible | No git name/email configured | Pending your values |

---

## 19. What is not finished

* **Nothing is compared with the real robot, real camera or real parts.** Part sizes, masses, friction, lenses and the wrist pose are assumed or fitted by eye.
* The wrist **lens** (D405 vs D435) is inconsistent between projects (section 12.1).
* **Inserting by hand** through the marker is not demonstrated.
* Not run by me: the twin service, `record-states`, `replay`, `conform`, `smoke`, `scripts/rqt_graph.sh`, the MuJoCo-window mode since the split, installation on a blank machine.
* The simulated depth is ideal.
* VR teleoperation was skipped on purpose; LeRobot export is for your VLA stack.
* The `README.md` and part of `RUNBOOK.md` predate the 6 December additions; `SYSTEM_VERIFICATION.md` calls `Isaac_Lab` "retired" while its own README still treats it as a working project.
* Safety: only the **simulation** had the emergency stop and cables moved out of the camera's view. In the real lab keep the real stop connected and within reach.
* Before sharing: commit the files, add a licence and names, credit the ASU-FR3 author, replace assumed values with measurements.

Suggested order: (1) measure real parts and calibrate the real camera; (2) settle the D405/D435 question; (3) decide the action/observation format your VLA stack wants; (4) record states headless, render afterwards.

---

## 20. Troubleshooting

| Symptom | Do this |
|---|---|
| The arm stops following the marker | The safety gate tripped. Move the target away, run `scripts/reset_gate.sh`. |
| "the stack did not come up" | `scripts/stop.sh`, retry; read `output/stack_seed_N.log`. |
| Isaac window black ("hydracreate") | First start after a driver update: wait up to 5 minutes. |
| "Isaac failed (a startup crash?)" | Run `scripts/isaac.sh` again; do not start two Isaac programs at once. |
| `nvidia-smi` says "driver/library mismatch" | Reboot the machine. |
| Everything stutters, `loadavg` above 8 | Shrink or minimise RViz, close other windows, stop extra stacks. |
| Gripper jumps in the wrist view | Should not happen now; record the window and report. |
| Two stacks seem to run | `docker ps`, then `scripts/stop.sh`. |
| Nothing in Isaac after a restart | Start `scripts/isaac.sh`; the bridge re-reads the layout automatically. |
| Pictures too dark or bright | `lighting:` in `config/lab_config.yaml`. |
| Hand does not move at all | Is more than one program publishing `/target_pose`? Only one commander at a time. |
| `run.sh` says "run ./run.sh setup first" | Run `scripts/setup.sh`. |
