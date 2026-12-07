# The complete guide: what we built, why, and how to run it

Written on 6 December 2026 for the owner of this lab. It explains the whole system in one place: what was done and
why, how the parts fit together, every command, every setting, what was tested, what went wrong, and what is still
open. Other documents go deeper on single topics and are linked where they matter:

**New to all this? Start with [BEGINNERS_GUIDE.md](BEGINNERS_GUIDE.md)**: plain-English dictionary, every file, node, topic and command, with diagrams.

| Document | Topic |
|---|---|
| [../README.md](../README.md), [../RUNBOOK.md](../RUNBOOK.md) | short entry points |
| [ROS_INTERFACES.md](ROS_INTERFACES.md) | every ROS node and topic, with `rqt_graph` pictures |
| [CAMERAS.md](CAMERAS.md) | camera settings, poses, the SmolVLA reasoning |
| [SYSTEM_VERIFICATION.md](SYSTEM_VERIFICATION.md) | test results and design choices |
| [../twin/episode_format.md](../twin/episode_format.md), [../contract/twin_contract.yaml](../contract/twin_contract.yaml) | the twin service interface (added 6 December) |

**How much of this was checked.** Each statement below falls into one of three groups:
*measured* (I ran it and saw the number), *read* (I read the code or file but did not run it), or *assumed*
(a value I chose because nothing real was available). The tables say which. Nothing in this guide has been compared
with the real robot, the real camera or the real parts.

---

## 1. The big picture

You have a Franka FR3 arm with a custom fin-ray gripper and a RealSense wrist camera, on a table in a lab. The goal is
a **simulated copy of that cell** that a VLA (vision-language-action) model can be trained and tested on, with
scripted demonstrations and randomised conditions.

The copy is built from three ideas:

1. **Physics and control run in MuJoCo, headless, under the real controller stack.** Your teammate's ASU-FR3 repository
   already models your real arm (identified parameters), the CRISP Cartesian impedance controller and a safety gate.
   We reuse it unchanged, so the simulated arm is commanded the same way the real one is.
2. **Isaac Sim only draws.** It copies MuJoCo's poses into a photographic model of the lab and renders cameras. It
   never simulates or commands anything. (Two simulators fighting over physics is the usual way digital twins go wrong.)
3. **RViz is the control and inspection window.** You drag the hand in RViz, or run the scripted task.

```
 you (mouse in RViz)  or  scripted task (crisp/peg_task.py)
        |  /target_pose  (50 Hz)
        v
   safety_gate  ----- /target_pose_safe (100 Hz) ----->  CRISP Cartesian impedance controller (900 N/m, 30 Nm/rad)
                                                              | joint torques, 1 kHz
                                                              v
                                        MuJoCo physics (model v9f: identified arm + fin-ray gripper
                                        + our table area, parts)           [headless, in Docker]
              |  /franka/joint_states, /franka_gripper/joint_states, /tf (object/<part>)
              v
   bridge (crisp/bridge.py)  -- /mj/body_tf, 30 Hz -->  Isaac Sim window (isaac/live_view.py)
                                                         lab room + robot + parts + 2 cameras, no physics
```

There are **three places** on the machine, and it matters which is which:

| Folder | What it is | Status |
|---|---|---|
| `~/Desktop/mujoco-isaac-integeration` | **the current project** (note the spelling you chose) | in use |
| `~/Desktop/Isaac_Lab` | the first project: the lab built in Isaac Sim with **Isaac doing the physics**, ROS action graphs, photo-based room | works, not the main path |
| `~/Desktop/mujoco-isaac-recording-archive` | a runnable copy of the project **with** the recording and rendering system, before it was taken out | kept for the VLA stack |

Since 6 December there are also `~/Desktop/VLA_stack` and `~/Desktop/mujoco-isaac-integerated-VSI` (a copy of the
project plus a `vsi-fr3-rosapp` folder). They are not described here beyond section 18.

---

## 2. What we did, in order, and why

### Phase 1: the lab in Isaac Sim (project `Isaac_Lab`)

| Step | Why |
|---|---|
| Built the lab from your URDF and 19 photos: table 90 cm high, 160 x 100 cm, base 25 cm from the right edge and 13 cm from the front edge | A digital twin starts with the right geometry. Your tape measurements are exact; everything else comes from the photos |
| Recovered the camera pose of one wide photo (reprojection error 2.8 px) and cut wall, floor and wood textures from the photos | The simulated pictures should look like the lab, not a generic room |
| Made every dimension come from one file (`config/lab_config.yaml`), tagged `[given]`, `[photo]` or `[assumed]` | So you can see which numbers to remeasure, and rebuild with one command |
| Accepted NVIDIA's EULA once and set `OMNI_KIT_ACCEPT_EULA=YES` in the run scripts | Isaac Sim waits for a keypress otherwise, which hangs headless runs |
| Added ROS 2 action graphs (joint states in and out, clock) following the SPARC Lab tutorial | So ROS tools (MoveIt, your own nodes) can drive the arm in Isaac |
| Added the wrist camera as a ROS sensor (colour, depth, point cloud, camera info) and used NVIDIA's D405 mesh for the look | The VLA will see through that camera; it must publish like the real one |
| Fitted the camera pose to your reference picture, made finger brackets and camera holder white with minimal URDF changes | Matches your hardware's look; you asked for minimal changes to your URDF |
| Wrote the digital-twin checklist and capture tools (`real_tools/`) | The route to *measured* agreement: capture real data, apply it, score the difference |

This project simulates physics inside Isaac (arm drive gains 3000/100, 120 Hz). It remains useful as the photographic
room and the ROS camera graph, but its physics is not the identified model.

### Phase 2: MuJoCo + CRISP as the physics (project `mujoco-isaac-integeration`)

| Step | Why |
|---|---|
| Reviewed your MuJoCo-to-Isaac design document and PDF, then agreed the split: **MuJoCo is physics, Isaac is renderer** | Your teammate's model is identified on the real arm; Isaac's drive model is not |
| Built a new project, separate from the first, so the working action graphs were never overwritten | You asked for it |
| First wrote my own fin-ray gripper into MuJoCo, then dropped it for your teammate's `v9f` model | `v9f` is calibrated; mine was a stand-in (and had a 21.5 mm geometry bug that a grasp test caught) |
| Integrated your teammate's CRISP stack through its own launcher (`./fr3`), pinned at commit `d281737` | Same controller, safety gate and gripper actions as the real robot; no private re-implementation |
| Cleaned the repository, added tests of the model and the physics | So the base can be trusted before more is built on it |

### Phase 3: the task and the scene

| Step | Why |
|---|---|
| Peg-in-hole task: red peg, blue block with a through hole (assumed sizes) | A precise contact task exercises the gripper, controller and camera |
| Added the 62 x 62 cm side table in front of the arm table, touching it and centred on the base; moved the task onto it | Your real task area. Both simulators now draw and collide with the **same boxes**, generated from one config |
| Replicated the arm-table area in MuJoCo (frame, shelf, legs, monitor, e-stop, PC) from the same code that draws it in Isaac | Physics and picture cannot disagree about where things are |
| Put loose spare pegs on the table, standing or lying, and randomised positions and orientations by seed | Parts "at different locations and orientations", repeatable per seed |
| Moved the emergency stop and the cables behind the robot, out of the environment camera's view; the stop and cables remain in the scene | So the VLA does not learn to rely on them (keep the real stop within reach!) |

### Phase 4: working modes and tools

| Step | Why |
|---|---|
| A live Isaac window that follows MuJoCo | To watch what the twin does |
| Manual control: drag the hand in RViz (or in a MuJoCo window) while Isaac replicates | You wanted to drive it by hand |
| Reduced everything to **one mode, two commands**: `scripts/stack.sh` and `scripts/isaac.sh` | You asked to remove redundancy: MuJoCo headless, RViz and Isaac windows |
| Took the recording system out and archived it as a separate, runnable copy | The VLA stack will do the recording |
| Wrote `RUNBOOK.md`, the ROS interface document with `rqt_graph`, the verification and camera documents | Ownership: you can run, change and hand this on |

### Phase 5: making the pictures right

| Problem you reported | What it was | Fix |
|---|---|---|
| Wrist footage jerks when the arm moves | First, the scripted task moved in stop-and-correct steps (18 bursts of motion per run) | Continuous rounded paths with a minimum-jerk speed profile (4-5 bursts) |
| Still jerking in the live window | A new camera transform reached the screen **one frame before** new mesh transforms: the gripper, fixed to the camera, jumped and sometimes the camera landed inside the hand | The window uses its own wrist camera and moves it one frame later (section 10) |
| Greys that should be black | The model calls colour 0.2 "black"; drawn as it is, it renders grey | Drawn as real black; two ceiling tube lamps added as you described |
| Camera lens | You said the lab camera is a D435 | See section 9: lens values were changed, later put back to D405 in the main project |
| Environment camera | You wanted it focused on the work table | Moved closer and lower; the room fell from about 53 % to 15 % of the picture |
| Bolts | One finger's bolts were modelled the other way round | Mirrored through that finger's bracket; black metal; heads show on both fingers |

### Phase 6: verification, then what appeared on 6 December

I verified the system end to end on 5 December (section 15) and listed the design choices I had made without asking
(section 17). On 6 December a **twin service**, a **contract**, a **conformance checker** and a **two-stage
record-and-replay** path were added by another session or person (section 18). I read that code and ran the tests;
I did not run the service.

---

## 3. Where everything lives

```
mujoco-isaac-integeration/
  run.sh                  the one launcher; every command below goes through it
  scripts/                one-line wrappers (stack, isaac, gripper, reset_gate, stop, test, setup, serve, ros_report, rqt_graph)
  config/
    scene.yaml            parts, task, cameras, speeds, pinned ASU commit (the file you edit most)
    lab_config.yaml       room, tables, props, lamps (shared by Isaac and MuJoCo)
    cyclone_lo.xml        DDS config: ROS over the loopback interface only
  crisp/                  runs inside the stack container, or stages it
    stage.py              builds the staged copy of the ASU stack with our scene and layout for a seed
    peg_task.py           the scripted peg-in-hole through CRISP
    peg_viewer.py         the optional MuJoCo window with a draggable target
    bridge.py             MuJoCo state -> /mj/body_tf for the Isaac window
    peg_ros_report.py     snapshot of the ROS graph (used by scripts/ros_report.sh)
    replay_poses.py       (6 Dec) recorded states -> body poses, no physics
  mj/                     MuJoCo model assembly
    world.py              ASU model + table area + parts + camera + keyframe
    lab_geometry.py       the table area as MuJoCo boxes, from the Isaac drawing code
    parts.py              where the parts start (nominal for seed 0, random otherwise)
    export_model.py       writes what Isaac needs to draw the bodies
    control.py            small joint controller, used only by tests
  isaac/
    live_view.py          the Isaac window (follows MuJoCo, two viewports, camera lag fix)
    render_stage.py       builds the Isaac stage: lab + robot meshes + cameras + lights; the Mirror class
    replay_render.py      (6 Dec) headless offline renderer for recorded states
    lab/                  lab_environment.py, layout.py, usd_helpers.py (copied from Isaac_Lab, no pxr needed for layout)
  twin/  contract/        (6 Dec) the twin service, recorder, conformance checker and the contract file
  tests/                  model, physics, contract, episode-format tests (66 passing on 6 Dec)
  docs/                   documents and figures
  build/  output/  usd/   fetched or generated; not meant for git
```

`build/asu` is a clone of your teammate's ASU-FR3 repository at the pinned commit; `build/stack` is a staged copy with
our scene added; `build/stack/data` is the folder the stack's container can write to.

**The machine** (measured): AWS g5.2xlarge (8 vCPUs, NVIDIA A10G, 30 GB, region us-west-2), Ubuntu 22.04 with host
ROS 2 Humble; the stack runs in the Docker image `asu-fr3:0.1.0-dev` (MuJoCo 3.2.6, ROS 2 Jazzy, CRISP); Isaac Sim 6.2.0
is pip-installed in `~/isaacsim`. The GPU driver is 580.196.07; it was auto-updated once, which needs a reboot to
match (see section 20).

**Frames.** MuJoCo/base frame: origin on the table top under the robot base axis, x forward (into the room),
y left, z up. Isaac world = that frame raised by 0.90 m (`isaac_offset`). Isaac_Lab's world origin is on the floor.

---

## 4. How the main system works, step by step

1. **Staging** (`crisp/stage.py`). Copies the pinned ASU repository to `build/stack` and writes two model files into
   it: the `v9f` robot model plus our table area, parts and a camera, and a scene file. It also writes
   `peg_scene.json`, the layout for the chosen seed. The scene name contains `v9f`, so the ASU launcher selects the
   fin-ray URDF and tool point `(-0.00135, 0, 0.12012)` by itself. A test checks that every robot body, joint and geom
   value equals the original, i.e. we only *add* to the ASU model.
2. **The stack** (`./fr3 up mujoco --rviz`, wrapped by `run.sh`). One Docker container runs MuJoCo as a ros2_control
   hardware plugin (1 ms steps, paced to wall time), the CRISP controllers, the safety gate, the Franka gripper
   action server and RViz. Real-time pacing means a run cannot be sped up and is not bit-for-bit repeatable.
3. **The commander** is whichever script holds `/target_pose`: ASU's RViz marker script (`09_rviz_goal.py`), our
   scripted task (`peg_task.py`), or our MuJoCo-window script (`peg_viewer.py`). **Only one at a time**: two publishers
   on the target topic trip the safety gate.
4. **The bridge** (`crisp/bridge.py`, own container `peg-lab-bridge`) listens to joint states, finger states and part
   poses, computes every body's pose with the same MuJoCo model, and publishes `/mj/body_tf` at 30 Hz, stamped with
   the joint state it came from. It re-reads the staged layout when a new seed is staged, so Isaac can stay open
   across restarts.
5. **The Isaac window** (`isaac/live_view.py`) applies the newest `/mj/body_tf` to a pose-only copy of the robot meshes
   inside the lab stage and draws two viewports: the environment camera (main) and the wrist camera.

**Time.** All stamps are wall-clock; there is no `/clock`. Control topics arrive about 1-2 ms old (measured). The
Isaac window redraws about 10-18 times a second (more when nothing else loads the CPU).

---

## 5. The scene

### Lab geometry (from `config/lab_config.yaml`; `[given]` = your numbers)

| Item | Value |
|---|---|
| Arm table | 160 x 100 cm (y x x), top at 0.90 m `[given]`; base casting 25 cm from the right edge and 13 cm from the front edge `[given]` |
| Side table | outer top 62 x 62 cm, white area 60 x 60, height 90 cm, legs 4.5 cm square, outer leg span 60 cm, lower rails start 10 cm above the floor, 7 cm tall x 2 cm thick `[given]`; top 2.5 cm and aprons from photos |
| Position | touching the arm table (gap 0), centred on the arm base; spans x 0.2001 to 0.8201 m, y -0.31 to +0.31 m |
| Room | walls, tiles, window with blue film, door, chairs, cabinet, PC, monitor, shelf contents: photos or assumed |
| Ceiling | not drawn (so cameras can look in); two long tube lamps (1.20 x 0.12 m, assumed) at y = -1.143 and +0.453, equally spaced across the room width |
| Switch and cables | the emergency stop is at x -0.52, y -0.78 on the arm table; the cables run straight back behind the base. Both are outside the environment camera's image (checked with segmentation: 0 pixels) |

Table surfaces use the same boxes in both simulators; cables are drawn only (no collision).

### Parts (all `[assumed]` until you measure the real ones)

| Part | Value |
|---|---|
| Red peg | radius 12.5 mm, length 80 mm, 50 g, friction 0.4 |
| Blue block | 80 x 80 x 40 mm, fixed to the table; hole radius 13.5 mm (1.0 mm clearance), 1.5 mm chamfer; 48 convex wedges form the hole; friction 0.3 |
| Spare pegs | one green (lying), one yellow (standing) in the nominal layout; same size, mass, friction as the peg |
| Table friction | 0.6 for all fixed surfaces |
| Where | part centres inside x 0.36-0.62, y -0.22 to 0.22 m, at least 0.13 m apart; seed 0 is the nominal layout, any other seed gives its own repeatable random layout (positions, block yaw, spare orientations, 60 % lying, grasp yaw +/- 25 deg) |

Why contact workarounds exist: MuJoCo gives a cylinder standing on a box one contact point, so a standing peg wobbled.
Eight small spheres flush with the end face carry it; the spare pegs also carry rings of spheres along the barrel so
that lying pegs do not roll.

### Looks (Isaac only; physics is untouched)

Black robot bands, fingers and bolts (the model's 0.2 grey becomes real black), white hand shell and camera holder,
black-metal bolts with heads towards the camera on both fingers, lab textures from your photos, wood tinted to match
daylight. All chosen by eye.

---

## 6. The robot and the controller

| Item | Value | Source |
|---|---|---|
| Robot model | `v9f`: arm identified on the real FR3 (the `v8f` parameters) plus the custom fin-ray gripper | your teammate (ASU-FR3) |
| Controller | CRISP `cartesian_impedance_controller`, 900 N/m and 30 Nm/rad; inactive: `joint_impedance_controller`, `gravity_compensation` | ASU-FR3 / CRISP |
| Controller file | the simulated and real controller files differ only in `enable_overrun` | read |
| Safety gate | the only publisher of `/target_pose_safe`; clamps to a workspace (radius 0.24-0.778 m, azimuth +/- 75 deg, z 0.035-0.71 m), limits speed, **trips at 15 N external force** or near joint limits, then holds the arm | ASU-FR3 |
| Tool point (TCP) | (-0.00135, 0, 0.12012) in the hand frame | ASU-FR3 |
| Gripper | Franka Hand actions `/franka_gripper/grasp` and `/move`; the opening is the sum of both finger joints | ASU-FR3 |
| Torque delay | 2 physics steps (2 ms) | model |

A trip is normal when the hand pushes on something. The arm holds; clear it with `scripts/reset_gate.sh` after
moving the target away.

---

## 7. The scripted task (`crisp/peg_task.py`)

**It uses the true peg and block poses** from the simulator and corrects its target from them, like an operator
who sees the parts. It is a demonstrator, not a policy.

Sequence (about 40 s): open the hand, one continuous sweep over the peg and down to the grasp pose, grasp
(`/franka_gripper/grasp`, 25 mm, 20 N), lift, carry over any spare part and come down over the hole in one rounded
path, align, one steady insertion at 8 mm/s that pauses if the peg catches, release, retract.

| Setting | Value |
|---|---|
| Grasp height | TCP 6.5 cm above the peg's bottom |
| Speeds | 0.08 m/s, 0.4 rad/s; corrections at most 8 mm/s |
| Corner rounding | 3.5 cm |
| Hand yaw | 0 deg (facing forward over the side table), +/- 25 deg by seed |
| **Success** | peg at least 20 mm into the hole, tilt at most 3 deg, bottom within hole clearance + 1.5 mm (2.5 mm) of centre |

Why continuous motion: the first version moved in stop-and-correct steps; the hand (and the wrist camera) visibly
jerked. The new motion starts and ends at rest and corrects while moving. Measured on seed 1: motion bursts 18 -> 4,
peak acceleration 0.29 -> 0.13 m/s^2, frames at rest 50 % -> 22 %.

---

## 8. Manual control

| Way | How |
|---|---|
| RViz marker (default) | drag the arrows (one axis), the square (horizontal plane) or the ring (turn the hand) around the green ball; right-click for tilt rings. This is ASU's `09_rviz_goal.py` |
| MuJoCo window | `scripts/stack.sh --mujoco-window`: `Ctrl` + right-drag moves the green target, `Ctrl` + left-drag turns it, `,` grasps, `.` opens |
| Gripper from a terminal | `scripts/gripper.sh open`, `grasp`, `status`, `move 0.04` |

The hand follows at limited speed and stays inside the workspace whatever you drag. **Picking up the red peg**:
open, bring the hand straight down so the peg is between the fingers with the grasp point about 6.5 cm above the
table, `grasp`. Grasping and lifting were checked through the marker; **inserting by hand has not succeeded** (two
attempts by a script standing in for you: one gate trip, one peg caught on the rim).

`stack.sh` uses ASU's `--rviz` start, which lets local programs draw on your screen (`xhost +local:`). It switches
that off again when it exits, if it was off before.

---

## 9. The cameras

| | Wrist camera | Environment camera |
|---|---|---|
| Image | 848 x 480 | 640 x 480 |
| Intrinsics (main project, now) | fx = fy = 446.8, centre (424, 240): **D405 datasheet, 87 deg** | fx = 615 (about 55 x 43 deg): assumed D435 colour |
| Pose | fixed in the hand frame: (0.0434, -0.0083, 0.0599) m, quaternion (-0.2415, -0.2111, 0.6864, 0.6527), fitted by eye to your reference picture | fixed in the base frame: (0.99, 0, 0.52) m, 42.7 deg below horizontal, quaternion (0.64763, 0.64763, -0.28387, -0.28387) |
| Where to change | `config/scene.yaml`, `camera:` | `config/scene.yaml`, `environment_camera:` |

**The lens history, so you are not surprised.** On 5 December you told me the lab camera is a D435, and I changed the
wrist lens to the D435 colour values (69.4 x 42.5 deg, fx = fy = 612.3 at 848 x 480) and kept the D405 mesh. On
6 December the main project's configuration shows the D405 values again ("as in the archived copy"); I did not make
that change. `Isaac_Lab` still has the D435 lens (`cameras.wrist_d405.horizontal_fov_deg: 69.4`). Decide which is
right and make both agree; a photo from the real camera on the arm would settle the pose too.

**Why the environment camera is where it is.** SmolVLA was pretrained on 481 community datasets with the SO-100 arm,
cameras ordered top, wrist, side; the paper gives no camera positions. We copied the layout of the authors' own top
view (camera facing the robot, work in the middle), then moved the camera closer and lower so the picture is mostly
the work table: the room share of the first frame fell from about 53 % to 15 % and the new table rose from about 23 %
to 61 %. All parts and the grasp point are inside the image for 300 random layouts; the peg is visible in 100 % of
sampled frames and the hole in 71 % (the rest is hidden by the hand or peg). Send the environment view as `camera1`
and the wrist view as `camera2`. `smolvla_base` expects 6-value state and action vectors (SO-100); the FR3 needs
its own.

**At the controller's home pose the hand is above the environment picture.** A ready pose that puts the fingers in
view (joints 0, -0.1521, 0, -2.4724, 0, 2.3288, 0.7853; hand at x 0.46, y 0, z 0.23) was measured on CRISP; it is not
set as a default anywhere. The Cartesian target that reaches it at 900 N/m is (0.4645, 0, 0.2281).

**Depth.** Simulated depth is ideal (no noise, holes or minimum range). A real D435 cannot measure as close as the
fingers; use colour for the wrist view.

---

## 10. Rendering and the Isaac window: how and why

**The Mirror.** The Isaac stage has the lab environment (shared geometry code) plus one flat prim per MuJoCo body,
carrying the meshes MuJoCo itself uses (exported by `mj/export_model.py`). Each snapshot sets those prims' transforms in
a single `Sdf.ChangeBlock`. There is no articulation and no physics prim in the stage (a check asserts this).

**The camera lag, the hardest bug of the project.** In the live window, a new transform of a camera reached the
screen one update *before* new mesh transforms did. The wrist camera is rigid to the hand, so the gripper jumped
about in the wrist view and, in fast motion, the camera ended up inside the hand (black pictures). The pose stream was
clean (30 Hz, no jumps), so the fault was in how Isaac draws. A first fix (two renderer settings) looked right when
pictures were saved to files, but not on screen. What works: the window creates its own wrist camera, **not** a child
of the hand, and moves it one update after the meshes:

```
each loop:  place_wrist(pose shown in the last update)  ->  app.update()  ->  remember the pose now on the meshes
```

Measured with the real window code and a replayed fast motion, reading the screen: gripper displaced in 161 of 321
moving pictures before, 0 of 308 after. You confirmed it on a marker session. The two renderer settings stay in
`isaac/live_view.py` (`hydraEngine.waitIdle`, `checkForHydraRenderComplete`).

**Frame rate.** About 10-18 updates a second. The CPU was heavily loaded in manual sessions (load 15-27 on 8
vCPUs) because RViz inside the container draws with software OpenGL; shrinking or minimising RViz helps. Isaac's default
renderer, "RTX Real-Time 2.0", is already real-time path tracing; the offline path tracer (about 3 s per frame) was
tested and exists as a quality option in the renderer.

**Offline rendering for training data.** Recording and rendering are separate on purpose: record states only, render
afterwards, one picture per recorded row, with exact stamps. In the archived system rendering used synchronous
`orchestrator.step` captures; wrist-depth agreement with MuJoCo's own camera was 0.21 mm median. Image
randomisation (lights, surface colour and roughness, exposure, white balance, gamma, noise; camera pose and lens
never change) lives in the archive.

**Isaac_Lab was checked for the same lag** with a hard arm swing over ROS: no lag in its window or its ROS images; only
the fingers flexed (up to 0.7 mm).

---

## 11. The ROS interface in short

ROS domain **89**, CycloneDDS over loopback (`config/cyclone_lo.xml`), distro Jazzy inside the containers.
Full tables with publishers, subscribers, QoS and `rqt_graph` pictures: [ROS_INTERFACES.md](ROS_INTERFACES.md).

| Topic | Meaning | Rate (measured) |
|---|---|---|
| `/target_pose` | the hand target from whichever script commands. **This is the action a recorder should log** | 50 Hz |
| `/target_pose_safe` | the target after the safety gate; the only one the controller reads (differed by up to 6 mm in one run) | 100 Hz |
| `/franka/joint_states` | arm joint position, velocity, effort | 700-1000 Hz, ~2 ms old |
| `/franka_gripper/joint_states` | finger positions (opening = their sum) | 100 Hz |
| `/current_pose` | measured hand pose | 250 Hz |
| `/tf` | robot links; loose parts as `object/<name>` | ~120 Hz |
| `/safety_gate/status` | JSON: PASS / HOLD / TRIPPED, reason, counters | 10 Hz |
| `/mj/body_tf` | every MuJoCo body, for the Isaac window (only while it runs) | 30 Hz |
| `/lab_goal/update`, `/lab_goal/feedback` | the RViz marker and your drag (only while the marker script runs) | - |

Actions: `/franka_gripper/grasp` and `/move`, `/safety_gate/follow_joint_trajectory`. Service you will use:
`/safety_gate/reset` (`std_srvs/srv/Trigger`). The twin adds `/twin/*` (section 18).

`Isaac_Lab` has its own ROS graph on Humble (`/isaac_joint_commands`, `/isaac_joint_states`, `/clock`,
`/camera/camera/color/image_rect_raw` and siblings, `/tf_static`); `rqt_graph` hides its publishers because
OmniGraph node names start with an underscore, so its picture is drawn separately in the ROS document.

---

## 12. Every command

Run from `~/Desktop/mujoco-isaac-integeration` unless stated.

### 12.1 Everyday (two terminals)

| Command | What it does |
|---|---|
| `scripts/setup.sh` | once per machine: clone ASU-FR3 at the pinned commit, stage it, export the controllers' URDF |
| `scripts/stack.sh` | MuJoCo headless + CRISP + RViz, seed 0; drag the hand |
| `scripts/stack.sh 3` | the same with random layout 3 |
| `scripts/stack.sh 3 --task` | run the scripted peg-in-hole first, then hand you the marker |
| `scripts/stack.sh --mujoco-window` | MuJoCo window with a draggable target instead of the RViz marker |
| `scripts/isaac.sh` | the Isaac Sim window; main view = environment camera, wrist view beside it |
| `scripts/isaac.sh --no-wrist` | one view only (faster) |
| `scripts/isaac.sh --view overview` | main view from the room (also `closeup`) |
| `scripts/gripper.sh open` / `grasp` / `status` / `move 0.04` | the hand of the running stack |
| `scripts/reset_gate.sh` | print the safety gate's state, then clear a trip |
| `scripts/stop.sh` | stop the Isaac window, the bridge and the stack |
| `scripts/test.sh` | offline tests (about 20 s) |
| `scripts/rqt_graph.sh` | open `rqt_graph` on the running stack (not tried) |
| `scripts/ros_report.sh` | save `rqt_graph` pictures, topics, node info and rates to `output/ros_report/` |

Either window may start first. To change the layout, `Ctrl-C` the stack terminal and start it with another seed;
Isaac stays open. `Ctrl-C` in the stack terminal stops the stack; closing the Isaac window stops Isaac.

### 12.2 The launcher `run.sh`

| Command | What it does |
|---|---|
| `./run.sh setup` | as `scripts/setup.sh` |
| `./run.sh stack [seed] [--task] [--mujoco-window]` | as above |
| `./run.sh isaac [--no-wrist] [--view overview\|closeup\|environment]` | as above |
| `./run.sh up [seed]` | headless stack only (no RViz); used by the twin agent |
| `./run.sh down` | stop the stack |
| `./run.sh test [pytest args]` | run the tests in the container |
| `./run.sh fr3 <args>` | any ASU `./fr3` command on the staged stack (12.3) |
| `./run.sh serve [seed]` | the twin as a service (section 18) |
| `./run.sh smoke`, `./run.sh conform [seconds]` | live checks of the twin interface (section 18) |
| `./run.sh record-states OUT.npz SECONDS` | reference state recorder (section 18) |
| `./run.sh replay EPISODE.npz [OUTDIR] [--max-frames N] [--quality path]` | states to pictures (section 18) |

### 12.3 ASU-FR3 commands through `run.sh fr3`

| Command | What it does |
|---|---|
| `./run.sh fr3 ctl mujoco` | list the controllers (which are active) |
| `./run.sh fr3 gate mujoco status` / `reset` | safety gate state / clear a trip |
| `./run.sh fr3 gripper mujoco open\|close\|status\|move W` | the hand (`close` needs `--open-above 0.04` at 6 cm, as `scripts/gripper.sh grasp` does) |
| `./run.sh fr3 ros2 topic list -t` | `ros2` command inside the stack container |
| `./run.sh fr3 ros2 topic echo --once --field pose.position /current_pose` | read the hand position |
| `./run.sh fr3 run mujoco 09_rviz_goal.py` | the RViz marker script by hand |
| `./run.sh fr3 run mujoco peg_task.py` | the scripted task by hand |
| `./run.sh fr3 logs mujoco`, `shell mujoco`, `monitor mujoco` | follow the log; open a shell inside; live dashboard |
| `./run.sh fr3 setk mujoco KPOS KROT` | change the Cartesian stiffness live |

(ASU's launcher has many more: VR teleoperation, recording of controller introspection, and so on; its guide is
`build/asu/docs/GUIDE.md`. VR was skipped on purpose here.)

### 12.4 Useful checks

```bash
docker ps --format '{{.Names}} {{.Status}}'      # peg-lab-mujoco-stack-1, peg-lab-bridge (and peg-lab-twin when serving)
nvidia-smi                                         # GPU alive? "driver/library mismatch" means: reboot
cat /proc/loadavg                                  # above ~8 on this 8-vCPU machine means everything stutters
tail -f output/stack_seed_0.log                    # the stack's log
tail output/isaac_window.log output/bridge.log     # the Isaac window and the bridge
cat output/manual_control.log                      # the RViz marker / MuJoCo-window script
```

### 12.5 Isaac_Lab (first project), from `~/Desktop/Isaac_Lab`

| Command | What it does |
|---|---|
| `./run.sh open` | open the lab in the Isaac Sim GUI (press Play to simulate) |
| `./run.sh sim` / `sim --demo` / `sim --headless` | simulate with the arm at the home pose; `--demo` sweeps a joint and the gripper |
| `./run.sh build` / `build --reimport` | regenerate the USD after editing `config/lab_config.yaml`; `--reimport` re-converts the URDF (needed after mesh changes) |
| `./run.sh validate` | headless checks: dimensions, tracking, gripper (21 checks) |
| `./run.sh render` | save all camera views to `docs/renders/` |
| `./run.sh textures` | re-cut textures from `Lab_Photos` |
| `./run.sh apply-camera CAPTURE` / `compare CAPTURE` | load real camera intrinsics / render sim beside real images |

I ran the lab tests on `ROS_DOMAIN_ID=78` (for example `ROS_DOMAIN_ID=78 ./run.sh validate`) so they never meet the
main project's ROS domain 89.

### 12.6 Git

The main project is a git repository **with nothing committed**; the machine has no git name and email set, so a
commit fails until you do. To commit:

```bash
git config user.name "Your Name" && git config user.email "you@example.com"   # your own values
git add -A -- . ':!.vscode' && git commit -m "message"
```

Add a licence and names before sharing (section 19).

---

## 13. Configuration reference

### `config/scene.yaml` (main project)

| Section | Keys | Meaning |
|---|---|---|
| `physics` | `asu_repo`, `asu_commit`, `model`, `scene`, `timestep` | which ASU commit and model files; 1 ms steps |
| `isaac_offset` | `[0,0,0.90]` | Isaac world = MuJoCo frame + this (table height) |
| `appearance` | `model_grey`, `black`, `screw_metal`, `flip_screws`, `recolor` | looks only |
| `camera` | `width,height,fx,fy,cx,cy,optical_xyz,optical_quat_xyzw` | the wrist camera |
| `environment_camera` | `eye,target,width,height,fx` | the fixed camera (MuJoCo frame) |
| `static` | `table_friction` | friction of all fixed surfaces |
| `peg`, `block` | sizes, mass, friction, nominal xy, colours, hole radius, chamfer, wedge count | the parts |
| `parts` | `area`, `min_gap`, `spares` | where parts may be placed; the loose spares |
| `task` | grasp height, insert depth, grip force, open width, grasp-yaw spread, success limits | the task |
| `crisp` | hand yaw, speeds, servo rate and limit, corner rounding, insert speed, align tolerance | the scripted motion |
| `harness` | gains and home pose | the test-only joint controller |

### `config/lab_config.yaml` (shared)

`table` (arm table), `side_table` (with `enabled`), `robot` (clearances, base extents, home pose, drive gains),
`room` (walls, window, door, steps), `props` (`monitor`, `estop`, `cables`, `pc_tower`, `control_box`, `keyboard`,
`mice`, ... each with `enabled`), `cameras` (Isaac_Lab only: wrist, photo_match, overview, front, top, environment),
`lighting` (`ceiling_lights`, `dome_intensity`), `physics`, `ros2`. Edit, then rebuild Isaac_Lab with `./run.sh build`;
the main project reads its copy on every start.

---

## 14. The tests (`scripts/test.sh`, 66 passing on 6 December)

| File | What it checks |
|---|---|
| `test_model.py` | kinematics equal the controllers' URDF (25 random poses); our additions leave the ASU robot unchanged; arm parameters equal the identified `v8f`; joint limits, masses, no penetration at start; hole radius; exported visuals cover every moving body; side-table and arm-table dimensions; the environment camera frames the work table (all parts in view for 300 layouts, room under 20 %); parts placed inside the area and spaced; parts rest where put |
| `test_physics.py` | free fall; resting force equals weight; Coulomb friction on a slope; no drift; controller reaches targets; gripper widths; grip pull-out near 40 N; hole accepts 0 and 1.5 mm offset and rejects 4 mm; stays finite under random commands. These use a small joint-PID harness so they are offline and repeatable |
| `test_contract.py`, `test_episode_format.py` | (6 Dec) the twin contract file and the recorded-episode format |

Not covered by tests: the live window, RViz, the scripted task end to end (checked by hand), real-hardware behaviour.

---

## 15. What was verified, with numbers

| Check | Result |
|---|---|
| Scripted peg-in-hole, 16 random layouts (continuous motion: seeds 0-9 after the rewrite) | all succeeded; worst 0.97 mm from centre; no gate trips; spare parts never moved |
| Clean copy of the files: `setup` then `test` | passed (used this machine's Docker image and Isaac install) |
| Isaac depth against MuJoCo's own camera (archived renderer) | worst median 0.21 mm; 97 % of near pixels within 3 mm |
| Physics clock | simulated time / wall time = 1.00004 |
| Recorded peg in the hand frame while carried | median < 0.1 mm, worst 0.66 mm (streams are time-aligned) |
| Controller deadline misses | 0-6 per headless run; 54-112 with Isaac running beside it |
| Live window, camera lag | 0 of 308 moving pictures with the gripper displaced (161 of 321 before) |
| Isaac_Lab, arm swung hard | no camera lag; 21 of 21 lab checks pass |
| Safety gate trip in manual mode | the session stays open; reset and resume verified in RViz mode |
| Stack stop / restart with another seed under an open Isaac window | clean; Isaac followed the new layout |
| 6 Dec: `scripts/test.sh` | 66 passed |

Not verified: insertion by hand; the MuJoCo-window mode since the two-command split; `scripts/rqt_graph.sh`;
installation on a blank machine; any comparison with the real robot or camera; VR (skipped on purpose).

---

## 16. Problems we hit and what they were

| Problem | Cause | Solution |
|---|---|---|
| Isaac hung at start | NVIDIA EULA prompt | you accepted; `OMNI_KIT_ACCEPT_EULA=YES` in the scripts |
| Wrist image upside down | camera frame convention | camera re-oriented to the URDF optical frame |
| ROS camera info ignored the image-centre offset | USD aperture offsets are not in `camera_info` | OpenCV pinhole lens schema |
| ROS camera graph nodes not found | needed full prim paths | graph builder fixed, prints a traceback and `BUILD_FAILED` |
| MoveIt abort | arm drive too soft | drive gains raised to 3000/100 |
| Isaac "succeeds" when a script fails | it exits 0 on script errors | every run checks log markers (`RENDER_OK`, `LIVE_OK`, ...) |
| Joint-limit bug after adding a free body | joint indexing by position | index by name |
| Peg wobbled on the table | MuJoCo single contact for cylinder on box | foot spheres; friction 1.0 -> 0.4 |
| Live image showed the previous pose | too few render subframes | 4 subframes |
| `./fr3 urdf` exported the stock hand | custom-hand environment not set by `urdf` | setup sets `FR3_CUSTOM_HAND` and the TCP explicitly |
| Grey where black was wanted | model colour 0.2 is linear, renders grey | recoloured |
| Footage jerked (twice) | stop-and-go task; then the one-frame camera lag | continuous motion; camera lag fix (section 10) |
| A safety trip closed the whole manual session | the control script exited and the wrapper tore everything down | the session now waits for the reset and restarts control |
| `GPU driver/library mismatch`, Isaac black for minutes | the driver auto-updated; first start recompiles shaders | reboot; wait up to 5 minutes once |
| Isaac window segfault at start, rare | startup crash inside Isaac (seen about twice) | run `scripts/isaac.sh` again; do not start two Isaac instances at the same moment |
| Machine overloaded in manual sessions | RViz software rendering + physics + Isaac on 8 vCPUs | shrink RViz; not fixed fundamentally |
| Bolts showed nuts on one finger | one finger's screws modelled the other way round | mirrored through that finger's bracket |

---

## 17. Choices made without asking you

These matter, so they are listed again here.

**For VLA training**
1. The demonstrator reads the true peg and block poses; a policy will only see images and robot state.
2. The recorded **action** in the archive is the absolute Cartesian target (position + quaternion) plus gripper
   width and force, taken from raw `/target_pose` before the gate.
3. Images are rendered afterwards from states resampled to 30 Hz: ideal pinhole, no blur or delay.
4. Little task variation: one task, one target peg (always upright); positions, block and spare orientations and grasp
   yaw vary by seed.
5. Success definition: depth >= 20 mm, tilt <= 3 deg, within 2.5 mm of centre.
6. No language instruction and no LeRobot export in this project.

**Physics:** the block is fixed; part sizes, masses and friction are invented; the fin-ray fingers do not bend; cables
have no collision; the arm and controllers are your teammate's; physics runs in real time and is not bit-for-bit
repeatable.

**Cameras and looks:** lens values are datasheet values, poses fitted by eye; colours, textures and lamp brightness by eye.

**Setup:** Isaac only draws; ASU-FR3 pinned at `d281737` (newer commits not pulled in); the task is on the side
table with the hand facing forward; the EULA variable is set in `run.sh`; Isaac's default crash reporter is left on
(at one crash its log said it was uploading a dump).

---

## 18. What appeared on 6 December (not written in this conversation)

On 6 December, files dated 18:37-19:16 were added to the main project. I **read** them and ran the offline tests;
I did **not** start the service. They are consistent with a plan to let a VLA stack use the twin through a fixed
interface:

| Piece | What it is |
|---|---|
| `contract/twin_contract.yaml` (v0.2, draft) | the interface a stack may rely on: state topics with types, QoS, rates and maximum ages; the command interfaces; lifecycle services; replay inputs and outputs |
| `scripts/serve.sh` / `./run.sh serve [seed]` | the twin as a service: headless stack plus a node (`twin/twin_node.py`) offering the `/twin/*` interface; a host agent (`twin/agent.py`) restarts the stack |
| `/twin/reset` (`rcl_interfaces/srv/SetParameters`, parameter `seed`) | restart the stack with a new layout; returns at once; about 15 s |
| `/twin/status` (JSON, 2 Hz) | `READY / RESETTING / TRIPPED / DOWN`, seed, request id, gate state |
| `/twin/episode_result` (`std_srvs/srv/Trigger`) | JSON: success, depth, tilt, radial offset, spare parts moved |
| `/twin/health` (JSON, 1 Hz) | rate and age of each state topic against the contract |
| `./run.sh conform`, `./run.sh smoke` | live checks of the running twin against the contract / of the interface (smoke resets to another seed and back, 3-9 minutes) |
| `twin/twin_client.py` | Python client: `TwinClient().reset(seed)`, `.status()`, `.episode_result()`, `.health()` |
| `twin/episode_format.md` (`twin_episode_v1`) | the recorded-states file: `t`, `q` (N,7), `fingers`, `seed`, optional `part_names` and `parts` |
| `./run.sh record-states OUT.npz SECONDS` | reference recorder (30 Hz, wall stamps) for that format |
| `./run.sh replay EPISODE.npz` | stage 2: recorded states to pictures of both cameras, no physics; about 5 frames/s; writes `d405/*.png`, `d435/*.png`, `index.json` |

The contract notes the rate caveat that matters: state topics are measured headless; with the Isaac window open the
joint states fall to about 700 Hz, and the checker fails below half the contract rate. Note that the replay output
folders are named `d405` and `d435` although the replay's wrist camera uses the main project's configuration
(D405 lens now).

Also on the Desktop since then: `VLA_stack` (a workspace for the VLA side) and `mujoco-isaac-integerated-VSI` (a copy of
this project with a `vsi-fr3-rosapp` folder added). I did not look into them. Two documents were written before this
work and do not mention it: `README.md` and the "Layout" list in `RUNBOOK.md`; and `SYSTEM_VERIFICATION.md` calls
`Isaac_Lab` "retired" while its own README still describes it as a working separate project.

---

## 19. Limits, risks and what is still open

**Not real yet:** nothing is compared with the real robot, camera or parts. Part sizes, masses, friction, lens values
and the wrist pose are assumptions. The simulated depth is ideal.

**Safety:** only the simulation had the emergency stop and cables moved out of the camera's view. In the real lab keep
the real emergency stop connected and within reach.

**Engineering:** the physics is real-time paced; the whole system is heavy for 8 vCPUs; the Isaac window updates
10-18 times a second; one rare Isaac startup crash. Inserting by hand through the marker is not demonstrated.

**Before sharing the project:** commit it (nothing is committed), add a licence and names, agree credit with the
ASU-FR3 author, replace assumed values with measurements, have a teammate follow the README on another machine.

**Credit and licences:** ASU-FR3 (your teammate; Apache-2.0); CRISP controllers and `crisp_py` (TU Munich; MIT); MuJoCo
(Apache-2.0); the FR3 base model (MuJoCo Menagerie / Franka description; Apache-2.0); Isaac Sim (NVIDIA Omniverse
licence); gripper and camera meshes, photos and textures (the lab: confirm). The NVIDIA D405 mesh used for the camera
body in `Isaac_Lab` has no stated licence. This project's code and documents were developed with the AI assistant Claude
Code; follow your institution's rules on disclosing that.

**Open questions for the ASU-FR3 author:** which camera pose matches the real camera (its URDF has the optical frame at
(0.0485, 0, 0.0584), ours at (0.0434, -0.0083, 0.0599)); whether the real fingers have flat pads or the V-groove of
the mesh; whether the table-and-parts scene may be contributed to ASU-FR3.

**Suggested next steps:** (1) measure the real parts and calibrate the real camera, then settle the D405/D435 question;
(2) decide the action and observation format your VLA stack wants, and add a language instruction and a LeRobot
export on the VLA side; (3) make the demonstrator usable for training (drop failures, vary appearance, camera and
tasks); (4) record states headless, render afterwards, as the new two-stage path does.

---

## 20. Troubleshooting

| Symptom | What to do |
|---|---|
| The arm stops following the marker | The safety gate tripped (15 N push or joint limit). Move the target away, `scripts/reset_gate.sh`; the session stays open |
| "the stack did not come up" | `scripts/stop.sh`, then retry; read `output/stack_seed_N.log` |
| Isaac window black, "hydracreate" | first start after a driver update compiles shaders: wait up to 5 minutes |
| "Isaac failed (a startup crash?)" | run `scripts/isaac.sh` again; never launch two Isaac programs at the same moment |
| `nvidia-smi`: driver/library mismatch | the driver was updated: reboot the VM |
| Everything stutters, `loadavg` above 8 | shrink or minimise RViz; close other windows; stop extra stacks |
| Gripper jumps in the wrist view | should not happen now (section 10). If it does, record the window and tell me |
| A second stack seems to start | only one stack at a time: `docker ps`, then `scripts/stop.sh` |
| Pictures look too dark or bright | lighting values are in `config/lab_config.yaml` (`lighting`) |
| Nothing appears in Isaac after a restart | start Isaac with `scripts/isaac.sh`; the bridge reads the new layout automatically |

---

## 21. Glossary

| Term | Meaning |
|---|---|
| **VLA** | vision-language-action model: sees images, reads an instruction, outputs robot actions |
| **CRISP** | the Cartesian impedance controller family (TU Munich) that moves the arm like a spring toward a target |
| **Impedance control** | the arm behaves like a spring of set stiffness toward the target pose (here 900 N/m, 30 Nm/rad); it sags a few millimetres under load |
| **TCP** | tool centre point: the point between the finger pads |
| **Safety gate** | ASU's node between your commands and the controller: clamps, limits speed, trips on force |
| **ASU-FR3** | your teammate's repository: models, launcher `./fr3`, gate, tools |
| **`v9f`** | the MuJoCo model: identified arm + custom fin-ray gripper |
| **Headless** | no window. MuJoCo here runs headless; RViz and Isaac are the windows |
| **Twin** | the simulated copy of the lab cell |
| **Mirror** | the Isaac stage whose body poses are copied from MuJoCo |
| **Seed** | an integer that picks a repeatable random layout of the parts; 0 = nominal |
| **Optical frame** | camera frame with z out of the lens, x image right, y image down (ROS convention) |
| **QoS** | ROS delivery settings (reliable vs best-effort, etc.) |
| **Domain** | ROS network number; the main project uses 89, my Isaac_Lab tests used 78 |
| **rqt_graph** | the ROS tool that draws nodes and topics |
| **Fabric / hydra** | parts of Isaac's renderer; the source of the one-frame camera lag |
| **Path tracing** | a physically based renderer; Isaac's default real-time mode already uses it, offline mode is slower and cleaner |
| **Domain randomisation** | varying lights, colours and noise (and here, part layout) so a policy does not rely on one look |

---

## 22. Reading order

1. This guide, sections 1 and 12.
2. [../RUNBOOK.md](../RUNBOOK.md): run the two commands once.
3. [CAMERAS.md](CAMERAS.md) and [ROS_INTERFACES.md](ROS_INTERFACES.md) before connecting the VLA stack.
4. [SYSTEM_VERIFICATION.md](SYSTEM_VERIFICATION.md) before trusting any number.
5. `config/scene.yaml`, `crisp/peg_task.py` and `isaac/live_view.py`: the three files most worth reading in full.
