# Cameras

## Wrist camera: RealSense D435 lens, D405 body mesh

| | Value |
|---|---|
| Colour image | 848 x 480, fx = fy = 612.3, centre (424, 240), no distortion |
| Field of view | 69.4 x 42.8 deg (D435 colour datasheet: 69.4 x 42.5) |
| Mounting | unchanged: fixed to the hand, at the pose fitted earlier to your reference view |
| Where to change | `config/scene.yaml` (`camera:`); `Isaac_Lab/config/lab_config.yaml` (`cameras.wrist_d405.horizontal_fov_deg`) |

Names in code and topics still say `d405`. These are datasheet values: replace them with your unit's `camera_info`.

![Wrist view before and after](camera_wrist_d435.png)

* The view is about 1.4 times more zoomed. **While the peg is carried over the block, it now hides the hole** in the
  wrist view, which makes the environment camera more important. The mount pose was fitted with the wider lens to a
  drawing-style reference; a photo taken by your real D435 on the arm would settle the true pose.
* A real D435 cannot measure depth this close (minimum about 0.1-0.28 m depending on resolution); the fingers are
  about that near. The simulated depth is ideal. Use colour for the wrist view.

## Environment camera: framing the work table

| | MuJoCo frame (base on the table top) | Isaac world (floor) |
|---|---|---|
| Camera | x 0.99, y 0.00, z 0.52 | z 1.42 |
| Looks at | x 0.48, y 0.00, z 0.05 | z 0.95 |

In words: centred on the robot, 0.17 m beyond the far edge of the new table, 0.52 m above its top, tilted about
43 deg down toward the robot. Image 640 x 480, fx = 615 (a D435 colour stream; assumed value). It is
`/World/Cameras/environment` in both projects and the main view of `scripts/isaac.sh`.

![Environment view](camera_environment.png)

| Share of the first frame | Earlier position (1.38, 0.92) | Now |
|---|---|---|
| New table and what is over it | about 23 % | 61 % |
| Arm table and robot | about 24 % | 24 % |
| Rest of the room | about 53 % | 15 % |

(The earlier shares are computed from the table planes only; the new ones from the rendered depth.)

Over one scripted run (seed 0) the peg was visible in 100 % of sampled frames and the hole top in 71 %. All parts,
and the grasp point at working height, are inside the image in 300 random layouts.

**At the controller stack's home pose the hand is above this picture.** To have the gripper in view from the first
frame, start episodes from this ready pose (measured on the CRISP stack; MuJoCo frame, base on the table top):

| | Value |
|---|---|
| Joints q1..q7 (rad) | 0.0, -0.1521, 0.0, -2.4724, 0.0, 2.3288, 0.7853 |
| Hand (TCP) position | x 0.460, y 0.000, z 0.230 m |
| Hand orientation (quaternion x y z w) | 1, 0, 0, 0 (pointing straight down) |
| Cartesian target that reaches it at 900 N/m | x 0.4645, y 0.000, z 0.2281 (the arm sags a few mm) |
| Gripper | open, 0.06 m |

![Both cameras at the ready pose](camera_ready_pose.png)

At this pose the fingers are fully inside the environment image and, over 150 random layouts, the arm hides neither
the peg's top nor the hole. The wrist view mostly shows bare table and the robot side there: the parts come into it
as the hand goes down to them. The pose is not set as a default anywhere in this project.

The emergency switch is on the arm table behind the robot (x -0.52, y -0.78) and the table cables run straight back
behind the base. Both are in the simulated scenes but **outside the environment image**: Isaac's instance
segmentation of that camera counts 0 pixels of either. Do the same in the real lab, with the real emergency stop still
connected and within reach.

**What is still in view** and should stay as it is in the real lab, or be varied in training data: the robot base on
the arm table's front strip, a narrow band of floor, wall and the space under the arm table at the sides.

Other positions compared (same lens):

| Position (x, z; y if off centre) | New table | Room | Hole seen |
|---|---|---|---|
| 0.89, 0.55 (steeper; robot almost out) | 74 % | 11 % | 70 % |
| **0.99, 0.52 (chosen)** | 61 % | 15 % | 71 % |
| 0.98, 0.64 | 57 % | 22 % | 71 % |
| 0.93, 0.62, y -0.36 (diagonal) | 50 % | 31 % | 72 % |

![Closer positions](camera_environment_options.png)

## D435 poses relative to the Franka base

Base frame = `fr3_link0`: origin at the base on the table top, x forward, y left, z up. Poses are of the **optical
frame** (ROS convention: z out of the lens, x image right, y image down), metres and quaternion x y z w.

| Camera | x | y | z | quaternion x y z w |
|---|---|---|---|---|
| **Environment (fixed)** | 0.990 | 0.000 | 0.520 | 0.64763, 0.64763, -0.28387, -0.28387 |
| Wrist, arm at the ready pose | 0.5038 | 0.0083 | 0.2909 | -0.65359, 0.68738, 0.20833, -0.23860 |
| Wrist, arm at the home pose | 0.3503 | 0.0083 | 0.5304 | -0.65269, 0.68636, 0.21111, -0.24152 |

The wrist camera moves with the arm; its fixed pose is **in the hand frame** (`fr3_hand`):
position (0.0434, -0.0083, 0.0599), quaternion (-0.241508, -0.211119, 0.686394, 0.652661).

The environment camera looks 42.7 deg below horizontal, back toward the base. To publish it as a static transform:

```bash
ros2 run tf2_ros static_transform_publisher --x 0.99 --y 0 --z 0.52 --qx 0.64763 --qy 0.64763 --qz -0.28387 --qw -0.28387 --frame-id fr3_link0 --child-frame-id env_camera_color_optical_frame
```

On a real mount, position the **colour lens**, not the middle of the camera body (D435 body: about 90 x 25 x 25 mm).
These are simulated poses; confirm the real ones by calibration.

## What SmolVLA was pretrained on

* 481 community datasets, about 22.9k episodes, recorded with the SO-100 arm
  ([paper](https://arxiv.org/html/2506.01844v1)).
* Camera views were mapped by hand to a fixed order, prioritising **top, wrist, side**
  ([paper](https://arxiv.org/html/2506.01844v1), section 3.2). Training images are resized to 512 x 512.
* `smolvla_base` expects `observation.images.camera1/2/3`
  ([config](https://huggingface.co/lerobot/smolvla_base/raw/main/config.json)); the
  [documentation](https://huggingface.co/docs/lerobot/en/smolvla) maps `top -> camera1` and `wrist -> camera2`.
* **No camera positions, distances or angles are published.** The only visual reference used here is Figure 4 of the
  paper: the authors' SO-100 "top" camera looks down past the workspace at the robot. The community data is certainly
  more varied than that. Our position keeps its layout (camera facing the robot, work in the middle), closer to the work table and tilted
  lower so the large Franka hand hides less.

For your VLA stack: send the environment camera as `camera1` and the wrist camera as `camera2`. `smolvla_base` also
declares a 6-value state and action (SO-100 joints); the FR3 has 7 joints and a gripper, so expect to set your own
state and action features when fine-tuning.

## Not done

* No camera publishes a ROS topic in the physics project (recording belongs to your VLA stack). `Isaac_Lab` publishes
  the wrist camera with the D435 values; it does not publish the environment camera.
* The archived recording copy (`~/Desktop/mujoco-isaac-recording-archive`) still has the D405 lens and no environment
  camera.
