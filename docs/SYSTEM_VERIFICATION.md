# System verification and design choices

State on 5 December 2026. Nothing here has been compared with the real robot or camera.
Nodes, topics and `rqt_graph` pictures are in [ROS_INTERFACES.md](ROS_INTERFACES.md).

## Verdict

One mode: MuJoCo headless with RViz and Isaac windows, started by `scripts/stack.sh` and `scripts/isaac.sh`. The
scripted task and manual control work in it. Recording is two-stage: the VLA stack records states, this project renders them (`./run.sh replay`).
The old recording copy was deleted on 6 Dec 2026.

## Verified on the current two-command setup (5 December)

| Check | Result |
|---|---|
| `scripts/test.sh` | 59 passed (after the camera change) |
| Isaac started first, then `stack.sh 3 --task` | task succeeded, 0.67 mm off centre, spares not moved; RViz marker active afterwards |
| Safety gate trip, then `reset_gate.sh` | session stays open; control resumes |
| Stack stopped and restarted with seed 5, Isaac left open | Isaac showed the new layout |
| `scripts/stop.sh` | no processes, containers or windows left; Isaac's poses equalled MuJoCo's |
| Archived recording copy | setup, one recorded episode and a 20-frame render passed |

## Verified earlier (before recording was archived)

| Check | Result |
|---|---|
| Continuous motion, headless, seeds 0-9 | 10 of 10 succeeded; no trips |
| Isaac depth against MuJoCo's own camera | worst median 0.21 mm |
| Physics clock | sim time / wall time 1.00004 |
| Controller timing | 0-6 overrun warnings per headless run; 54-112 with Isaac running beside it |
| Manual mode, a program standing in at the RViz marker | grasp, lift and align worked; **insertion failed twice** |

![Hand speed before and after the motion rewrite](motion_before_after.png)

Not verified: insertion by hand, the MuJoCo window since the two-command split, `scripts/rqt_graph.sh`, installation on
a blank machine, VR (skipped on purpose).

## Findings

**Wrist camera.** The camera is fixed to the hand with no physics of its own, (0.000 mm change
in the hand under 5.2 rad/s random jumps). Jerky footage came from the earlier stop-and-correct script. In rendered
images (made with the archived renderer) the white finger carriages shift by up to 3 px; this follows the measured finger opening (about 0.4 mm of
gripper flex while carrying), under 0.8 px once removed.

**Jerking in the live window (5 December, evening).** In the window, a new wrist-camera transform reaches the screen one
update before new mesh transforms do. While the arm moved, the gripper, rigid to that camera, jumped about, and in fast
motion the camera ended up inside the hand. The pose stream itself was clean (30 Hz, no jumps). A first fix (two renderer
settings, tested by saving pictures to files) did **not** cure it on screen. The fix that does: the live window uses its
own wrist camera and moves it one update after the meshes (`isaac/live_view.py`, `Mirror.free_wrist_camera`). Running
the real window code against a replayed fast motion and reading the screen: gripper displaced in 161 of 321 moving
pictures before, 0 of 308 after. The picture is a few updates old, as before; confirmed by you on a marker session.

**Delay.** Control topics arrive about 1 ms old. AWS does not limit ROS rates; the machine is a g5.2xlarge (8 vCPUs,
A10G). The Isaac window updates about 12 times per second. The 220 ms wrist-image delay measured earlier belonged to
the removed headless camera mirror. Remote desktop lag was not measured.

## Choices made without asking

### Matter for VLA

1. **The demonstrator cheats**: it reads the true peg and block poses and corrects its target from them.
2. **The scripted task runs with Isaac and RViz open**, where the controller misses more timing deadlines than headless.
3. **Little task variation**: one task, one target peg, always upright. Positions, block and spare orientations and
   grasp yaw (+/- 25 deg) vary with the seed.
4. **Success** = at least 20 mm deep, tilt at most 3 deg, at most 2.5 mm off centre.
5. **No recording, camera topic, language instruction or LeRobot export** here: left to your VLA stack. The archived
   copy defines the action as the raw `/target_pose` plus gripper width and force.

### Physics

6. The blue block is **fixed to the table**.
7. Part sizes, masses and friction are **invented** (peg 25 x 80 mm, 50 g, friction 0.4; block friction 0.3, fixed
   surfaces 0.6; hole clearance 1 mm with 1.5 mm chamfer, 48 convex pieces).
8. Contact workarounds: small spheres carry the pegs; spare pegs are 0.1 mm thinner with extra rolling friction.
9. Cables have no collision; they and the emergency switch were moved behind the robot, out of the environment
   image. The fin-ray fingers do not bend.
10. Arm model and controllers are your teammate's (v9f, 900 N/m and 30 Nm/rad). Your VLA stack's measured Franka
    parameters are not in this project.
11. Physics runs in real time, not in lockstep with the controller: runs are not bit-for-bit repeatable.

### Camera and looks

12. Wrist lens: D405 datasheet values (848x480, 87 deg, fx = fy = 446.8), not a per-unit calibration; pose fitted by eye to your
    reference view. Environment camera position is a recommendation: see [CAMERAS.md](CAMERAS.md).
13. Colours, textures, lamp size and brightness were chosen by eye.

### Setup

14. Isaac only draws; no OmniGraph ROS publishers are used (the earlier `Isaac_Lab` project is retired).
15. ASU-FR3 is pinned at `d281737`; newer commits are not pulled in.
16. The task is on the side table; the hand faces forward (yaw 0).
17. `run.sh` sets the Isaac EULA variable (you accepted it). Manual mode opens local X access while it runs.
18. Isaac's default crash reporter is on: at a crash on 4 December its log said it was uploading a dump.

## Open questions for the ASU-FR3 author

1. Camera pose: `v9f`'s URDF has the optical frame at (0.0485, 0, 0.0584); this project uses
   (0.0434, -0.0083, 0.0599). Which matches the real D405? A hand-eye calibration would settle it.
2. `v9f` uses flat finger pads; the gripper mesh shows a shallow V-groove. Which is the real finger?
3. May the table and parts scene be contributed to ASU-FR3?
