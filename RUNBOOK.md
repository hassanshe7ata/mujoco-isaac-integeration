# Runbook: running the lab yourself

Run everything from the project folder, in terminals on the lab machine's desktop.

```
cd ~/Desktop/mujoco-isaac-integeration
```

## The one mode: two commands

Terminal 1, physics and control (MuJoCo headless + CRISP) with RViz:

```bash
scripts/stack.sh
```

Terminal 2, the Isaac Sim window that replicates it:

```bash
scripts/isaac.sh
```

Either may be started first. RViz is placed on the right, Isaac on the left.

| Command | What happens |
|---|---|
| `scripts/stack.sh` | nominal layout (seed 0); you drag the hand in RViz |
| `scripts/stack.sh 3` | random layout number 3 (repeatable) |
| `scripts/stack.sh 3 --task` | runs the scripted peg-in-hole first, then gives you the marker |
| `scripts/stack.sh --mujoco-window` | drag in a MuJoCo window instead of the RViz marker |
| `scripts/isaac.sh --no-wrist` | one Isaac view only (faster) |
| `scripts/isaac.sh --view overview` | main view from the room instead of the environment camera (`closeup` also) |

**New layout:** `Ctrl-C` in terminal 1 and start it with another seed. Leave Isaac open; it picks up the new layout.

**Stop:** `Ctrl-C` in terminal 1 stops the stack; closing the Isaac window stops Isaac. `scripts/stop.sh` stops both.

Nothing is recorded here: recording is two-stage (see "Two-stage recording" below); the VLA stack records states, this project renders.

## The twin as a service (for stacks, e.g. the VLA stack)

```bash
scripts/serve.sh [seed]     # headless stack + the /twin/* interface; Ctrl-C stops it
scripts/isaac.sh           # optional: the Isaac window beside it
./run.sh smoke             # live check of the interface (resets to another seed and back)
```

| Interface | Type | What |
|---|---|---|
| `/twin/reset` | `rcl_interfaces/srv/SetParameters` | parameter `seed` (int); returns at once, stack restarts (about 15 s) |
| `/twin/status` | `std_msgs/String` JSON, 2 Hz | `READY / RESETTING / TRIPPED / DOWN`, seed, request_id, gate |
| `/twin/episode_result` | `std_srvs/Trigger` | JSON: success, depth, tilt, radial offset, spare parts moved |
| `/twin/health` | `std_msgs/String` JSON, 1 Hz | rate and age of each state topic against `contract/twin_contract.yaml` |

Python: `twin/twin_client.py` (`TwinClient().reset(seed)`, `.status()`, `.episode_result()`, `.health()`). The stack needs
ROS domain 89 and `config/cyclone_lo.xml`. Do not run `scripts/stack.sh` at the same time (same containers).
`./run.sh conform` checks the running twin against the contract (types, QoS, rates, ages, interfaces; exit code 1 on a FAIL; report in `output/conformance.json`).
`twin/agent.py` (host) restarts the stack for the node; the contract is `contract/twin_contract.yaml`.

## Two-stage recording: replay and render

Stage 1 is the VLA stack's recorder: states only, in the format `twin/episode_format.md` (`twin_episode_v1`).
Reference recorder: `./run.sh record-states output/x.npz SECONDS` while the twin runs.
Stage 2 renders it, with no physics: recorded joints and part poses go straight into Isaac Sim.

```bash
./run.sh replay output/x.npz [OUTDIR] [--max-frames N] [--quality path]   # output/replay/x/: d405/*.png, d435/*.png, index.json
```

With `--publish` the rows are not written but PUBLISHED in lockstep (cameras, `/replay/joint_states`, `/replay/status`, waiting for the
recorder's `/replay/ack`): start the VLA stack's `vla rec-replay` first; it writes the LeRobot dataset directly (about 5 MB per 30 s episode).
One picture per recorded row, stamps kept in `index.json`. About 5 frames per second for the two cameras. Needs the GPU; the stack need not run.

## Live cameras (closed-loop policy tests)

```bash
scripts/serve.sh [seed]            # terminal 1
./run.sh cameras [--subframes 1]   # terminal 2: headless Isaac publishes /camera/d405/color/image_raw and /camera/d435/color/image_raw
```

Measured: 8.4 Hz with `--subframes 1` (5.1 Hz at the default 4), pictures about 100 ms old (200 ms at 4). The VLA stack drops images older
than 0.2 s, so use `--subframes 1`. Images are large: subscribers must be **reliable** (the VLA container sets `VLA_IMAGE_QOS=reliable`);
best-effort loses UDP fragments on loopback. Not together with `replay --publish` (same topics). Recording stays two-stage.

## Other scripts

| Script | What it does |
|---|---|
| `scripts/setup.sh` | once: fetch ASU-FR3 (pinned commit), export the controllers' robot description |
| `scripts/gripper.sh grasp\|open\|status` | the hand, from another terminal |
| `scripts/reset_gate.sh` | clear a safety gate trip |
| `scripts/stop.sh` | stop everything the project started |
| `scripts/test.sh` | offline checks of model, table area, parts and physics (under a minute) |
| `scripts/rqt_graph.sh` | rqt_graph on the running stack (not tried yet) |
| `scripts/ros_report.sh` | save rqt_graph pictures, topics and node info to `output/ros_report/` |

## Driving by hand

**RViz:** drag the arrows (one axis), the square (horizontal plane) or the ring (turn the hand) around the green ball.
Right-click the marker for tilt rings. This is your teammate's `scripts/09_rviz_goal.py`.

**MuJoCo window:** `Ctrl` + right-drag moves the green target (add `Shift` for the other plane), `Ctrl` + left-drag
turns it, `,` grasps, `.` opens.

The hand follows at limited speed and stays inside ASU's workspace, whatever you drag.

**Picking up the red peg:** `scripts/gripper.sh open`, bring the hand straight down so the peg is between the fingers
with the grasp point about 6.5 cm above the table, then `scripts/gripper.sh grasp`. Grasping and lifting were checked
through the marker; inserting by hand has not succeeded yet.

## If something goes wrong

| Symptom | Do |
|---|---|
| The arm stops following | The safety gate tripped (a push of 15 N). The session stays open: run `scripts/reset_gate.sh` |
| Footage choppy | The window draws 10-12 pictures a second; RViz renders on the CPU. Minimise or shrink RViz |
| Isaac black at `hydracreate` | Wait up to 5 minutes: it is compiling shaders |
| "Isaac failed (a startup crash?)" | Run `scripts/isaac.sh` again |
| "the stack did not come up" | `scripts/stop.sh`, then retry; read `output/stack_seed_N.log` |
| `nvidia-smi`: driver/library mismatch | The driver was updated: reboot |

Logs are in `output/`: `stack_seed_N.log`, `task.log`, `manual_control.log`, `bridge.log`, `isaac_window.log`.

`stack.sh` starts RViz through ASU's `./fr3 up --rviz`, which lets programs on this machine draw on your display
(`xhost +local:`). It switches that off again when it exits, if it was off before.

## Making it yours

| To change | Edit |
|---|---|
| part sizes, masses, friction, colours, where they start | `config/scene.yaml` |
| table, lamp and room dimensions | `config/lab_config.yaml` |
| the scripted task | `crisp/peg_task.py` |
| manual control in the MuJoCo window | `crisp/peg_viewer.py` |
| what the commands run | `run.sh` (the scripts are one-line wrappers) |

ROS nodes, topics and rqt_graph: `docs/ROS_INTERFACES.md`. What was verified and the design choices:
`docs/SYSTEM_VERIFICATION.md`. Run `scripts/test.sh` after a change.
