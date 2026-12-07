# FR3 peg-in-hole: ASU-FR3 (MuJoCo + CRISP) with Isaac Sim rendering

* **Physics and control: the ASU-FR3 stack**, unchanged: its identified MuJoCo model `v9f` (arm + fin-ray gripper),
  CRISP Cartesian impedance controller, safety gate and Franka gripper actions, headless, with RViz optional.
* **Isaac Sim replicates it**, with no physics: the lab room, the robot, the parts, the wrist camera (D405 lens) and an environment camera.
* This project adds the lab's table area and parts, a scripted CRISP peg-in-hole and manual control.
* **One mode:** MuJoCo headless, RViz window, Isaac Sim window. Recording is two-stage: the VLA stack records
  states, this project renders them (`./run.sh replay`).

**Scene.** The table area of the lab is generated from `config/lab_config.yaml` for both programs: the arm table with
its frame, shelf, legs and what stands on it, the 62 x 62 cm side table touching it, and the floor. Isaac draws these
shapes and MuJoCo collides with the same ones (`mj/lab_geometry.py`). Cables are drawn only. The emergency switch and cables are placed behind the robot, outside the environment image.

**Parts.** On the side table: the red peg, the blue hole block (a fixture) and two loose spare pegs, standing or lying.
Seed 0 is the nominal layout; other seeds randomise positions, block and spare orientations, and the grasp yaw
(`parts:` in `config/scene.yaml`). Part sizes, masses and friction are assumed values until measured.

## Documents

| File | Content |
|---|---|
| [RUNBOOK.md](RUNBOOK.md) | **start here**: scripts, manual control, troubleshooting |
| [docs/CAMERAS.md](docs/CAMERAS.md) | wrist and environment camera settings and why |
| [docs/ROS_INTERFACES.md](docs/ROS_INTERFACES.md) | `rqt_graph`, nodes, topics, QoS, message definitions, camera action graph |
| [docs/SYSTEM_VERIFICATION.md](docs/SYSTEM_VERIFICATION.md) | what was tested, findings, design choices, open questions |
| [docs/BEGINNERS_GUIDE.md](docs/BEGINNERS_GUIDE.md), [docs/COMPLETE_GUIDE.md](docs/COMPLETE_GUIDE.md) | the whole project from zero, and the full reference |
| [fr3_vla_ws USER_GUIDE.md](https://github.com/hassanshe7ata/fr3_vla_ws/blob/main/USER_GUIDE.md) | the SmolVLA stack that uses this twin: recording, training, closed-loop evaluation |

## Quick start

```bash
scripts/setup.sh           # once
scripts/stack.sh           # terminal 1: MuJoCo headless + CRISP + RViz  (add: 3 --task for a scripted run)
scripts/isaac.sh           # terminal 2: the Isaac Sim window
scripts/test.sh            # offline checks
```

Needs: Docker + NVIDIA container toolkit, the image `asu-fr3:0.1.0-dev` (`cd build/asu && ./fr3 build`),
Isaac Sim 6.2 in `~/isaacsim`, host Python 3 with OpenCV, an NVIDIA GPU. Tested on one machine (AWS g5.2xlarge).

## Layout

| Path | Content |
|---|---|
| `config/scene.yaml` | pinned ASU commit, parts, task, camera values, speeds |
| `config/lab_config.yaml` | room, tables, props and lamps |
| `crisp/` | stage the stack, scripted task, Isaac bridge, MuJoCo window, ROS report |
| `mj/` | the table area and parts added to the ASU model; a small joint controller used only by the tests |
| `isaac/` | the replicating window and the drawn stage |
| `scripts/` | one-line wrappers to run things |
| `tests/` | model, table area, parts and physics checks |
| `build/`, `output/`, `usd/` | fetched or generated, not in git |

## Credit and licences

| Component | Source | Licence |
|---|---|---|
| ASU-FR3: stack, calibrated MuJoCo models incl. `v9f`, safety gate | [MohamedMSamy/ASU-FR3](https://github.com/MohamedMSamy/ASU-FR3), commit `d281737` | Apache-2.0, see its `NOTICE` |
| CRISP controllers, `crisp_py` | [utiasDSL/crisp_controllers](https://github.com/utiasDSL/crisp_controllers), TU Munich | MIT |
| FR3 MuJoCo base model; `franka_description` | MuJoCo Menagerie; Franka Robotics | Apache-2.0 |
| MuJoCo | Google DeepMind | Apache-2.0 |
| Isaac Sim 6.2 | NVIDIA | NVIDIA Omniverse licence |
| Gripper and camera meshes, lab photos and textures | the lab and its gripper team | confirm with them |

ASU-FR3 is not copied into this project. This project's code and documents were developed with the AI assistant
Claude Code; run the checks yourself and follow your institution's rules on disclosing AI assistance.

Before sharing: commit (nothing is committed yet), add a licence and names, agree credit with the ASU-FR3 author.
