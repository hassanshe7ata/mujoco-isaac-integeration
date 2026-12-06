# State episode format `twin_episode_v1` (stage 1 output, stage 2 input)

One `.npz` per episode, written by the stack that drives the twin (the VLA stack's recorder), no camera images in it.
One row per recorded step (the recorder's rate, 30 Hz); stage 2 renders **one picture per row**, so pictures and states match.

| Key | Shape | Meaning |
|---|---|---|
| `t` | (N,) float64 | stamp of each row, seconds (the original stamps; copied to the pictures' `index.json`) |
| `q` | (N, 7) | measured arm joints fr3_joint1..7, rad (`/franka/joint_states`) |
| `fingers` | (N, 2) or (N, 1) | measured finger joint positions, m (`/franka_gripper/joint_states`); one column = both fingers equal |
| `seed` | scalar int | the twin's layout seed (`/twin/status`) when the episode was recorded |
| `part_names` | (P,) str | loose parts that moved, e.g. `peg`, spares |
| `parts` | (N, P, 7) | each part's pose x y z qw qx qy qz in the base frame (`/tf` `object/<name>`) |
| `task` | scalar str (optional) | language instruction; passed to the replay and into the LeRobot dataset |
| `tripped`, `result` | optional | the safety gate tripped during the episode (bool); `/twin/episode_result` JSON at the end |

Extra keys (`action`, `task`, ...) are ignored. Missing parts stay where the seed put them. `./run.sh replay EPISODE.npz` checks
the file first (`twin/episode_check.py`). Reference recorder: `twin/record_states.py`.
