"""Stage 2, part 1 (container, MuJoCo kinematics only, no physics): states episode -> body poses for Isaac.

    python3 crisp/replay_poses.py EPISODE.npz OUT_POSES.npz        (see twin/episode_format.md)
Sets the recorded joints, fingers and part poses in the model and reads every body's pose (mj_kinematics): nothing is simulated.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "mj"))
sys.path.insert(0, str(ROOT / "twin"))
from episode_check import problems          # noqa: E402
from parts import place_parts               # noqa: E402
from world import World                     # noqa: E402


def main(episode, out):
    bad = problems(episode)
    if bad:
        print("EPISODE_INVALID", "; ".join(bad))
        return 1
    ep = np.load(episode, allow_pickle=False)
    world = World()
    world.reset(place_parts(world.cfg, int(ep["seed"])))
    names = [str(n) for n in ep["part_names"]] if "part_names" in ep.files else []
    unknown = [n for n in names if n not in world.part_q]
    if unknown:
        print("EPISODE_INVALID", f"unknown parts {unknown}; the twin has {sorted(world.part_q)}")
        return 1
    n = len(ep["t"])
    xpos, xquat = np.zeros((n, world.m.nbody, 3)), np.zeros((n, world.m.nbody, 4))
    for i in range(n):
        world.d.qpos[world.q_adr] = ep["q"][i]
        world.d.qpos[world.f_adr] = ep["fingers"][i] if ep["fingers"].shape[1] == 2 else ep["fingers"][i, 0]
        for j, name in enumerate(names):
            world.d.qpos[world.part_q[name]:world.part_q[name] + 7] = ep["parts"][i, j]
        mujoco.mj_kinematics(world.m, world.d)
        xpos[i], xquat[i] = world.d.xpos, world.d.xquat
    extra = {k: ep[k] for k in ("task", "tripped", "result") if k in ep.files}
    np.savez(out, t=ep["t"], xpos=xpos, xquat=xquat, seed=ep["seed"], q=ep["q"], fingers=ep["fingers"], **extra)
    print(f"POSES {n} frames, seed {int(ep['seed'])}, parts {names}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
