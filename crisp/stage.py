"""Prepare a runnable copy of the ASU-FR3 stack with our peg-in-hole scene, without touching the repository.

Runs inside the container:  python3 crisp/stage.py --seed N
build/stack/ = the pinned ASU-FR3 checkout + models/{fr3_peg,scene_peg}_v9f.xml + our scripts. The scene name contains
"v9f", so ASU's ./fr3 script selects the fin-ray URDF and TCP for the controllers by itself.
"""
import argparse
import json
import shutil
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "mj"))
from parts import place_parts                       # noqa: E402
from world import PARTS_DIR, augment_model, load_config        # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, default=0)
    seed = ap.parse_args().seed
    cfg = load_config()
    src, dst = ROOT / "build" / "asu", ROOT / "build" / "stack"
    for name in ("fr3", "compose.yaml", "config", "models", "scripts", "tools", "bin", "examples"):
        s, d = src / name, dst / name
        if s.is_dir():
            shutil.rmtree(d, ignore_errors=True)
            shutil.copytree(s, d, ignore=shutil.ignore_patterns("__pycache__"))
        elif s.exists():
            dst.mkdir(parents=True, exist_ok=True)
            shutil.copy2(s, d)
    (dst / "data" / "episodes").mkdir(parents=True, exist_ok=True)
    layout = place_parts(cfg, seed)
    parts_dir = dst / "models" / "assets" / "parts_v2"            # the CAD parts next to the ASU meshes (meshdir="assets")
    parts_dir.mkdir(parents=True, exist_ok=True)
    for f in (ROOT / "assets" / "parts_v2").glob("*.stl"):
        shutil.copy2(f, parts_dir / f.name)
    (dst / "models" / "fr3_peg_v9f.xml").write_text(augment_model(cfg, layout).replace(PARTS_DIR, "parts_v2/"))
    scene = (ROOT / cfg["physics"]["scene"]).read_text()
    scene = scene.replace('<include file="fr3_fric_gravcomp_v9f.xml"/>', '<include file="fr3_peg_v9f.xml"/>')
    scene = scene.replace('<geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>',
                          "<!-- floor removed: the table (in the model) is the surface at z = 0 -->")
    assert "fr3_peg_v9f.xml" in scene and 'name="floor"' not in scene, "the ASU scene changed: update crisp/stage.py"
    (dst / "models" / "scene_peg_v9f.xml").write_text(scene)
    # the same scene plus a draggable target, for the MuJoCo window of manual mode (crisp/peg_viewer.py); never simulated
    ghost = 'contype="0" conaffinity="0" group="2"'
    target = ('<worldbody><body name="manual_target" mocap="true" pos="0.4 0 0.3">'
              f'<geom type="box" size="0.02 0.02 0.02" rgba="0.1 0.9 0.2 0.55" {ghost}/>'
              f'<geom type="box" size="0.05 0.003 0.003" pos="0.05 0 0" rgba="0.9 0.1 0.1 1" {ghost}/>'
              f'<geom type="box" size="0.003 0.05 0.003" pos="0 0.05 0" rgba="0.1 0.8 0.1 1" {ghost}/>'
              f'<geom type="box" size="0.003 0.003 0.05" pos="0 0 0.05" rgba="0.1 0.3 0.9 1" {ghost}/></body></worldbody>')
    (dst / "models" / "scene_peg_view.xml").write_text(scene.replace("</mujoco>", target + "</mujoco>"))
    for f in (ROOT / "crisp").glob("peg_*.py"):
        shutil.copy2(f, dst / "scripts" / f.name)
    shutil.copy2(ROOT / "mj" / "parts.py", dst / "scripts" / "peg_parts.py")      # layout, holes, verdict: shared with the twin
    (dst / "scripts" / "peg_scene.json").write_text(json.dumps({**cfg, "seed": seed, "layout": layout}))
    print("STAGED seed", seed, "target", layout["target"], "plate", layout["plate"], "mistake", layout["mistake"],
          "grasp yaw", layout["grasp_yaw_deg"])


if __name__ == "__main__":
    main()
