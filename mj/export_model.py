"""Write what Isaac needs to draw the MuJoCo bodies: the compiled visual geoms, per body, with colours.

Isaac therefore renders exactly the meshes the physics model is built from, with the same body frames.
"""
import json

import mujoco
import numpy as np

SHAPES = {int(mujoco.mjtGeom.mjGEOM_MESH): "mesh", int(mujoco.mjtGeom.mjGEOM_BOX): "box",
          int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}


def export_model(world, path):
    m = world.m
    task_bodies = {world.plate} | {world.ident(mujoco.mjtObj.mjOBJ_BODY, n) for n in world.parts}
    geoms, arrays = [], {}
    for g in range(m.ngeom):
        body = int(m.geom_bodyid[g])
        visual = m.geom_group[g] == 2 and body != 0             # robot visuals; task parts: only their CAD meshes (collision is group 3)
        kind = SHAPES.get(int(m.geom_type[g]))
        if not visual or kind is None:
            continue
        mat = m.geom_matid[g]
        rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
        entry = {"body": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body), "kind": kind,
                 "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(),
                 "size": m.geom_size[g].tolist(), "rgba": [float(v) for v in rgba]}
        if kind == "mesh":
            i = m.geom_dataid[g]
            v0, nv = m.mesh_vertadr[i], m.mesh_vertnum[i]
            f0, nf = m.mesh_faceadr[i], m.mesh_facenum[i]
            entry["mesh"] = f"mesh_{i}"
            entry["name"] = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, i)
            arrays[f"mesh_{i}_v"] = m.mesh_vert[v0:v0 + nv]
            arrays[f"mesh_{i}_f"] = m.mesh_face[f0:f0 + nf]
        geoms.append(entry)
    bodies = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "world" for b in range(m.nbody)]
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, info=json.dumps({"bodies": bodies, "geoms": geoms}), xpos=world.d.xpos, xquat=world.d.xquat, **arrays)
    return len(geoms)
