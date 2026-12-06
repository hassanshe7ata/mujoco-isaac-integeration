"""Isaac Sim as a pure renderer: the lab room + one flat prim per MuJoCo body. No physics, no articulation.

Import only inside a running SimulationApp.
"""
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "isaac" / "lab"))

from lab_environment import build_environment      # noqa: E402  (this project's isaac/lab)
from usd_helpers import Builder                    # noqa: E402

CAMERA = "/World/mj/hand/D405"
FIXED = {"overview": ((1.85, 1.10, 1.90), (0.15, -0.15, 0.90), 28.0),       # eye, target, focal mm (36 mm aperture)
         "closeup": ((1.15, -0.55, 1.42), (0.46, 0.0, 0.93), 32.0)}


def load_config():
    return yaml.safe_load((ROOT / "config" / "scene.yaml").read_text())


def quat_matrix(position, quat_wxyz):
    m = Gf.Matrix4d(1.0)
    m.SetRotateOnly(Gf.Quatd(float(quat_wxyz[0]), Gf.Vec3d(*map(float, quat_wxyz[1:]))))
    m.SetTranslateOnly(Gf.Vec3d(*map(float, position)))
    return m


def quat_xyzw_to_mat(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _strip_physics(stage):
    for prim in stage.Traverse():
        for api in (UsdPhysics.CollisionAPI, UsdPhysics.MeshCollisionAPI, UsdPhysics.RigidBodyAPI):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)


def _mesh(b, path, vertices, faces, material):
    """Flat-shaded mesh from the compiled MuJoCo arrays; smooth where neighbouring faces are nearly coplanar."""
    mesh = UsdGeom.Mesh.Define(b.stage, f"{b.root}/{path}")
    mesh.CreatePointsAttr([Gf.Vec3f(*map(float, v)) for v in vertices])
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr([int(i) for i in faces.reshape(-1)])
    mesh.CreateSubdivisionSchemeAttr("none")
    corner = vertices[faces]
    face_n = np.cross(corner[:, 1] - corner[:, 0], corner[:, 2] - corner[:, 0])
    vertex_n = np.zeros_like(vertices)
    for k in range(3):
        np.add.at(vertex_n, faces[:, k], face_n)
    unit = lambda a: a / (np.linalg.norm(a, axis=-1, keepdims=True) + 1e-20)
    face_u, smooth = unit(face_n), unit(vertex_n)[faces]
    keep = (smooth * face_u[:, None, :]).sum(-1) > np.cos(np.radians(35))
    normals = np.where(keep[..., None], smooth, face_u[:, None, :]).reshape(-1, 3)
    mesh.CreateNormalsAttr([Gf.Vec3f(*map(float, n)) for n in normals])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    b.bind(mesh.GetPrim(), material)
    return mesh


def _cylinder(radius, half, sides=96):
    a = np.arange(sides) * 2 * np.pi / sides
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], 1)
    v = np.vstack([np.c_[ring, np.full(sides, -half)], np.c_[ring, np.full(sides, half)], [0, 0, -half], [0, 0, half]])
    faces = []
    for i in range(sides):
        j = (i + 1) % sides
        faces += [(i, j, sides + j), (i, sides + j, sides + i), (2 * sides, j, i), (2 * sides + 1, sides + i, sides + j)]
    return v, np.array(faces)


def _bodies(stage, cfg, model):
    info = json.loads(str(model["info"]))
    root = UsdGeom.Xform.Define(stage, "/World/mj")
    root.AddTranslateOp().Set(Gf.Vec3d(*cfg["isaac_offset"]))
    b = Builder(stage, "/World/mj", texture_dir="../assets/textures")
    ops = {}
    for index, name in enumerate(info["bodies"]):
        if name == "world":
            continue
        xform = UsdGeom.Xform.Define(stage, f"/World/mj/{name}")         # flat: never nested
        ops[index] = xform.AddTransformOp()
        ops[index].Set(quat_matrix(model["xpos"][index], model["xquat"][index]))
    materials = {}
    look = cfg["appearance"]
    flip = look["flip_screws"]
    by_name = {g.get("name"): g for g in info["geoms"]}
    b.material("screw_metal", color=look["screw_metal"], rough=0.35, metal=1.0)

    def in_body(g):                                     # a mesh's vertices in its body's frame
        w, x, y, z = g["quat"]
        R = quat_xyzw_to_mat((x, y, z, w))
        return np.asarray(model[g["mesh"] + "_v"], float) @ R.T + np.array(g["pos"])

    for n, g in enumerate(info["geoms"]):
        override = look["recolor"].get(g.get("name"))
        if override is None and np.allclose(g["rgba"][:3], look["model_grey"], atol=1e-3):
            override = look["black"]
        key = tuple(np.round(g["rgba"] if override is None else [*override, 1.0], 3))
        if key not in materials:
            materials[key] = f"mj_{len(materials):02d}"
            dark = max(key[:3]) < 0.3
            b.material(materials[key], color=[float(v) * (0.9 if not dark else 1.0) for v in key[:3]], rough=0.45 if dark else 0.35)
        path = f"{g['body']}/geom_{n:03d}"
        if g.get("name", "") and g.get("name", "").endswith("_screws"):
            v, f = in_body(g), np.asarray(model[g["mesh"] + "_f"])
            if g["name"] == flip["mesh"]:
                across = in_body(by_name[flip["through"]])[:, 0]
                v = v.copy()
                v[:, 0] = across.min() + across.max() - v[:, 0]
                f = f[:, [0, 2, 1]]                      # mirrored: reverse the winding
            _mesh(b, path, v, f, "screw_metal")          # already in the body frame: no geom transform
            continue
        if g["kind"] == "mesh":
            prim = _mesh(b, path, np.asarray(model[g["mesh"] + "_v"], float), np.asarray(model[g["mesh"] + "_f"]), materials[key])
        elif g["kind"] == "cylinder":
            prim = _mesh(b, path, *_cylinder(g["size"][0], g["size"][1]), materials[key])   # Isaac tessellates gprims coarsely
        else:
            prim = b.box(path, [-s for s in g["size"]], list(g["size"]), materials[key])
        UsdGeom.Xformable(prim).AddTransformOp(opSuffix="geom").Set(quat_matrix(g["pos"], g["quat"]))
    return info["bodies"], ops


def _camera(stage, path, width, height, focal, aperture, clipping):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(float(focal))
    cam.CreateHorizontalApertureAttr(float(aperture))
    cam.CreateVerticalApertureAttr(float(aperture * height / width))
    cam.CreateClippingRangeAttr(Gf.Vec2f(*clipping))
    return cam


def _pose(cam, rows, position):
    m = Gf.Matrix4d(1.0)
    for i, axis in enumerate(rows):
        m.SetRow(i, Gf.Vec4d(*map(float, axis), 0.0))
    m.SetRow(3, Gf.Vec4d(*map(float, position), 1.0))
    cam.AddTransformOp().Set(m)


def build(model_path):
    """Write usd/lab_environment.usda and usd/render_stage.usda. Returns (stage path, body names, transform ops, stage)."""
    cfg = load_config()
    lab_cfg = yaml.safe_load((ROOT / "config" / "lab_config.yaml").read_text())
    (ROOT / "usd").mkdir(exist_ok=True)
    env_path, stage_path = ROOT / "usd" / "lab_environment.usda", ROOT / "usd" / "render_stage.usda"
    env_path.unlink(missing_ok=True)
    build_environment(lab_cfg, env_path)
    env = Usd.Stage.Open(str(env_path))
    _strip_physics(env)
    env.GetRootLayer().Save()

    stage_path.unlink(missing_ok=True)
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    model = np.load(model_path)
    bodies, _ = _bodies(stage, cfg, model)

    c = cfg["camera"]
    aperture = 20.955
    cam = _camera(stage, CAMERA, c["width"], c["height"], aperture * c["fx"] / c["width"], aperture, (0.02, 10.0))
    R = quat_xyzw_to_mat(c["optical_quat_xyzw"]) @ np.diag([1.0, -1.0, -1.0])      # ROS optical -> USD camera
    _pose(cam, R.T, c["optical_xyz"])
    assert abs(c["cx"] - c["width"] / 2) < 1e-6 and abs(c["cy"] - c["height"] / 2) < 1e-6, \
        "off-centre intrinsics need the OpenCV lens model"
    for name, (eye, target, focal) in FIXED.items():
        fixed = _camera(stage, f"/World/Cameras/{name}", 848, 480, focal, 36.0, (0.05, 50.0))
        eye, target = np.array(eye), np.array(target)
        back = (eye - target) / np.linalg.norm(eye - target)
        right = np.cross((0, 0, 1.0), back)
        right /= np.linalg.norm(right)
        _pose(fixed, (right, np.cross(back, right), back), eye)

    env_cfg = cfg["environment_camera"]
    env_cam = _camera(stage, "/World/Cameras/environment", env_cfg["width"], env_cfg["height"],
                      36.0 * env_cfg["fx"] / env_cfg["width"], 36.0, (0.05, 50.0))
    offset = np.array(cfg["isaac_offset"])
    eye, target = np.array(env_cfg["eye"]) + offset, np.array(env_cfg["target"]) + offset
    back = (eye - target) / np.linalg.norm(eye - target)
    right = np.cross((0, 0, 1.0), back)
    right /= np.linalg.norm(right)
    _pose(env_cam, (right, np.cross(back, right), back), eye)

    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/ambient")
    dome.CreateIntensityAttr(lab_cfg["lighting"]["dome_intensity"])
    for i, light in enumerate(lab_cfg["lighting"]["ceiling_lights"]):
        rect = UsdLux.RectLight.Define(stage, f"/World/Lights/ceiling_{i}")
        rect.CreateWidthAttr(light["size"][0])
        rect.CreateHeightAttr(light["size"][1])
        rect.CreateIntensityAttr(light["intensity"])
        rect.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.90))
        UsdGeom.XformCommonAPI(rect).SetTranslate(Gf.Vec3d(*light["pos"]))
    stage.GetRootLayer().subLayerPaths.clear()
    UsdGeom.Xform.Define(stage, "/World/Lab").GetPrim().GetReferences().AddReference(str(env_path))
    stage.GetRootLayer().Export(str(stage_path))
    # make the reference relative so the project folder can be moved
    stage_path.write_text(stage_path.read_text().replace(str(env_path), "./lab_environment.usda"))
    return stage_path, bodies


class Mirror:
    """The open render stage and the way to put MuJoCo body poses into it."""

    def __init__(self, app, model_path):
        import omni.usd

        stage_path, self.bodies = build(model_path)
        omni.usd.get_context().open_stage(str(stage_path))
        for _ in range(10):
            app.update()
        self.stage = omni.usd.get_context().get_stage()
        self.cfg = load_config()
        self.ops = {i: UsdGeom.Xformable(self.stage.GetPrimAtPath(f"/World/mj/{n}")).GetOrderedXformOps()[0]
                    for i, n in enumerate(self.bodies) if n != "world"}
        self.index = {n: i for i, n in enumerate(self.bodies)}

    def free_wrist_camera(self):
        """A copy of the wrist camera that is not a child of the hand, placed by place_wrist().

        The live window needs it: a new camera transform reaches the screen one update before new mesh transforms do,
        so the window moves the camera one update after the meshes (isaac/live_view.py).
        """
        source = UsdGeom.Camera(self.stage.GetPrimAtPath(CAMERA))
        self._wrist_local = UsdGeom.Xformable(source.GetPrim()).GetOrderedXformOps()[0].Get()
        c = self.cfg["camera"]
        cam = _camera(self.stage, "/World/WristCamera", c["width"], c["height"], source.GetFocalLengthAttr().Get(),
                      source.GetHorizontalApertureAttr().Get(), tuple(source.GetClippingRangeAttr().Get()))
        self._wrist_op = cam.AddTransformOp()
        return str(cam.GetPath())

    def place_wrist(self, position, quat_wxyz):
        """Put the free wrist camera where it belongs when the hand is at this (MuJoCo frame) pose."""
        hand = quat_matrix(np.asarray(position) + np.array(self.cfg["isaac_offset"]), quat_wxyz)
        self._wrist_op.Set(self._wrist_local * hand)

    def apply(self, xpos, xquat, only=None):
        with Sdf.ChangeBlock():                                      # one atomic change per snapshot
            for i in (self.ops if only is None else only):
                self.ops[i].Set(quat_matrix(xpos[i], xquat[i]))

    def pose_error(self, xpos, xquat):
        """Largest difference between the prim world transforms and the snapshot (position m, rotation matrix)."""
        cache = UsdGeom.XformCache()
        offset = np.array(self.cfg["isaac_offset"])
        worst_p = worst_r = 0.0
        for i in self.ops:
            m = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(f"/World/mj/{self.bodies[i]}"))
            want = quat_matrix(xpos[i] + offset, xquat[i])
            worst_p = max(worst_p, float(np.abs(np.array(m.ExtractTranslation()) - (xpos[i] + offset)).max()))
            worst_r = max(worst_r, float(np.abs(np.array(m)[:3, :3] - np.array(want)[:3, :3]).max()))
        return worst_p, worst_r

    def physics_prims(self):
        bad = []
        for prim in Usd.PrimRange(self.stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
            if prim.IsA(UsdPhysics.Joint) or prim.IsA(UsdPhysics.Scene) or any(
                    s.startswith(("Physics", "Physx")) and "Material" not in s for s in prim.GetAppliedSchemas()):
                bad.append(str(prim.GetPath()))
        return bad


def set_quality(app, quality, spp=32):
    """"realtime": RTX Real-Time (Isaac's default). "path": the offline path tracer, `spp` samples per image. Returns subframes."""
    if quality == "realtime":
        return 4
    import carb

    settings = carb.settings.get_settings()
    for key, value in (("/rtx/rendermode", "PathTracing"), ("/rtx/pathtracing/spp", spp), ("/rtx/pathtracing/totalSpp", spp),
                       ("/rtx/pathtracing/maxBounces", 6), ("/rtx/pathtracing/optixDenoiser/enabled", True)):
        settings.set(key, value)
    for _ in range(10):
        app.update()
    return 1


class Cameras:
    """RGB render products. `views` = {name: (prim path, (width, height))}; capture() renders synchronously."""

    def __init__(self, views):
        import omni.replicator.core as rep

        self.rep = rep
        rep.orchestrator.set_capture_on_play(False)
        self.annotators = {}
        for name, (path, size) in views.items():
            annotator = rep.AnnotatorRegistry.get_annotator("rgb")
            annotator.attach([rep.create.render_product(path, tuple(size))])
            self.annotators[name] = annotator

    def capture(self, subframes):
        self.rep.orchestrator.step(rt_subframes=subframes, delta_time=0.0)
        return {name: np.asarray(a.get_data())[..., :3].astype(np.uint8).copy() for name, a in self.annotators.items()}
