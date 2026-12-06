"""Small pure-pxr helpers: materials, textured boxes, cylinders, cables, colliders."""
import math

try:
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt
except ImportError:          # MuJoCo side: only coil() and the shapes are used (mj/lab_geometry.py)
    pass


class Builder:
    def __init__(self, stage, root, texture_dir="../assets/textures"):
        self.stage = stage
        self.root = root
        self.texture_dir = texture_dir
        self.materials = {}

    # ------------------------------------------------------------- materials
    def material(self, name, color=(0.8, 0.8, 0.8), rough=0.6, metal=0.0, texture=None, emissive=None):
        path = f"{self.root}/Looks/{name}"
        mat = UsdShade.Material.Define(self.stage, path)
        sh = UsdShade.Shader.Define(self.stage, f"{path}/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
        diffuse = sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
        if emissive:
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
        if texture:
            reader = UsdShade.Shader.Define(self.stage, f"{path}/StReader")
            reader.CreateIdAttr("UsdPrimvarReader_float2")
            reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
            tex = UsdShade.Shader.Define(self.stage, f"{path}/Texture")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"{self.texture_dir}/{texture}")
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            for w in ("wrapS", "wrapT"):
                tex.CreateInput(w, Sdf.ValueTypeNames.Token).Set("repeat")
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
            tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            diffuse.ConnectToSource(tex.ConnectableAPI(), "rgb")
        else:
            diffuse.Set(Gf.Vec3f(*color))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        self.materials[name] = mat

    def bind(self, prim, name):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.materials[name])

    # -------------------------------------------------------------- grouping
    def group(self, path, pos=None, yaw_deg=0.0):
        xf = UsdGeom.Xform.Define(self.stage, f"{self.root}/{path}")
        if pos is not None:
            xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if yaw_deg:
            xf.AddRotateZOp().Set(float(yaw_deg))
        return xf

    # -------------------------------------------------------------- geometry
    def mesh(self, path, points, faces, mat, uvs=None, collide=False, approx=None):
        m = UsdGeom.Mesh.Define(self.stage, f"{self.root}/{path}")
        m.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
        m.CreateFaceVertexCountsAttr([len(f) for f in faces])
        m.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
        m.CreateSubdivisionSchemeAttr("none")
        m.CreateDoubleSidedAttr(False)
        m.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(m.GetPointsAttr().Get()))
        if uvs:
            pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar(
                "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
            pv.Set(Vt.Vec2fArray([Gf.Vec2f(*uv) for uv in uvs]))
        self.bind(m.GetPrim(), mat)
        if collide:
            self.collider(m.GetPrim(), approx)
        return m

    def collider(self, prim, approx=None):
        UsdPhysics.CollisionAPI.Apply(prim)
        if approx:
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approx)

    def box(self, path, lo, hi, mat, collide=False, tile=(0.5, 0.5), origin=(0, 0, 0), grain=None):
        """Axis aligned box from corner `lo` to `hi`, with world-projected UVs (metres / tile)."""
        (x0, y0, z0), (x1, y1, z1) = lo, hi
        pts = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
               (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)]
        normal_axis = [2, 2, 1, 1, 0, 0]
        uvs = []
        for face, axis in zip(faces, normal_axis):
            for i in face:
                x, y, z = (pts[i][k] - origin[k] for k in range(3))
                if axis == 2:
                    u, v, swap = y, -x, grain == "x"
                elif axis == 1:
                    u, v, swap = x, z, grain == "z"
                else:
                    u, v, swap = y, z, grain == "z"
                if swap:
                    u, v = v, u
                uvs.append((u / tile[0], v / tile[1]))
        return self.mesh(path, pts, faces, mat, uvs, collide, "convexHull" if collide else None)

    def cbox(self, path, center, size, mat, **kw):
        lo = [c - s / 2 for c, s in zip(center, size)]
        hi = [c + s / 2 for c, s in zip(center, size)]
        return self.box(path, lo, hi, mat, **kw)

    def cylinder(self, path, center, radius, height, mat, axis="Z", collide=False):
        c = UsdGeom.Cylinder.Define(self.stage, f"{self.root}/{path}")
        c.CreateRadiusAttr(float(radius))
        c.CreateHeightAttr(float(height))
        c.CreateAxisAttr(axis)
        r, h = radius, height / 2
        ext = {"X": (h, r, r), "Y": (r, h, r), "Z": (r, r, h)}[axis]
        c.CreateExtentAttr([Gf.Vec3f(*[-e for e in ext]), Gf.Vec3f(*ext)])
        c.AddTranslateOp().Set(Gf.Vec3d(*center))
        self.bind(c.GetPrim(), mat)
        if collide:
            self.collider(c.GetPrim())
        return c

    def cable(self, path, points, radius, mat):
        """Visual-only cable: smooth Catmull-Rom curve through `points`."""
        pts = [points[0], *points, points[-1]]
        c = UsdGeom.BasisCurves.Define(self.stage, f"{self.root}/{path}")
        c.CreateTypeAttr("cubic")
        c.CreateBasisAttr("catmullRom")
        c.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
        c.CreateCurveVertexCountsAttr([len(pts)])
        c.CreateWidthsAttr([2 * radius])
        c.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        self.bind(c.GetPrim(), mat)
        return c


def coil(cx, cy, z, r, turns, lead_in, lead_out, steps=14):
    """Points for a loosely coiled cable lying flat."""
    pts = list(lead_in)
    for i in range(int(turns * steps) + 1):
        a = 2 * math.pi * i / steps
        k = 1.0 + 0.12 * math.sin(a * 0.37 + 1.3)
        pts.append((cx + r * k * math.cos(a), cy + r * k * math.sin(a), z + 0.0016 * (i / steps)))
    pts.extend(lead_out)
    return pts
