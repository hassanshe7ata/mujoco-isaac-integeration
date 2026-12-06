"""Static lab environment: room, table and props. Every size comes from lab_config.yaml."""
try:
    from pxr import Usd, UsdGeom
except ImportError:          # the MuJoCo side reuses the drawing functions to get the same shapes
    pass

from layout import compute_layout, side_table_boxes
from usd_helpers import Builder, coil


def build_environment(cfg, out_path):
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Lab")
    stage.SetDefaultPrim(root.GetPrim())
    b = Builder(stage, "/Lab")
    lay = compute_layout(cfg)

    _materials(b)
    _room(b, cfg)
    _window(b, cfg)
    _table(b, cfg, lay)
    _table_props(b, cfg)
    _side_table(b, cfg)
    _shelf_props(b, cfg)
    _furniture(b, cfg)
    _wall_fittings(b, cfg)
    _ceiling_lamps(b, cfg)
    stage.GetRootLayer().Save()


def _materials(b):
    m = b.material
    m("wall_tile", texture="wall_tile.png", rough=0.35)
    m("floor_tile", texture="floor_tile.png", rough=0.18)
    m("wood", texture="wood.png", rough=0.45)
    m("side_wood", texture="side_table_wood.png", rough=0.30)
    m("side_white", (0.80, 0.81, 0.82), rough=0.12)
    m("wall_paint", (0.80, 0.80, 0.77), rough=0.85)
    m("trim", (0.72, 0.66, 0.50), rough=0.5)
    m("white_top", (0.78, 0.78, 0.77), rough=0.55)
    m("white_frame", (0.72, 0.72, 0.68), rough=0.5)
    m("dark_wood", (0.045, 0.018, 0.010), rough=0.35)
    m("cabinet_inlay", (0.45, 0.28, 0.10), rough=0.4)
    m("shutter_dark", (0.018, 0.012, 0.009), rough=0.8)
    m("shutter_slat", (0.085, 0.058, 0.042), rough=0.7)
    m("lamp_tube", (0.9, 0.9, 0.9), rough=0.4, emissive=(6.0, 5.8, 5.4))
    m("daylight", (0.5, 0.5, 0.5), rough=1.0, emissive=(0.55, 0.57, 0.6))
    m("blue_film", (0.004, 0.035, 0.40), rough=0.3)
    m("black_plastic", (0.012, 0.012, 0.013), rough=0.5)
    m("black_gloss", (0.006, 0.006, 0.008), rough=0.12)
    m("grey_key", (0.035, 0.035, 0.038), rough=0.6)
    m("yellow", (0.80, 0.52, 0.01), rough=0.4)
    m("red", (0.50, 0.012, 0.008), rough=0.35)
    m("cable_black", (0.010, 0.010, 0.011), rough=0.55)
    m("cable_grey", (0.17, 0.18, 0.19), rough=0.55)
    m("metal", (0.55, 0.55, 0.56), rough=0.35, metal=0.9)
    m("orange", (0.70, 0.13, 0.01), rough=0.5)
    m("socket_white", (0.75, 0.75, 0.74), rough=0.4)
    m("pipe_white", (0.70, 0.71, 0.68), rough=0.35)


# --------------------------------------------------------------------- room
def _room(b, cfg):
    r = cfg["room"]
    xb, xf = r["back_wall_x"], r["front_wall_x"]
    yl, yr = r["left_wall_y"], r["right_wall_y"]
    H, zt, T = r["height"], r["tile_top"], 0.10
    st, win = r["wall_steps"], r["window"]
    wt = r["wall_tile"]
    to = r["wall_tile_origin"]
    tile_origin = (xb, to[0], to[1])
    b.group("Room")

    ft, fo = r["floor_tile"], r["floor_tile_origin"]
    b.box("Room/floor", (xb - T, yl - T, -T), (xf + T, yr + T, 0.0), "floor_tile",
          collide=True, tile=ft, origin=(fo[0], fo[1], 0))

    def wall(name, lo, hi):
        """A wall block: tiled up to `tile_top`, painted above."""
        if lo[2] < zt:
            b.box(f"Room/{name}_tiles", lo, (hi[0], hi[1], min(hi[2], zt)), "wall_tile",
                  collide=True, tile=wt, origin=tile_origin)
        if hi[2] > zt:
            b.box(f"Room/{name}_paint", (lo[0], lo[1], max(lo[2], zt)), hi, "wall_paint", collide=True)

    li, ri = st["left_inner_y"], st["right_inner_y"]
    wy0, wy1, sill, top = win["y_min"], win["y_max"], win["sill_z"], win["transom_top_z"]
    wall("back_left", (xb - T, li, 0), (xb, wy0, H))
    wall("back_right", (xb - T, wy1, 0), (xb, ri, H))
    wall("back_below", (xb - T, wy0, 0), (xb, wy1, sill))
    wall("back_above", (xb - T, wy0, top), (xb, wy1, H))
    wall("step_left", (xb - T, yl, 0), (st["front_x"], li, H))
    wall("step_right", (xb - T, ri, 0), (st["front_x"], yr, H))
    wall("side_left", (st["front_x"], yl - T, 0), (xf, yl, H))
    wall("side_right", (st["front_x"], yr, 0), (xf, yr + T, H))
    for name, y in (("trim_left", li), ("trim_right", ri)):
        b.cbox(f"Room/{name}", (st["front_x"], y, zt / 2), (0.016, 0.016, zt), "trim")
    if r["include_front_wall"]:
        wall("front", (xf, yl - T, 0), (xf + T, yr + T, H))
    if r["include_ceiling"]:
        b.box("Room/ceiling", (xb - T, yl - T, H), (xf + T, yr + T, H + T), "wall_paint", collide=True)


def _window(b, cfg):
    r = cfg["room"]
    win, x = r["window"], r["back_wall_x"]
    y0, y1, z0, zc, z1 = win["y_min"], win["y_max"], win["sill_z"], win["top_z"], win["transom_top_z"]
    b.group("Window")
    b.box("Window/backing", (x - 0.10, y0, z0), (x - 0.075, y1, z1), "shutter_dark", collide=True)
    # wooden shutter slats with thin slivers of daylight between some of them
    z = z0 + 0.12
    i = 0
    while z < zc - 0.1:
        b.box(f"Window/slat_{i:02d}", (x - 0.072, y0 + 0.08, z), (x - 0.055, y1 - 0.08, z + 0.030), "shutter_slat")
        if z < z0 + 0.62 and i % 2 == 0:
            b.box(f"Window/light_{i:02d}", (x - 0.074, y0 + 0.2, z + 0.034),
                  (x - 0.072, y1 - 0.2, z + 0.039), "daylight")
        z += 0.045
        i += 1

    def frame(name, ya, yb_, za, zb, depth=0.022):
        b.box(f"Window/{name}", (x - 0.055, ya, za), (x + depth, yb_, zb), "white_frame", collide=True)

    # pane edges measured on the rectified photo
    py = [(y0 + 0.105, y0 + 0.675), (y0 + 0.795, y1 - 0.100)]
    frame("jamb_l", y0, py[0][0], z0, z1, 0.03)
    frame("jamb_r", py[1][1], y1, z0, z1, 0.03)
    frame("mullion", py[0][1], py[1][0], z0, zc)
    frame("bottom_rail", py[0][0], py[1][1], z0, z0 + 0.115)
    frame("mid_rail", py[0][0], py[1][1], z0 + 0.625, z0 + 0.675)
    frame("head_rail", py[0][0], py[1][1], zc - 0.09, zc + 0.03, 0.028)
    frame("transom_head", py[0][0], py[1][1], z1 - 0.06, z1)
    frame("transom_mid", -0.45, -0.39, zc + 0.03, z1 - 0.06)
    b.box("Window/sill", (x - 0.02, y0 - 0.03, z0 - 0.03), (x + 0.035, y1 + 0.03, z0), "white_frame", collide=True)
    b.cbox("Window/handle", (x + 0.035, (py[0][1] + py[1][0]) / 2, z0 + 0.82), (0.025, 0.03, 0.11), "socket_white")
    b.box("Window/transom_film", (x - 0.052, py[0][0], zc + 0.03),
          (x - 0.050, py[1][1], z1 - 0.06), "blue_film")
    if win["blue_film"]:
        a, c = py[0]
        outline = [(a, 2.99), (c, 2.99), (c, 2.20), (c - 0.06, 2.22), (c - 0.18, 2.37),
                   (a + 0.24, 2.40), (a + 0.08, 2.50), (a, 2.62)]
        pts = [(x - 0.045, y, z) for y, z in outline]
        b.mesh("Window/blue_film", pts, [tuple(range(len(pts)))[::-1]], "blue_film")


# -------------------------------------------------------------------- table
def _table(b, cfg, lay):
    t = cfg["table"]
    x0, x1, y0, y1 = lay["table_x_min"], lay["table_x_max"], lay["table_y_min"], lay["table_y_max"]
    H, th, rim = t["height"], t["top_thickness"], t["rim_width"]
    leg, inset = t["leg_size"], t["leg_inset"]
    wood = dict(tile=(0.85, 0.20), collide=True)
    b.group("Table")

    # wooden frame of the top, flush with a white laminate panel (top face at exactly H)
    b.box("Table/rim_front", (x1 - rim, y0, H - th), (x1, y1, H), "wood", grain="y", **wood)
    b.box("Table/rim_back", (x0, y0, H - th), (x0 + rim, y1, H), "wood", grain="y", **wood)
    b.box("Table/rim_left", (x0 + rim, y0, H - th), (x1 - rim, y0 + rim, H), "wood", grain="x", **wood)
    b.box("Table/rim_right", (x0 + rim, y1 - rim, H - th), (x1 - rim, y1, H), "wood", grain="x", **wood)
    b.box("Table/top", (x0 + rim, y0 + rim, H - th), (x1 - rim, y1 - rim, H), "white_top", collide=True)

    lx = (x0 + inset, x1 - inset - leg)
    ly = (y0 + inset, y1 - inset - leg)
    rail = t["shelf_rail_bottom"]
    for i, ax in enumerate(lx):
        for j, ay in enumerate(ly):
            b.box(f"Table/leg_{i}{j}", (ax, ay, rail), (ax + leg, ay + leg, H - th), "wood", grain="z", **wood)

    az, sz = t["apron_bottom"], t["shelf_height"]
    for i, ax in enumerate((lx[0] + 0.015, lx[1] + leg - 0.040)):
        b.box(f"Table/apron_y{i}", (ax, ly[0] + leg, az), (ax + 0.025, ly[1], H - th), "wood", grain="y", **wood)
    for j, ay in enumerate((ly[0] + 0.015, ly[1] + leg - 0.040)):
        b.box(f"Table/apron_x{j}", (lx[0] + leg, ay, az), (lx[1], ay + 0.025, H - th), "wood", grain="x", **wood)

    # lower shelf: white board framed by a wooden rail with a rounded lip
    sx0, sx1, sy0, sy1 = lx[0], lx[1] + leg, ly[0], ly[1] + leg
    b.box("Table/shelf_board", (sx0 + 0.03, sy0 + 0.03, sz - 0.02), (sx1 - 0.03, sy1 - 0.03, sz), "white_top", collide=True)
    for name, lo, hi, g in (
        ("front", (sx1 - 0.03, sy0 - 0.02), (sx1 + 0.02, sy1 + 0.02), "y"),
        ("back", (sx0 - 0.02, sy0 - 0.02), (sx0 + 0.03, sy1 + 0.02), "y"),
        ("left", (sx0 + 0.03, sy0 - 0.02), (sx1 - 0.03, sy0 + 0.03), "x"),
        ("right", (sx0 + 0.03, sy1 - 0.03), (sx1 - 0.03, sy1 + 0.02), "x"),
    ):
        b.box(f"Table/shelf_lip_{name}", (*lo, sz - 0.025), (*hi, sz + 0.012), "wood", grain=g, **wood)
    for i, ax in enumerate((sx0 + 0.01, sx1 - 0.035)):
        b.box(f"Table/shelf_rail_y{i}", (ax, sy0, rail), (ax + 0.025, sy1, sz - 0.025), "wood", grain="y", **wood)
    for j, ay in enumerate((sy0 + 0.01, sy1 - 0.035)):
        b.box(f"Table/shelf_rail_x{j}", (sx0, ay, rail), (sx1, ay + 0.025, sz - 0.025), "wood", grain="x", **wood)

    # locking casters
    wr = t["caster_radius"]
    for i, ax in enumerate(lx):
        for j, ay in enumerate(ly):
            cx, cy = ax + leg / 2, ay + leg / 2
            p = f"Table/caster_{i}{j}"
            b.group(p)
            b.cbox(f"{p}/plate", (cx, cy, rail - 0.004), (0.085, 0.075, 0.008), "metal")
            for k, dy in enumerate((-0.028, 0.028)):
                b.cbox(f"{p}/fork_{k}", (cx + 0.012, cy + dy, (rail + wr) / 2), (0.045, 0.005, rail - wr), "metal")
            b.cylinder(f"{p}/tyre", (cx + 0.02, cy, wr), wr, 0.038, "orange", axis="Y", collide=True)
            b.cylinder(f"{p}/hub", (cx + 0.02, cy, wr), wr * 0.55, 0.040, "black_plastic", axis="Y")


# --------------------------------------------------------------- side table
def _side_table(b, cfg):
    boxes = side_table_boxes(cfg)
    if not boxes:
        return
    b.group("SideTable")
    for name, lo, hi, kind, grain in boxes:
        b.box(f"SideTable/{name}", lo, hi, f"side_{kind}", collide=True, tile=(0.50, 0.09), grain=grain)


# -------------------------------------------------------------------- props
def _table_props(b, cfg):
    p, H = cfg["props"], cfg["table"]["height"]
    b.group("TableProps")

    if p["monitor"]["enabled"]:
        (x, y), (w, h), z = p["monitor"]["xy"], p["monitor"]["size"], p["monitor"]["bottom_z"]
        b.group("TableProps/Monitor")
        b.cbox("TableProps/Monitor/foot", (x, y, H + 0.006), (0.17, 0.23, 0.012), "black_plastic", collide=True)
        b.cbox("TableProps/Monitor/neck", (x - 0.03, y, (H + z + 0.08) / 2), (0.025, 0.05, z + 0.08 - H), "black_plastic", collide=True)
        b.cbox("TableProps/Monitor/panel", (x, y, z + h / 2), (0.030, w, h), "black_plastic", collide=True)
        b.cbox("TableProps/Monitor/screen", (x + 0.0157, y, z + h / 2 + 0.006), (0.0015, w - 0.018, h - 0.030), "black_gloss")
        b.cbox("TableProps/Monitor/logo", (x + 0.0160, y, z + 0.011), (0.0012, 0.04, 0.006), "metal")

    if p["estop"]["enabled"]:
        x, y = p["estop"]["xy"]
        b.group("TableProps/EStop")
        b.cbox("TableProps/EStop/base", (x, y, H + 0.012), (0.075, 0.085, 0.024), "black_plastic", collide=True)
        b.cbox("TableProps/EStop/body", (x, y, H + 0.045), (0.075, 0.085, 0.042), "yellow", collide=True)
        b.cylinder("TableProps/EStop/collar", (x, y, H + 0.074), 0.022, 0.016, "black_plastic")
        b.cylinder("TableProps/EStop/button", (x, y, H + 0.098), 0.020, 0.032, "red", collide=True)

    if p["cables"]["enabled"]:
        b.group("TableProps/Cables")
        k = H + 0.006
        # Routed straight back behind the robot base, so the environment camera sees none of them
        b.cable("TableProps/Cables/power", [
            (-0.162, -0.035, H + 0.045), (-0.215, -0.040, H + 0.012), (-0.30, -0.045, k),
            (-0.40, -0.10, k), (-0.55, -0.20, k), (-0.68, -0.30, k), (-0.795, -0.33, k),
            (-0.815, -0.34, H - 0.06), (-0.78, -0.35, 0.55), (-0.62, -0.33, 0.31)], 0.0065, "cable_black")
        ex, ey = p["estop"]["xy"]
        b.cable("TableProps/Cables/estop_lead", coil(
            -0.52, -0.38, k, 0.065, 3,
            [(-0.162, 0.005, H + 0.040), (-0.22, 0.000, H + 0.008), (-0.34, -0.06, k), (-0.43, -0.24, k)],
            [(-0.46, -0.55, k), (ex + 0.05, ey + 0.12, k), (ex + 0.09, ey - 0.05, k), (ex, ey - 0.08, k),
             (ex, ey - 0.045, H + 0.014)]),
            0.0042, "cable_black")
        b.cable("TableProps/Cables/grey_coil", coil(
            -0.52, 0.19, k, 0.065, 4,
            [(-0.075, 0.104, H + 0.030), (-0.105, 0.085, H + 0.008), (-0.19, 0.035, k), (-0.34, 0.055, k)],
            [(-0.62, 0.26, k), (-0.74, 0.31, k)]), 0.0038, "cable_grey")


def _shelf_props(b, cfg):
    p, z = cfg["props"], cfg["table"]["shelf_height"]
    b.group("ShelfProps")

    if p["pc_tower"]["enabled"]:
        c = p["pc_tower"]
        L, W, Hh = c["size"]
        b.group("ShelfProps/PCTower", (*c["xy"], z), c["yaw_deg"])
        b.cbox("ShelfProps/PCTower/case", (0, 0, Hh / 2), (L, W, Hh), "black_plastic", collide=True)
        b.cbox("ShelfProps/PCTower/front", (L / 2 + 0.002, 0, Hh / 2), (0.004, W - 0.012, Hh - 0.012), "black_gloss")

    if p["control_box"]["enabled"]:
        c = p["control_box"]
        L, W, Hh = c["size"]
        b.group("ShelfProps/ControlBox", (*c["xy"], z))
        b.cbox("ShelfProps/ControlBox/case", (0, 0, Hh / 2), (L, W, Hh), "black_plastic", collide=True)
        b.cbox("ShelfProps/ControlBox/face", (L / 2 + 0.002, 0, Hh / 2), (0.004, W - 0.02, Hh - 0.02), "black_gloss")

    if p["keyboard"]["enabled"]:
        c = p["keyboard"]
        b.group("ShelfProps/Keyboard", (*c["xy"], z), c["yaw_deg"])
        b.cbox("ShelfProps/Keyboard/base", (0, 0, 0.011), (0.44, 0.13, 0.022), "black_plastic", collide=True)
        for i in range(15):
            for j in range(5):
                b.cbox(f"ShelfProps/Keyboard/key_{i:02d}_{j}", (-0.196 + i * 0.028, -0.046 + j * 0.023, 0.025),
                       (0.023, 0.018, 0.006), "grey_key")

    if p["mice"]["enabled"]:
        for i, (x, y) in enumerate(((0.07, -0.60), (-0.06, -0.47))):
            b.cbox(f"ShelfProps/mouse_{i}", (x, y, z + 0.016), (0.11, 0.062, 0.032), "black_gloss", collide=True)


# ---------------------------------------------------------------- furniture
def _chair(b, name, xy, yaw, seat_h):
    """Backrest sits on the local -X side."""
    path = f"Furniture/{name}"
    b.group(path, (*xy, 0.0), yaw)
    w, d, leg = 0.44, 0.42, 0.042
    b.cbox(f"{path}/seat", (0, 0, seat_h - 0.02), (d, w, 0.04), "dark_wood", collide=True)
    for i, x in enumerate((-d / 2 + leg / 2, d / 2 - leg / 2)):
        for j, y in enumerate((-w / 2 + leg / 2, w / 2 - leg / 2)):
            top = seat_h + 0.44 if i == 0 else seat_h - 0.04
            b.cbox(f"{path}/leg_{i}{j}", (x, y, top / 2), (leg, leg, top), "dark_wood", collide=True)
        b.cbox(f"{path}/brace_{i}", (x, 0, seat_h - 0.07), (0.022, w - 2 * leg, 0.06), "dark_wood")
    for k, dz in enumerate((0.22, 0.39)):
        b.cbox(f"{path}/back_{k}", (-d / 2 + leg / 2, 0, seat_h + dz), (0.022, w - 2 * leg, 0.065), "dark_wood", collide=True)


def _furniture(b, cfg):
    p, r = cfg["props"], cfg["room"]
    b.group("Furniture")
    if p["chairs"]["enabled"]:
        _chair(b, "chair_left", (-0.26, -2.37), 90.0, 0.35)
        _chair(b, "chair_right_a", (-0.30, 1.27), -90.0, 0.47)
        _chair(b, "chair_right_b", (0.36, 1.27), -90.0, 0.47)

    if p["cabinet"]["enabled"]:
        yw = r["left_wall_y"]
        x0, x1, y1, h = 0.04, 1.04, yw + 0.42, 0.85
        b.group("Furniture/Cabinet")
        b.box("Furniture/Cabinet/body", (x0, yw, 0), (x1, y1, h - 0.035), "dark_wood", collide=True)
        b.box("Furniture/Cabinet/top", (x0 - 0.02, yw, h - 0.035), (x1 + 0.02, y1 + 0.02, h), "dark_wood", collide=True)
        for i in range(2):
            a = x0 + 0.03 + i * 0.485
            b.box(f"Furniture/Cabinet/inlay_{i}", (a, y1, 0.07), (a + 0.455, y1 + 0.006, 0.74), "cabinet_inlay")
            b.box(f"Furniture/Cabinet/door_{i}", (a + 0.016, y1, 0.086), (a + 0.439, y1 + 0.010, 0.724), "dark_wood")
            hx = a + (0.40 if i == 0 else 0.05)
            b.box(f"Furniture/Cabinet/handle_{i}", (hx, y1 + 0.010, 0.46), (hx + 0.012, y1 + 0.032, 0.60), "metal")
        b.box("Furniture/Cabinet/pc", (0.45, yw + 0.03, h), (0.90, yw + 0.23, h + 0.40), "black_plastic", collide=True)

    d, yw = r["door"], r["right_wall_y"]
    b.group("Furniture/Door")
    x0, x1, h = d["x_min"], d["x_max"], d["height"]
    for name, lo, hi in (("post_a", (x0, 0.0), (x0 + 0.09, h)), ("post_b", (x1 - 0.09, 0.0), (x1, h)),
                         ("head", (x0, h), (x1, h + 0.10))):
        b.box(f"Furniture/Door/{name}", (lo[0], yw - 0.05, lo[1]), (hi[0], yw, hi[1]), "dark_wood", collide=True)
    b.box("Furniture/Door/leaf", (x0 + 0.09, yw - 0.02, 0.01), (x1 - 0.09, yw, h), "dark_wood", collide=True)
    b.cylinder("Furniture/Door/knob", (x0 + 0.17, yw - 0.05, 1.02), 0.022, 0.05, "metal", axis="Y")


def _wall_fittings(b, cfg):
    p, r = cfg["props"], cfg["room"]
    xb, sx = r["back_wall_x"], r["wall_steps"]["front_x"]
    b.group("Fittings")
    if p["wall_sockets"]["enabled"]:
        for i, (x, y) in enumerate(((xb, -1.61), (xb, 0.66), (sx, 1.385), (sx, -2.28))):
            b.cbox(f"Fittings/socket_{i}", (x + 0.006, y, 1.55), (0.012, 0.125, 0.082), "socket_white")
            b.cylinder(f"Fittings/socket_hole_{i}", (x + 0.013, y + 0.025, 1.55), 0.022, 0.003, "grey_key", axis="X")
        if p["cables"]["enabled"]:
            b.cable("Fittings/monitor_lead", [(xb + 0.02, -1.585, 1.55), (xb + 0.025, -1.55, 1.50), (xb + 0.02, -1.50, 1.15),
                                              (xb + 0.025, -1.40, 0.915), (-0.76, -1.15, 0.906), (-0.73, -1.05, 0.915)],
                    0.004, "cable_black")
    if p["water_pipes"]["enabled"]:
        top = r["height"]
        for i, y in enumerate((1.52, 1.65)):
            b.cylinder(f"Fittings/pipe_{i}", (sx + 0.035, y, (1.70 + top) / 2), 0.019, top - 1.70, "pipe_white", axis="Z", collide=True)
            b.cylinder(f"Fittings/valve_{i}", (sx + 0.035, y, 1.67), 0.026, 0.07, "metal", axis="Z", collide=True)
            b.cbox(f"Fittings/valve_handle_{i}", (sx + 0.075, y + 0.04, 1.68), (0.015, 0.10, 0.012), "red")


def _ceiling_lamps(b, cfg):
    """The visible lamps; the light they give is a RectLight of the same size at `pos` (added with the stage)."""
    b.group("CeilingLamps")
    for i, lamp in enumerate(cfg["lighting"]["ceiling_lights"]):
        (x, y, z), (length, width) = lamp["pos"], lamp["size"]
        b.cbox(f"CeilingLamps/housing_{i}", (x, y, z + 0.055), (length + 0.06, width + 0.04, 0.045), "white_frame")
        b.cbox(f"CeilingLamps/tube_{i}", (x, y, z + 0.019), (length, width * 0.6, 0.027), "lamp_tube")
