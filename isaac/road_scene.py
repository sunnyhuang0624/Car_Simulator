"""Builds the road scene in USD: asphalt, lane markings, grass, trees, lights, cars.

Visual only (no physics): the ego and traffic are moved kinematically by road_sim.py.
"""
import math
import random
from typing import List, Tuple

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt

from carsim.road import Road

DASH, GAP = 3.0, 9.0        # m (US: 10 ft dashes, 30 ft gaps)
LINE_W = 0.15


def material(stage, path: str, rgb, roughness: float = 0.7, metallic: float = 0.):
  mat = UsdShade.Material.Define(stage, path)
  shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
  shader.CreateIdAttr("UsdPreviewSurface")
  shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
  shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
  shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
  mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
  return mat


def bind(prim, mat):
  UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def _strip_mesh(stage, path: str, road: Road, d_left: float, d_right: float, z: float,
                s_ranges: List[Tuple[float, float]], step: float = 1.0):
  """Mesh following the road between lateral offsets d_right..d_left over the given s ranges."""
  pts, counts, idx = [], [], []
  for s0, s1 in s_ranges:
    n = max(1, int(math.ceil((s1 - s0) / step)))
    base = len(pts)
    for k in range(n + 1):
      s = s0 + (s1 - s0) * k / n
      xl, yl, _ = road.pose(s, d_left)
      xr, yr, _ = road.pose(s, d_right)
      pts += [Gf.Vec3f(xr, yr, z), Gf.Vec3f(xl, yl, z)]
    for k in range(n):
      a = base + 2 * k
      counts.append(4)
      idx += [a, a + 2, a + 3, a + 1]
  mesh = UsdGeom.Mesh.Define(stage, path)
  mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
  mesh.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
  mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
  mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(0, 0, 1)] * len(pts)))
  mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
  mesh.CreateDoubleSidedAttr(True)
  return mesh


def build_road(stage, road: Road, root: str = "/World/Road"):
  UsdGeom.Xform.Define(stage, root)
  asphalt = material(stage, f"{root}/Looks/asphalt", (0.09, 0.09, 0.10), roughness=0.9)
  white = material(stage, f"{root}/Looks/white", (0.85, 0.85, 0.85), roughness=0.5)
  yellow = material(stage, f"{root}/Looks/yellow", (0.85, 0.65, 0.05), roughness=0.5)
  grass = material(stage, f"{root}/Looks/grass", (0.16, 0.30, 0.10), roughness=1.0)
  shoulder_c = material(stage, f"{root}/Looks/shoulder", (0.22, 0.21, 0.20), roughness=1.0)

  L, hw = road.length, road.half_width
  full = [(0., L)]
  bind(_strip_mesh(stage, f"{root}/asphalt", road, hw + 0.6, -hw - 0.6, 0.0, full).GetPrim(), asphalt)
  bind(_strip_mesh(stage, f"{root}/shoulder_l", road, hw + 3.0, hw + 0.6, -0.01, full).GetPrim(), shoulder_c)
  bind(_strip_mesh(stage, f"{root}/shoulder_r", road, -hw - 0.6, -hw - 3.0, -0.01, full).GetPrim(), shoulder_c)

  # solid edge lines (yellow on the left like a divided highway, white on the right)
  bind(_strip_mesh(stage, f"{root}/edge_l", road, hw + LINE_W / 2, hw - LINE_W / 2, 0.01, full).GetPrim(), yellow)
  bind(_strip_mesh(stage, f"{root}/edge_r", road, -hw + LINE_W / 2, -hw - LINE_W / 2, 0.01, full).GetPrim(), white)
  # dashed lane lines
  dashes = [(s, s + DASH) for s in [i * (DASH + GAP) for i in range(int(L // (DASH + GAP)))]]
  for k in range(1, road.num_lanes):
    d = -hw + k * road.lane_width
    bind(_strip_mesh(stage, f"{root}/lane_{k}", road, d + LINE_W / 2, d - LINE_W / 2, 0.01, dashes,
                     step=DASH).GetPrim(), white)

  # grass: one big plane under everything
  xs, ys = road.x, road.y
  cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
  half = max(max(xs) - min(xs), max(ys) - min(ys)) / 2 + 400.
  g = UsdGeom.Mesh.Define(stage, f"{root}/grass")
  g.CreatePointsAttr([Gf.Vec3f(cx - half, cy - half, -0.05), Gf.Vec3f(cx + half, cy - half, -0.05),
                      Gf.Vec3f(cx + half, cy + half, -0.05), Gf.Vec3f(cx - half, cy + half, -0.05)])
  g.CreateFaceVertexCountsAttr([4])
  g.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
  bind(g.GetPrim(), grass)


def build_scenery(stage, road: Road, root: str = "/World/Scenery", spacing: float = 18., seed: int = 0):
  """Trees and poles along both sides: gives the camera (and openpilot's model) texture and motion."""
  rng = random.Random(seed)
  UsdGeom.Xform.Define(stage, root)
  bark = material(stage, f"{root}/Looks/bark", (0.25, 0.16, 0.08))
  leaves = material(stage, f"{root}/Looks/leaves", (0.08, 0.28, 0.08))
  metal = material(stage, f"{root}/Looks/metal", (0.6, 0.6, 0.62), roughness=0.4, metallic=0.6)

  inst = UsdGeom.PointInstancer.Define(stage, f"{root}/trees")
  proto_root = f"{root}/trees/prototypes"
  UsdGeom.Scope.Define(stage, proto_root)
  tree = UsdGeom.Xform.Define(stage, f"{proto_root}/tree")
  trunk = UsdGeom.Cylinder.Define(stage, f"{proto_root}/tree/trunk")
  trunk.CreateRadiusAttr(0.2)
  trunk.CreateHeightAttr(3.0)
  trunk.AddTranslateOp().Set(Gf.Vec3d(0, 0, 1.5))
  bind(trunk.GetPrim(), bark)
  crown = UsdGeom.Cone.Define(stage, f"{proto_root}/tree/crown")
  crown.CreateRadiusAttr(1.8)
  crown.CreateHeightAttr(5.0)
  crown.AddTranslateOp().Set(Gf.Vec3d(0, 0, 5.0))
  bind(crown.GetPrim(), leaves)
  pole = UsdGeom.Xform.Define(stage, f"{proto_root}/pole")
  shaft = UsdGeom.Cylinder.Define(stage, f"{proto_root}/pole/shaft")
  shaft.CreateRadiusAttr(0.08)
  shaft.CreateHeightAttr(8.0)
  shaft.AddTranslateOp().Set(Gf.Vec3d(0, 0, 4.0))
  bind(shaft.GetPrim(), metal)
  inst.CreatePrototypesRel().SetTargets([tree.GetPath(), pole.GetPath()])

  pos, proto, scales = [], [], []
  s = 0.
  while s < road.length:
    for side in (1, -1):
      if rng.random() < 0.85:
        d = side * (road.half_width + rng.uniform(8., 25.))
        x, y, _ = road.pose(s + rng.uniform(-4, 4), d)
        pos.append(Gf.Vec3f(x, y, 0.))
        proto.append(0)
        k = rng.uniform(0.7, 1.4)
        scales.append(Gf.Vec3f(k, k, k))
    if int(s / spacing) % 3 == 0:  # light poles on the right shoulder
      x, y, _ = road.pose(s, -road.half_width - 3.5)
      pos.append(Gf.Vec3f(x, y, 0.))
      proto.append(1)
      scales.append(Gf.Vec3f(1, 1, 1))
    s += spacing
  inst.CreatePositionsAttr(Vt.Vec3fArray(pos))
  inst.CreateProtoIndicesAttr(Vt.IntArray(proto))
  inst.CreateScalesAttr(Vt.Vec3fArray(scales))


def add_lighting(stage, root: str = "/World/Lights"):
  UsdGeom.Xform.Define(stage, root)
  sun = UsdLux.DistantLight.Define(stage, f"{root}/sun")
  sun.CreateIntensityAttr(3000.)
  sun.CreateAngleAttr(0.53)
  UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-50., 15., 30.))
  sky = UsdLux.DomeLight.Define(stage, f"{root}/sky")
  sky.CreateIntensityAttr(900.)
  sky.CreateColorAttr(Gf.Vec3f(0.65, 0.78, 1.0))


class CarModel:
  """Box-style car: body, cabin, windows, wheels, tail lights. Origin = ground under the car centre."""

  def __init__(self, stage, path: str, color, length: float = 4.6, width: float = 1.8, hood_top: float = 0.945,
               matte: bool = False):
    self.xf = UsdGeom.Xform.Define(stage, path)
    self.translate = self.xf.AddTranslateOp()
    self.rotate = self.xf.AddRotateZOp()
    looks = f"{path}/Looks"
    # matte for the ego car: a glossy hood mirrors the sky into the windshield camera as a bright
    # blob, which the driving model sees (real cars have far less glare from the camera's angle)
    paint = (material(stage, f"{looks}/paint", color, roughness=1.0, metallic=0.) if matte else
             material(stage, f"{looks}/paint", color, roughness=0.35, metallic=0.3))
    glass = material(stage, f"{looks}/glass", (0.05, 0.07, 0.09), roughness=0.1)
    tyre = material(stage, f"{looks}/tyre", (0.03, 0.03, 0.03), roughness=0.9)
    red = material(stage, f"{looks}/tail", (0.8, 0.02, 0.02), roughness=0.3)

    def box(name, size, center, mat):
      c = UsdGeom.Cube.Define(stage, f"{path}/{name}")
      c.CreateSizeAttr(1.0)
      c.AddTranslateOp().Set(Gf.Vec3d(*center))
      c.AddScaleOp().Set(Gf.Vec3f(*size))
      bind(c.GetPrim(), mat)

    # rear body up to the windshield, then the hood (lower for the ego so it doesn't fill the camera)
    rear_len = length / 2 + 0.62
    box("body", (rear_len, width, 0.65), (0.62 - rear_len / 2, 0, 0.62), paint)
    front_len = length / 2 - 0.62
    box("hood", (front_len, width, hood_top - 0.295), (0.62 + front_len / 2, 0, (hood_top + 0.295) / 2), paint)
    box("cabin", (2.2, width * 0.9, 0.55), (-0.5, 0, 1.22), paint)
    box("windshield", (0.05, width * 0.86, 0.45), (0.62, 0, 1.22), glass)
    box("rear_window", (0.05, width * 0.86, 0.45), (-1.62, 0, 1.22), glass)
    box("side_windows", (1.9, width * 0.92, 0.38), (-0.5, 0, 1.24), glass)
    for k, y in enumerate((0.6, -0.6)):
      box(f"tail_{k}", (0.04, 0.35, 0.12), (-length / 2 - 0.01, y, 0.78), red)
    for k, (x, y) in enumerate(((1.35, 0.8), (1.35, -0.8), (-1.35, 0.8), (-1.35, -0.8))):
      w = UsdGeom.Cylinder.Define(stage, f"{path}/wheel_{k}")
      w.CreateRadiusAttr(0.32)
      w.CreateHeightAttr(0.22)
      w.CreateAxisAttr("Y")
      w.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.32))
      bind(w.GetPrim(), tyre)

  def set_pose(self, x: float, y: float, yaw: float):
    self.translate.Set(Gf.Vec3d(x, y, 0.))
    self.rotate.Set(math.degrees(yaw))
