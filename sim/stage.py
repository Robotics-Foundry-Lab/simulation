"""Build a world of worlds.py as USD: floor, primitives with exact colliders, materials, light."""

import math

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

import simconfig
import textures


def set_pose(prim, matrix):
    """Pose of a prim relative to its parent from a 4x4 (column vectors)."""
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    w, qx, qy, qz = simconfig.matrix_to_quat(matrix)
    x.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in matrix[:3, 3]]))
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, qx, qy, qz))


def physics_material(stage, path, static, dynamic, restitution=0.0, combine='average'):
    prim = UsdShade.Material.Define(stage, path).GetPrim()
    m = UsdPhysics.MaterialAPI.Apply(prim)
    m.CreateStaticFrictionAttr(static)
    m.CreateDynamicFrictionAttr(dynamic)
    m.CreateRestitutionAttr(restitution)
    PhysxSchema.PhysxMaterialAPI.Apply(prim).CreateFrictionCombineModeAttr(combine)
    return UsdShade.Material(prim)


def bind_physics(prim, material):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        material, UsdShade.Tokens.weakerThanDescendants, 'physics')


class Looks:
    """One material per colour or texture."""

    def __init__(self, stage, folder):
        self.stage, self.folder, self.known = stage, folder, {}

    def get(self, color, texture=''):
        key = texture or tuple(round(c, 3) for c in color)
        if key in self.known:
            return self.known[key]
        path = f'/World/Looks/look_{len(self.known)}'
        material = UsdShade.Material.Define(self.stage, path)
        shader = UsdShade.Shader.Define(self.stage, f'{path}/shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.8)
        diffuse = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
        if texture:
            uv = UsdShade.Shader.Define(self.stage, f'{path}/uv')
            uv.CreateIdAttr('UsdPrimvarReader_float2')
            uv.CreateInput('varname', Sdf.ValueTypeNames.String).Set('st')
            image = UsdShade.Shader.Define(self.stage, f'{path}/image')
            image.CreateIdAttr('UsdUVTexture')
            file = textures.texture_file(texture, self.folder)
            image.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(file.as_posix())
            image.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
            image.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
            image.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(
                uv.CreateOutput('result', Sdf.ValueTypeNames.Float2))
            diffuse.ConnectToSource(image.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
        else:
            diffuse.Set(Gf.Vec3f(*color))
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        self.known[key] = material
        return material


def box_mesh(stage, path, size, uv_offset=(0.0, 0.0)):
    """Box with texture coordinates in meters, so textures have the same scale everywhere."""
    half = np.array(size) / 2
    points, uvs = [], []
    for axis in range(3):
        u, v = [(1, 2), (0, 2), (0, 1)][axis]
        for sign in (1, -1):
            corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
            if (sign > 0) == (axis == 1):               # counterclockwise seen from outside
                corners.reverse()
            for a, b in corners:
                p = np.zeros(3)
                p[axis], p[u], p[v] = sign * half[axis], a * half[u], b * half[v]
                points.append(p)
                uvs.append(((p[u] + half[u]) / textures.TILE_M + uv_offset[0],
                            (p[v] + half[v]) / textures.TILE_M + uv_offset[1]))
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(points, np.float32)))
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr(list(range(24)))
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateExtentAttr([Gf.Vec3f(*[float(-h) for h in half]), Gf.Vec3f(*[float(h) for h in half])])
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        'st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
        Vt.Vec2fArray.FromNumpy(np.array(uvs, np.float32)))
    return mesh


def box_collider(stage, path, size, center=(0, 0, 0)):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreatePurposeAttr('guide')                     # not rendered: camera and lidar see the mesh
    x = UsdGeom.Xformable(cube)
    x.AddTranslateOp().Set(Gf.Vec3d(*[float(c) for c in center]))
    x.AddScaleOp().Set(Gf.Vec3f(*[float(s) for s in size]))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def add_primitive(stage, parent, p, looks, material, index):
    path = f'{parent}/{p.name}'
    xform = UsdGeom.Xform.Define(stage, path)
    set_pose(xform.GetPrim(), simconfig.pose(p.center, simconfig.rpy_matrix(0, p.pitch, p.yaw)))
    look = looks.get(p.color, p.texture)
    if p.kind == 'box':
        visual = box_mesh(stage, f'{path}/visual', p.size, (0.37 * index % 1, 0.61 * index % 1)).GetPrim()
        collider = box_collider(stage, f'{path}/collider', p.size)
    else:
        cylinder = UsdGeom.Cylinder.Define(stage, f'{path}/visual')
        cylinder.CreateRadiusAttr(p.size[0] / 2)
        cylinder.CreateHeightAttr(p.size[2])
        cylinder.CreateAxisAttr('Z')
        cylinder.CreateExtentAttr([Gf.Vec3f(-p.size[0] / 2, -p.size[0] / 2, -p.size[2] / 2),
                                   Gf.Vec3f(p.size[0] / 2, p.size[0] / 2, p.size[2] / 2)])
        visual = collider = cylinder.GetPrim()
        UsdPhysics.CollisionAPI.Apply(collider)
    UsdShade.MaterialBindingAPI.Apply(visual).Bind(look)
    bind_physics(collider, material)


def add_environment(stage, file):
    """One of NVIDIA's environments. It has its own look, colliders and lights; the floor is at z = 0."""
    if not file.is_file():
        raise FileNotFoundError(f'{file} is missing: python tools/get_environment.py {file.parent.name}')
    path = '/World/environment'
    UsdGeom.Xform.Define(stage, path).GetPrim().GetReferences().AddReference(file.as_posix())
    # The wheels need the friction of our own plane, and only one plane at the same height
    for prim in stage.GetPrimAtPath(path).GetChildren():
        if prim.GetName() == 'GroundPlane':
            prim.SetActive(False)


def build_world(stage, world, cfg, texture_folder, environments=None):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    looks = Looks(stage, texture_folder)
    floor = cfg['floors'][world.floor]
    grip = physics_material(stage, '/World/Physics/floor', floor['friction'], floor['friction'])
    other = physics_material(stage, '/World/Physics/things', 0.5, 0.4)

    path, size = '/World/floor', (*world.size, 0.1)
    set_pose(UsdGeom.Xform.Define(stage, path).GetPrim(), simconfig.pose([0, 0, -0.05], np.eye(3)))
    if not world.usd:
        visual = box_mesh(stage, f'{path}/visual', size).GetPrim()
        UsdShade.MaterialBindingAPI.Apply(visual).Bind(looks.get((0.5, 0.5, 0.5), world.floor_texture))
    # An endless plane: turning wheels (exact cylinders) sank into a box collider
    plane = UsdGeom.Plane.Define(stage, f'{path}/collider')
    plane.CreateAxisAttr('Z')
    plane.CreatePurposeAttr('guide')
    set_pose(plane.GetPrim(), simconfig.pose([0, 0, size[2] / 2], np.eye(3)))
    UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    bind_physics(plane.GetPrim(), grip)

    UsdGeom.Xform.Define(stage, '/World/things')
    for i, p in enumerate(world.prims):
        add_primitive(stage, '/World/things', p, looks, grip if p.ramp else other, i)

    if world.usd:
        add_environment(stage, environments / world.usd)
        return
    dome = UsdLux.DomeLight.Define(stage, '/World/Lights/dome')
    dome.CreateIntensityAttr(600.0)
    sun = UsdLux.DistantLight.Define(stage, '/World/Lights/sun')
    sun.CreateIntensityAttr(900.0)
    sun.CreateAngleAttr(3.0)
    set_pose(sun.GetPrim(), simconfig.pose([0, 0, 5], simconfig.rpy_matrix(math.radians(35), math.radians(20), 0)))
