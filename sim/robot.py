"""Build the robot as USD: body, four driven wheels, one Xform per sensor frame.

Section 3.2 of the plan went through a URDF and the importer. This script writes the same robot
directly, because the robot's URDF is made of links without mass, which PhysX would give one. The
sensor poses still come only from that URDF (simconfig.sensor_poses).
"""

import math

import numpy as np
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade, Vt

import simconfig
import tyres
from stage import bind_physics, box_collider, physics_material, set_pose

ROOT = '/World/roberta'
BASE = f'{ROOT}/base_link'
WHEELS = {'front_left': (1, 1), 'rear_left': (-1, 1), 'rear_right': (-1, -1), 'front_right': (1, -1)}


def read_stl(path) -> np.ndarray:
    """Binary STL -> triangles [n, 3, 3]."""
    data = path.read_bytes()
    n = int.from_bytes(data[80:84], 'little')
    dtype = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(data, dtype, n, 84)['v'].copy()


def split_mesh(triangles, cfg, laser) -> dict:
    """The one mesh of the CAD export as body and wheels, without the lidar housing.

    The housing would hide the room from the simulated lidar, whose rays start inside it.
    """
    r = cfg['robot']
    c = triangles.mean(1)
    parts, rest = {}, np.ones(len(c), bool)
    for name, (sx, sy) in WHEELS.items():
        radius = np.hypot(c[:, 0] - sx * r['half_wheelbase'], c[:, 2] - r['wheel_radius'])
        mask = (radius < r['wheel_radius'] + 0.001) & (c[:, 1] * sy > 0.070)
        parts[name] = triangles[mask] - [sx * r['half_wheelbase'], sy * r['half_track'], r['wheel_radius']]
        rest &= ~mask
    housing = (np.hypot(c[:, 0] - laser[0], c[:, 1] - laser[1]) < 0.045) & (c[:, 2] > 0.1255)
    level = triangles[..., 2].max(1) > laser[2] - 0.004         # nothing else in the plane of the lidar
    parts['base_link'] = triangles[rest & ~housing & ~level]
    return parts


def triangle_mesh(stage, path, triangles, color):
    mesh = UsdGeom.Mesh.Define(stage, path)
    points, index = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(triangles), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(index.reshape(-1).astype(np.int32)))
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return mesh


def mass(prim, kg, inertia, center=(0, 0, 0)):
    m = UsdPhysics.MassAPI.Apply(prim)
    m.CreateMassAttr(kg)
    m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(c) for c in center]))
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(i) for i in inertia]))
    m.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))


def body(stage, path):
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)
    return prim


def build_robot(stage, cfg, world):
    r, m = cfg['robot'], cfg['motor']
    poses = simconfig.sensor_poses(cfg)
    x, y, yaw = world.start
    root = UsdGeom.Xform.Define(stage, ROOT).GetPrim()
    set_pose(root, simconfig.pose([x, y, 0.001], simconfig.rpy_matrix(0, 0, yaw)))
    UsdPhysics.ArticulationRootAPI.Apply(root)
    art = PhysxSchema.PhysxArticulationAPI.Apply(root)
    art.CreateEnabledSelfCollisionsAttr(False)
    art.CreateSolverPositionIterationCountAttr(16)
    art.CreateSolverVelocityIterationCountAttr(4)
    art.CreateSleepThresholdAttr(0.0)

    stl = simconfig.robot_repos() / 'feature_manager/src/feature_manager/web/models/roberta.stl'
    meshes = split_mesh(read_stl(stl), cfg, poses['laser'][:3, 3])
    base = body(stage, BASE)
    length, width = r['footprint']
    h = r['height'] - r['colliders'][0][4]
    kg = r['mass']
    mass(base, kg, [kg / 12 * (width ** 2 + h ** 2), kg / 12 * (length ** 2 + h ** 2),
                    kg / 12 * (length ** 2 + width ** 2)], r['center_of_mass'])
    triangle_mesh(stage, f'{BASE}/visual', meshes['base_link'], (0.35, 0.37, 0.40))
    things = physics_material(stage, '/World/Physics/body', 0.4, 0.3)
    for i, (x0, x1, y0, y1, z0, z1) in enumerate(r['colliders']):
        bind_physics(box_collider(stage, f'{BASE}/collider_{i}', (x1 - x0, y1 - y0, z1 - z0),
                                  ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)), things)
    for name, matrix in poses.items():
        set_pose(UsdGeom.Xform.Define(stage, f'{BASE}/{name}').GetPrim(), matrix)

    a, angle = cfg['antenna'], math.radians(cfg['antenna']['angle_deg'])
    foot = poses['laser'] @ [a['distance'] * math.cos(angle), a['distance'] * math.sin(angle), 0, 1]
    antenna = UsdGeom.Cylinder.Define(stage, f'{BASE}/antenna')
    antenna.CreateRadiusAttr(a['diameter'] / 2)
    antenna.CreateHeightAttr(a['z'][1] - a['z'][0])
    antenna.CreateDisplayColorAttr([Gf.Vec3f(a['color'])])
    set_pose(antenna.GetPrim(), simconfig.pose([foot[0], foot[1], sum(a['z']) / 2], np.eye(3)))

    # Without friction in PhysX: Drive applies the forces of sim/tyres.py instead
    tyre = physics_material(stage, '/World/Physics/tyre', 0.0, 0.0, combine='min')
    UsdGeom.Scope.Define(stage, f'{ROOT}/joints')
    radius, w = r['wheel_radius'], r['wheel_width']
    for name, (sx, sy) in WHEELS.items():
        center = (sx * r['half_wheelbase'], sy * r['half_track'], radius)
        wheel = body(stage, f'{ROOT}/{name}')
        PhysxSchema.PhysxContactReportAPI.Apply(wheel).CreateThresholdAttr(0.0)     # Drive reads the wheel loads
        set_pose(wheel, simconfig.pose(center, np.eye(3)))
        kg = r['wheel_mass']
        side = kg * (3 * radius ** 2 + w ** 2) / 12
        mass(wheel, kg, [side, kg * radius ** 2 / 2, side])
        triangle_mesh(stage, f'{ROOT}/{name}/visual', meshes[name], (0.06, 0.06, 0.06))
        shape = UsdGeom.Cylinder.Define(stage, f'{ROOT}/{name}/collider')
        shape.CreateRadiusAttr(radius)
        shape.CreateHeightAttr(w)
        shape.CreateAxisAttr('Y')
        shape.CreatePurposeAttr('guide')
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        bind_physics(shape.GetPrim(), tyre)

        joint = UsdPhysics.RevoluteJoint.Define(stage, f'{ROOT}/joints/{name}')
        joint.CreateBody0Rel().SetTargets([BASE])
        joint.CreateBody1Rel().SetTargets([f'{ROOT}/{name}'])
        joint.CreateAxisAttr('Y')
        joint.CreateLocalPos0Attr(Gf.Vec3f(*center))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'angular')
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(m['drive_damping'] * math.pi / 180)     # USD: per degree
        drive.CreateMaxForceAttr(m['max_torque'])
        drive.CreateTargetVelocityAttr(0.0)
    return poses


class Drive:
    """The running robot: motor targets, state, and the friction of the tyres in every physics step."""

    def __init__(self, cfg, world):
        # The numpy interface of PhysX: the prim classes of Isaac Sim cost several times as much per step
        from isaacsim.core.simulation_manager import SimulationManager
        import omni.physics.tensors as tensors
        import omni.usd
        SimulationManager.initialize_physics()
        r = cfg['robot']
        self.names, self.radius = list(WHEELS), r['wheel_radius']
        self.dt = 1.0 / cfg['rates']['physics']
        self.limit = cfg['motor']['rpm_limit'] * 2 * math.pi / 60
        self.sim = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
        self.sim.set_subspace_roots('/')
        self.art = self.sim.create_articulation_view(ROOT)
        self.base = self.sim.create_rigid_body_view(BASE)
        self.wheels = self.sim.create_rigid_body_view([f'{ROOT}/{n}' for n in self.names])
        self.contacts = self.sim.create_rigid_contact_view([f'{ROOT}/{n}' for n in self.names])
        for view in (self.wheels.prim_paths, self.contacts.sensor_paths):
            if [path.split('/')[-1] for path in view] != self.names:
                raise RuntimeError(f'Unexpected order of the wheels: {view}')
        order = [path.split('/')[-1] for path in self.art.dof_paths[0]]
        self.dofs = [order.index(n) for n in self.names]
        self.targets, self.one = np.zeros((1, len(order)), np.float32), np.zeros(1, np.int32)
        self.all = np.arange(4, dtype=np.int32)
        self.tyres = tyres.for_robot(cfg, world.floor, self.dt)
        self.loads, self.planar = np.zeros(4), np.zeros((4, 2))

    def set_targets(self, command):
        """{wheel name: rad/s}"""
        self.targets[0, self.dofs] = np.clip([command.get(n, 0.0) for n in self.names], -self.limit, self.limit)
        self.art.set_dof_velocity_targets(self.targets, self.one)

    def read(self):
        """Call after each physics step: reads the state and applies the tyre forces of the next step."""
        self.speeds = self.art.get_dof_velocities()[0, self.dofs]
        pose, velocity = self.base.get_transforms()[0], self.base.get_velocities()[0]
        x, y, z, w = (float(c) for c in pose[3:])
        rot = simconfig.quat_to_matrix(x, y, z, w)
        self.position, self.quat = pose[:3].copy(), (w, x, y, z)
        self.linear, self.angular = rot.T @ velocity[:3], rot.T @ velocity[3:]
        # Without friction, the contact force is the normal force. Upwards only: walls carry no weight
        contact = self.contacts.get_net_contact_forces(self.dt)
        self.loads = np.maximum(contact @ rot[:, 2], 0.0)
        if self.loads.all():
            # Four wide wheels under a rigid body: how the weight spreads is undefined, and PhysX picks any
            # solution, e.g. 6 and 15 N. Take the even one with the same total weight.
            self.loads = self.tyres.even_loads(self.loads.sum(), self.planar.sum(0))
        if self.loads.any():
            gravity = rot.T @ [0.0, 0.0, -9.81]
            self.planar = self.tyres.forces((self.linear[0], self.linear[1], self.angular[2]),
                                            self.speeds * self.radius, self.loads, gravity[:2])
            points = self.wheels.get_transforms()[:, :3] - self.radius * rot[:, 2]
            self.wheels.apply_forces_and_torques_at_position(
                (self.planar @ rot[:, :2].T).astype(np.float32), None, points.astype(np.float32), self.all, True)
