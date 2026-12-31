"""Newton CPU bench. Launch from the directory containing A, B, C and D."""

from pathlib import Path
import numpy as np
import warp as wp
import newton as nt
import mujoco as mj
import trimesh
from pxr import Usd, UsdPhysics as P, UsdGeom
from scipy.spatial.transform import Rotation as R
from xml.etree import ElementTree as ET

wp.config.quiet = True
wp.init()
wp.set_device("cpu")
HERE = Path(__file__).resolve().parent
HAND = HERE / "hand"
TARGETS = {
    "flower": {
        "flower": [
            "stem_a",
            "SilkFlower01",
            "Flower1_Stem0 Flower1_Stem1 Flower1_Stem2 Flower1_Stem3 Flower1_Bloom",
            "Bloom_01",
        ],
        "band": ["bands", "BindingLoop01", "Elastic_00", "Band_01"],
        "tray": ["tray", "IndigoTray", "NavyTub", "BlueTub"],
    },
    "desk": {
        "earbud": ["budA", "EarbudL", "Earbud_0", "Earbud1"],
        "pack": ["charger", "BatteryPack", "MagneticPack", "PowerBank"],
        "case": [
            "cradle_·_Case_base cradle_·_Lid_hinge",
            "EarbudCase CaseLid",
            "ChargingCase HingedLid",
            "EarbudCase EarbudLid",
        ],
    },
    "bike": {
        "driver": [
            "screwdriver_01_obj_00",
            "SocketDriver",
            "SocketDriver",
            "PhillipsDriver",
        ],
        "wrench": [
            "wrench_01_obj_00",
            "OffsetWrench",
            "CombinationSpanner",
            "CombinationSpanner",
        ],
        "pliers": [
            "fixed_half moving_half",
            "PlierJawA PlierJawB",
            "Pliers_0 Pliers_2",
            "fixed_half moving_half",
        ],
    },
}


def extract(a, n, k, allow_root=True):
    s = Usd.Stage.Open(str(Path(a) / n / "scene.usd"))
    assert UsdGeom.GetStageMetersPerUnit(s) == 1 and UsdGeom.GetStageUpAxis(s) == "Z"
    names = TARGETS[n][k]["ABCD".index(a)].split()
    ps = list(s.Traverse(Usd.TraverseInstanceProxies()))
    roots = [
        p.GetPath() for p in ps if p.GetName() in names and p.HasAPI(P.RigidBodyAPI)
    ]
    if a == "A" and n == "flower" and k != "tray":
        defs = [
            p
            for p in ps
            if "/" + names[0] + "/" in str(p.GetPath())
            and "DeformableBodyAPI" in str(p.GetMetadata("apiSchemas"))
        ]
        assert defs
        raise ValueError("deformable outside rigid solver: " + str(defs[0].GetPath()))
    assert len(roots) == len(names), (names, roots)
    ignore = []
    joints = []
    shapes = []
    for p in ps:
        path = p.GetPath()
        if p.IsA(P.Joint):
            targets = [
                t
                for j in (0, 1)
                for t in p.GetRelationship(f"physics:body{j}").GetTargets()
            ]
            if any(t in roots for t in targets):
                assert len(targets) == 2 and set(targets) <= set(roots)
                joints.append(path)
            else:
                ignore.append(str(path))
        elif p.HasAPI(P.RigidBodyAPI) and path not in roots:
            ignore.append(str(path))
        elif p.HasAPI(P.CollisionAPI):
            if not any(path.HasPrefix(x) for x in roots):
                ignore.append(str(path))
            elif P.CollisionAPI(p).GetCollisionEnabledAttr().Get():
                shapes.append(str(path))
    assert len(joints) == len(roots) - 1
    b = nt.ModelBuilder()
    s.SetEditTarget(s.GetSessionLayer())
    for path in sorted(ignore, key=len):
        p = s.GetPrimAtPath(path)
        if p and p.IsActive():
            p.SetActive(False)
    adapted = False
    if (
        allow_root
        and joints
        and not any(
            p.HasAPI(P.ArticulationRootAPI)
            and p.IsActive()
            and any(r.HasPrefix(p.GetPath()) for r in roots)
            for p in s.Traverse()
        )
    ):
        P.ArticulationRootAPI.Apply(s.GetPrimAtPath(roots[0]))
        adapted = True
    b.add_usd(
        s,
        floating=True,
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        load_cameras=False,
        load_sites=False,
    )
    assert len(b.body_label) == len(roots), (b.body_label, roots)
    info = dict(
        adapted=adapted,
        paths=list(map(str, roots)),
        usd_shapes=len(shapes),
        usd_joints=len(joints),
        usd_mass=[P.MassAPI(s.GetPrimAtPath(x)).GetMassAttr().Get() for x in roots],
        bodies=list(b.body_label),
        mass=list(map(float, b.body_mass)),
        shapes=len(b.shape_body),
        mu=sorted(set(map(float, b.shape_material_mu))),
    )
    return b, info


def xf(x, y, z, q=(0.0, 0.0, 0.0, 1.0)):
    return wp.transform(wp.vec3(x, y, z), wp.quat(*q))


def hand(b):
    cfg = b.ShapeConfig(density=0.0, mu=1.0)

    def mesh(file):
        t = trimesh.load(str(HAND / file), force="mesh").convex_hull
        return nt.Mesh(
            np.asarray(t.vertices, dtype=np.float32),
            np.asarray(t.faces.flatten(), dtype=np.int32),
        )

    def link(name, m, diag):
        return b.add_link(
            label=name,
            mass=m,
            inertia=wp.mat33(*np.diag(diag).flatten().tolist()),
            lock_inertia=True,
        )

    h = link("panda_hand", 0.73, [0.001, 0.0025, 0.0017])
    b.add_shape_convex_hull(
        h, mesh=mesh("hand.stl"), cfg=cfg, xform=xf(0, 0, 0, (1.0, 0.0, 0.0, 0.0))
    )
    js = [
        b.add_joint_prismatic(
            -1,
            h,
            axis=nt.Axis.Z,
            limit_lower=0.07,
            limit_upper=0.8,
            armature=0.05,
            label="lift",
        )
    ]
    finger = mesh("finger_0.obj")
    pads = ET.parse(HAND / "hand.xml").findall(
        ".//default[@class='collision']/default/geom"
    )
    assert len(pads) == 5
    for sign, name in ((1, "left"), (-1, "right")):
        i = link(name + "_finger", 0.015, [2.375e-6, 2.375e-6, 7.5e-7])
        js.append(
            b.add_joint_prismatic(
                h,
                i,
                axis=wp.vec3(0.0, float(sign), 0.0),
                parent_xform=xf(0, 0, -0.0584),
                limit_lower=0.0,
                limit_upper=0.04,
                armature=0.1,
                label=name,
            )
        )
        b.add_shape_convex_hull(
            i,
            mesh=finger,
            cfg=cfg,
            xform=xf(
                0, 0, 0, (0.0, 1.0, 0.0, 0.0) if sign == 1 else (1.0, 0.0, 0.0, 0.0)
            ),
        )
        for pad in pads:
            x, y, z = map(float, pad.get("pos").split())
            hx, hy, hz = map(float, pad.get("size").split())
            b.add_shape_box(
                i, xform=xf(-sign * x, sign * y, -z), hx=hx, hy=hy, hz=hz, cfg=cfg
            )
    b.add_articulation(js)
    b.joint_q[-3:] = [0.38, 0.04, 0.04]
    b.add_ground_plane()


def make(a, n, k):
    b, info = extract(a, n, k)
    hand(b)
    m = b.finalize(device="cpu")
    sol = nt.solvers.SolverMuJoCo(
        m,
        use_mujoco_cpu=True,
        iterations=60,
        cone="elliptic",
        impratio=10,
        integrator="implicitfast",
    )
    return m, sol, info


def samples(mm, d):
    out = []
    for g in range(mm.ngeom):
        b = mm.geom_bodyid[g]
        if b == 0 or b >= mm.nbody - 3:
            continue
        x, y, z = mm.geom_size[g]
        t = mm.geom_type[g]
        if t == mj.mjtGeom.mjGEOM_MESH:
            mid = mm.geom_dataid[g]
            start = mm.mesh_vertadr[mid]
            pts = mm.mesh_vert[start : start + mm.mesh_vertnum[mid]]
        elif t == mj.mjtGeom.mjGEOM_BOX:
            pts = np.array(
                [[a, b, c] for a in (-x, 0, x) for b in (-y, 0, y) for c in (-z, 0, z)]
            )
        elif t == mj.mjtGeom.mjGEOM_CYLINDER:
            pts = np.array(
                [
                    [x * np.cos(a), x * np.sin(a), v]
                    for a in np.arange(24) * np.pi / 12
                    for v in (-y, 0, y)
                ]
            )
        else:
            sphere = trimesh.creation.icosphere(subdivisions=2, radius=x).vertices
            if t == mj.mjtGeom.mjGEOM_CAPSULE:
                pts = np.vstack([sphere + [0, 0, v] for v in (-y, y)])
            else:
                assert t == mj.mjtGeom.mjGEOM_SPHERE
                pts = sphere
        out.append(pts @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return np.vstack(out)


def mid(p):
    return (p.min(0) + p.max(0)) / 2


def smooth(t):
    u = max(0, min(1, t))
    return u * u * (3 - 2 * u)


def configure(mm):
    # Standardize solver contact stiffness and remove the inactive reporting band.
    mm.geom_gap[:] = 0
    mm.geom_solref[:] = [0.004, 1.0]
    mm.geom_solimp[:, :3] = [0.95, 0.99, 0.0005]
    mm.opt.timestep = 0.001


def pose(mm, d, k):
    mj.mj_forward(mm, d)
    p = samples(mm, d)
    # Broad face down. Keep open tray upright.
    if k == "tray":
        w, v = np.linalg.eigh(np.cov(p[:, :2].T))
        x = np.r_[v[:, -1], 0.0]
        z = np.array([0.0, 0.0, 1.0])
    else:
        w, v = np.linalg.eigh(np.cov(p.T))
        x = v[:, -1]
        z = v[:, 0]
        if z[2] < 0:
            z = -z
    if x[np.argmax(abs(x))] < 0:
        x = -x
    mat = np.array([x, np.cross(z, x), z])
    q = d.qpos.copy()
    q[3:7] = np.roll(
        (R.from_matrix(mat) * R.from_quat(np.roll(q[3:7], -1))).as_quat(), 1
    )
    q[:3] = mat @ q[:3]
    cloud = p @ mat.T
    center = mid(cloud)
    center[2] = cloud[:, 2].min() - 0.002
    q[:3] -= center
    q[-3:] = [0.39, 0.04, 0.04]
    return q


def state(m, q):
    st = m.state()
    q = q.copy()
    q[3:7] = np.roll(q[3:7], -1)
    st.joint_q.assign(q.astype("f"))
    st.joint_qd.zero_()
    nt.eval_fk(m, st.joint_q, st.joint_qd, st)
    return st


def reset(m, sol, q):
    d = sol.mj_data
    mm = sol.mj_model
    mj.mj_resetData(mm, d)
    d.qpos[:] = q
    mj.mj_forward(mm, d)
    return state(m, q), m.state(), m.control()


def drive(sol, s, s1, c, z, closing):
    # Vertical servo carries the hand. Independent symmetric force-limited slides.
    d = sol.mj_data
    f = c.joint_f.numpy()
    f[-3] = np.clip(0.76 * 9.81 + 20000 * (z - d.qpos[-3]) - 240 * d.qvel[-3], -90, 90)
    f[-2:] = np.clip(
        (0.04 * (1 - closing) - d.qpos[-2:]) * 2400 - 32 * d.qvel[-2:], -9, 9
    )
    sol.step(s, s1, c, None, 0.001)


def settle(m, sol, k):
    d = sol.mj_data
    mm = sol.mj_model
    configure(mm)
    assert mm.jnt_type[0] == 0 and (mm.jnt_type[-3:] == 2).all()
    q = pose(mm, d, k)
    s, s1, c = reset(m, sol, q)
    for j in range(450):
        drive(sol, s, s1, c, 0.39, 0)
        s, s1 = s1, s
    mj.mj_forward(mm, d)
    p = samples(mm, d)
    q = d.qpos.copy()
    center = mid(p)
    if k == "tray":
        center[1] = p[:, 1].min() + 0.002
    height = max(0.0097, p[:, 2].max() - 0.010)
    if k == "flower":
        height = 0.012
    # Pad extends 8.5 mm below centre. Finger housing must clear the table.
    q[:2] -= center[:2]
    q[-3:] = [0.1029 + height + 0.065, 0.04, 0.04]
    return q, height, np.ptp(p, axis=0)


def trial(m, sol, q, height, offset, rec=None, open_control=False):
    mm, d = sol.mj_model, sol.mj_data
    q = q.copy()
    q[1] += offset * 0.001
    s, s1, c = reset(m, sol, q)
    firsthand = mm.nbody - 3
    base = d.subtree_com[1, 2]
    history = []
    start = d.qpos[-3]
    invalid = False
    depth = 0
    for j in range(3000):
        t = j * 0.001
        z = (
            start
            - 0.065 * smooth((t - 0.15) / 0.45)
            + 0.085 * smooth((t - 1.05) / 0.55)
        )
        closing = smooth((t - 0.65) / 0.32) - smooth((t - 2.3) / 0.24)
        drive(sol, s, s1, c, z, 0 if open_control else closing)
        s, s1 = s1, s
        if j % 10:
            continue
        mj.mj_forward(mm, d)
        if not np.isfinite(d.qpos).all() or np.any(d.warning.number):
            invalid = True
        left = right = table = 0.0
        min_dist = 0.0
        for ct in d.contact:
            if ct.efc_address < 0:
                continue
            a, b = sorted(mm.geom_bodyid[ct.geom])
            force = d.efc_force[ct.efc_address]
            if a == 0 and b < firsthand:
                table += force
            if 0 < a < firsthand and b > firsthand:
                if b == firsthand + 1:
                    left += force
                if b == firsthand + 2:
                    right += force
                min_dist = min(min_dist, ct.dist)
        depth = min(depth, min_dist)
        lift = (d.subtree_com[1, 2] - base) * 1000
        row = [
            round(t, 3),
            lift,
            left,
            right,
            table,
            d.qpos[-2:].sum() * 1000,
            min_dist * 1000,
            d.qpos[-3] * 1000,
        ]
        history.append(row)
        if rec and j % 50 == 0:
            rec(d, row)
    h = np.array(history)
    hold = h[170:230]
    release = h[275:]
    both = (hold[:, 2:4] > 0.001).all(axis=1)
    good = (hold[:, 1] >= 50) & both & (hold[:, 4] < 0.001)
    landed = (
        (release[:, 4] > 0.001)
        & (release[:, 2:4] < 0.001).all(axis=1)
        & (release[:, 1] < 20)
    )
    stable = good.all() and (landed.mean() >= 0.8) and not invalid and depth >= -0.002
    reason = (
        "pass"
        if stable
        else "unstable"
        if invalid
        else "penetration"
        if depth < -0.002
        else "no sustained pinch"
        if not both.all()
        else "insufficient lift"
        if not good.all()
        else "release failed"
    )
    return dict(
        offset_mm=offset,
        status=reason,
        peak_mm=round(float(h[:230, 1].max()), 2),
        hold_min_mm=round(float(hold[:, 1].min()), 2),
        bilateral_samples=int(both.sum()),
        unsupported_lift_samples=int(good.sum()),
        landed_samples=int(landed.sum()),
        penetration_mm=round(float(-1000 * depth), 3),
    ), h
