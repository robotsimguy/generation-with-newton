"""Build fixed-base Newton fixtures for intact joint components."""

from pathlib import Path
from pxr import Usd, UsdPhysics as P
import newton as nt
import warp as wp

wp.config.quiet = True
wp.init()
wp.set_device("cpu")


def groups(f):
    s = Usd.Stage.Open(str(f))
    components = []
    for p in s.Traverse(Usd.TraverseInstanceProxies()):
        if not p.IsA(P.Joint):
            continue
        j = P.Joint(p)
        rel = [getattr(j, "GetBody" + str(i) + "Rel")().GetTargets() for i in (0, 1)]
        nodes = {
            t
            for targets in rel
            for t in targets
            if s.GetPrimAtPath(t).HasAPI(P.RigidBodyAPI)
        }
        joints = {p.GetPath()}
        for x, y in list(components):
            if x & nodes:
                components.remove((x, y))
                nodes |= x
                joints |= y
        components.append((nodes, joints))
    return components


def build(f, nodes, joints, rootfix=True, loop=False):
    s = Usd.Stage.Open(str(f))
    s.SetEditTarget(s.GetSessionLayer())
    to_drop = []
    for p in s.Traverse():
        path = p.GetPath()
        if p.IsA(P.Joint):
            if path not in joints:
                to_drop.append(path)
        elif p.HasAPI(P.RigidBodyAPI) and path not in nodes:
            to_drop.append(path)
        elif "DeformableBodyAPI" in str(p.GetMetadata("apiSchemas")):
            to_drop.append(path)
        elif p.HasAPI(P.CollisionAPI) and not any(path.HasPrefix(t) for t in nodes):
            if not any(x.HasPrefix(path) for x in joints):
                to_drop.append(path)
    for path in sorted(to_drop, key=lambda x: len(str(x))):
        p = s.GetPrimAtPath(path)
        if p and p.IsActive():
            p.SetActive(False)
    parents = {
        t
        for jp in joints
        for t in P.Joint(s.GetPrimAtPath(jp)).GetBody1Rel().GetTargets()
    }
    roots = nodes - parents
    contains = any(
        p.HasAPI(P.ArticulationRootAPI)
        and any(t.HasPrefix(p.GetPath()) for t in nodes | joints)
        for p in s.Traverse()
    )
    fix = False
    if rootfix and not contains and (roots or len(joints) > 1):
        P.ArticulationRootAPI.Apply(s.GetPrimAtPath(sorted(roots or nodes)[0]))
        fix = True
    if loop:
        j = P.Joint(s.GetPrimAtPath(sorted(joints)[0]))
        j.CreateExcludeFromArticulationAttr(True)
    b = nt.ModelBuilder()
    b.add_usd(
        s,
        floating=False,
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        load_cameras=False,
        load_sites=False,
    )
    assert len(b.body_label) == len(nodes), (b.body_label, nodes)
    m = b.finalize(device="cpu")
    m.set_gravity((0.0, 0.0, 0.0))
    solver = nt.solvers.SolverMuJoCo(
        m,
        use_mujoco_cpu=True,
        iterations=60,
        cone="elliptic",
        integrator="implicitfast",
    )
    return s, m, solver, fix


if __name__ == "__main__":
    for f in sorted(Path().glob("[ABCD]/*/scene.usd")):
        for nodes, js in groups(f):
            try:
                s, m, sol, fix = build(f, nodes, js)
                mm = sol.mj_model
                print(
                    "JOINT",
                    f,
                    fix,
                    len(nodes),
                    len(js),
                    mm.nq,
                    mm.nv,
                    mm.neq,
                    m.joint_label[:4],
                    m.joint_dof_count,
                    [mm.joint(i).name for i in range(min(mm.njnt, 3))],
                    mm.jnt_range[:3].tolist(),
                    mm.qpos0[:3],
                    flush=True,
                )
            except Exception as e:
                print(
                    "ERR",
                    f,
                    str(sorted(js)[0]),
                    type(e).__name__,
                    str(e)[:190],
                    flush=True,
                )
