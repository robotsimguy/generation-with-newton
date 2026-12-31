"""Measure one frozen desk candidate using a common Newton physics fixture."""

import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import warnings

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "fixtures"))
import bench
import measure
from bench import mj, np, nt, Usd
from pxr import Sdf, UsdGeom as G, UsdPhysics as P, UsdShade as H, UsdUtils


def csv_rows(path):
    if not path.is_file():
        return []
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, default=float) + "\n")


def save_rows(path, rows):
    if not rows:
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def children(stage, roots):
    seen = set()
    for root in roots:
        prim = stage.GetPrimAtPath(root)
        if not prim or not prim.IsActive():
            continue
        for child in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
            if child.GetPath() not in seen:
                seen.add(child.GetPath())
                yield child


def joint_targets(prim):
    joint = P.Joint(prim)
    return set(joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets())


def is_soft(prim):
    return "DeformableBodyAPI" in str(prim.GetMetadata("apiSchemas"))


def add_stage(builder, stage, **kwargs):
    return builder.add_usd(
        stage,
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        load_cameras=False,
        load_sites=False,
        **kwargs,
    )


def solver(model, integrator="implicitfast"):
    return nt.solvers.SolverMuJoCo(
        model,
        use_mujoco_cpu=True,
        iterations=60,
        cone="elliptic",
        impratio=10,
        integrator=integrator,
    )


def full_scene(stage, out):
    record = os.environ.get("M_EXPERIMENTS_ROUND3_RECORD") == "1"
    samples = []
    info = {}
    builder = nt.ModelBuilder()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        try:
            add_stage(builder, stage, floating=None)
            model = builder.finalize(device="cpu")
            info["import"] = "pass"
            info["rigid_body_count"] = model.body_count
            info["particle_count"] = model.particle_count
        except Exception as exc:
            info.update(import_flag="blocked", error=repr(exc))
        info["import_warnings"] = [str(w.message) for w in caught]
    if info.get("import") == "pass":
        try:
            integrator = "discrete" if model.particle_count else "implicitfast"
            info["gravity_integrator"] = integrator
            simulate = solver(model, integrator)
            state, nxt, ctrl = model.state(), model.state(), model.control()
            nt.eval_fk(model, state.joint_q, state.joint_qd, state)
            initial_body_q = state.body_q.numpy().copy()
            start = initial_body_q[:, :3].copy()
            if record:
                samples.append(initial_body_q)
            peak = np.zeros(len(start))
            prev = start
            for i in range(1000):
                simulate.step(state, nxt, ctrl, None, 0.001)
                state, nxt = nxt, state
                if (i + 1) % 10 == 0:
                    if (
                        model.particle_count
                        and not np.isfinite(state.particle_q.numpy()).all()
                    ):
                        raise ValueError("Nonfinite deformable vertex")
                    q = state.body_q.numpy()
                    if not np.isfinite(q).all():
                        raise ValueError("Nonfinite body pose")
                    peak = np.maximum(peak, np.linalg.norm(q[:, :3] - start, axis=1))
                    if record and (i + 1) % 50 == 0:
                        samples.append(q.copy())
                    if i == 899:
                        prev = q[:, :3].copy()
            warn = simulate.mj_data.warning.number.tolist()
            info["rigid_gravity"] = "pass" if not any(warn) else "warning"
            info["rigid_solver_warnings"] = warn
            save_rows(
                out / "gravity.csv",
                [
                    dict(
                        path=name,
                        peak_mm=peak[i] * 1000,
                        final_mm=np.linalg.norm(q[i, :3] - start[i]) * 1000,
                        last_100ms_mm=np.linalg.norm(q[i, :3] - prev[i]) * 1000,
                    )
                    for i, name in enumerate(model.body_label)
                ],
            )
        except Exception as exc:
            info.update(rigid_gravity="blocked", gravity_error=repr(exc))
    if record and samples:
        np.savez_compressed(
            out / "gravity-recording.npz",
            paths=np.asarray(model.body_label),
            poses=np.asarray(samples),
            seconds=np.arange(len(samples)) * 0.05,
        )
    write_json(out / "scene-check.json", info)
    return info


def isolate(path, body_paths):
    stage = Usd.Stage.Open(str(path))
    stage.SetEditTarget(stage.GetSessionLayer())
    if not body_paths:
        raise ValueError("No rigid body prim was authored for this object")
    joints = set()
    remove = []
    for prim in stage.Traverse():
        p = prim.GetPath()
        if prim.IsA(P.Joint):
            t = joint_targets(prim)
            if not t or not t <= body_paths:
                remove.append(p)
            else:
                joints.add(p)
        elif prim.HasAPI(P.RigidBodyAPI) and p not in body_paths:
            if any(chosen.HasPrefix(p) for chosen in body_paths):
                P.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
            else:
                remove.append(p)
        elif is_soft(prim):
            remove.append(p)
        elif prim.HasAPI(P.CollisionAPI) and not any(
            p.HasPrefix(body) for body in body_paths
        ):
            if any(body.HasPrefix(p) for body in body_paths):
                P.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            else:
                remove.append(p)
    for p in sorted(remove, key=lambda p: len(str(p))):
        prim = stage.GetPrimAtPath(p)
        if prim and prim.IsActive():
            prim.SetActive(False)
    if len(joints) != len(body_paths) - 1:
        raise ValueError(
            f"{len(body_paths)} rigid bodies and {len(joints)} joints cannot form one floating assembly"
        )
    builder = nt.ModelBuilder()
    add_stage(builder, stage, floating=True)
    if set(builder.body_label) != set(map(str, body_paths)):
        raise ValueError(
            f"Imported {builder.body_label}, expected {sorted(map(str, body_paths))}"
        )
    return builder


def matrix(pos, rot):
    out = np.eye(4)
    out[:3, 3] = pos
    out[:3, :3] = rot.reshape(3, 3)
    return out.tolist()


def grasp(path, paths, target, offsets, out):
    builder = isolate(path, paths)
    bench.hand(builder)
    model = builder.finalize(device="cpu")
    sim = solver(model)
    mm, data = sim.mj_model, sim.mj_data
    if model.body_count != len(paths) + 3:
        raise ValueError("Unexpected body count after attaching the test gripper")
    mj.mj_forward(mm, data)
    initial = model.body_q.numpy()
    # Match free and articulated model body names while preserving the original USD paths.
    ids = []
    for i, label in enumerate(model.body_label[:-3]):
        token = label.replace("/", "_")
        choices = [k for k in range(1, mm.nbody - 3) if mm.body(k).name == token]
        if not choices:
            distances = np.linalg.norm(data.xpos[1:-3] - initial[i, :3], axis=1)
            choices = [int(distances.argmin()) + 1]
        ids.append(choices[0])
    if len(set(ids)) != len(ids):
        raise ValueError(
            "Could not map all solver bodies to their authored visual prims"
        )
    take = ids + list(range(mm.nbody - 3, mm.nbody))
    poses = dict(
        paths=list(model.body_label[:-3]),
        initial=[matrix(data.xpos[i], data.xmat[i]) for i in take],
        states={},
    )

    def snapshot(data, row):
        pads = [
            [data.geom_xpos[g].tolist(), mm.geom_size[g].tolist()]
            for body in take[-2:]
            for g in np.where(mm.geom_bodyid == body)[0]
            if mm.geom_type[g] == mj.mjtGeom.mjGEOM_BOX
        ]
        poses["states"][str(round(row[0] * 100))] = dict(
            poses=[matrix(data.xpos[i], data.xmat[i]) for i in take],
            pads=pads,
            telemetry=list(map(float, row)),
        )

    q, height, dims = bench.settle(model, sim, target)
    rows = []
    for offset in offsets:
        result, _ = bench.trial(
            model, sim, q.copy(), height, offset, snapshot if offset == 0 else None
        )
        rows.append(dict(id=target, **result))
    control, _ = bench.trial(model, sim, q.copy(), height, 0, open_control=True)
    rows.append(dict(id=target, control=True, **control))
    if 0 in offsets:
        poses["result"] = next(row for row in rows if row["offset_mm"] == 0)
        label = "trial-desk-" + target
        (out / "poses").mkdir(exist_ok=True)
        write_json(out / "poses" / f"{label}.json", poses)
        try:
            fit = measure.get(label, path, out / "poses")
            rows[0].update(
                initial_floor_mm=fit[8],
                hold_floor_mm=fit[9],
                left_fit_mm=fit[10],
                right_fit_mm=fit[11],
                fit_review=fit[-1],
            )
        except Exception as exc:
            rows[0]["fit_review"] = f"unverified: {exc}"
    return rows


def probes(stage_file, out):
    logs = {}
    jobs = [
        ("joint-short", "motion.py", []),
        ("joint-retest", "motion.py", ["--retest"]),
        ("vbd", "flex.py", []),
        ("vbd-half-step", "flex.py", ["--half"]),
    ]
    for name, script, flags in jobs:
        scratch = out / name
        scratch.mkdir(exist_ok=True)
        try:
            with (scratch / "run.log").open("w") as file:
                proc = subprocess.run(
                    [
                        sys.executable,
                        "-B",
                        str(HERE / "fixtures" / script),
                        str(scratch),
                        str(stage_file),
                        *flags,
                    ],
                    stdout=file,
                    stderr=subprocess.STDOUT,
                    timeout=160,
                )
            logs[name] = proc.returncode
        except subprocess.TimeoutExpired:
            logs[name] = "timeout"
    write_json(out / "probe-status.json", logs)


def static_obj(stage, record, roots):
    prims = list(children(stage, roots))
    visible = [
        p
        for p in prims
        if p.IsA(G.Gprim)
        and G.Imageable(p).ComputeVisibility() != "invisible"
        and G.Imageable(p).ComputePurpose() not in ("guide", "proxy")
        and not (
            p.HasAPI(P.CollisionAPI)
            and p.GetParent().GetName().lower().startswith("coll")
        )
    ]
    mats = {
        str(m.GetPath())
        for p in visible
        for m in [H.MaterialBindingAPI(p).ComputeBoundMaterial()[0]]
        if m
    }
    bodies = {p.GetPath() for p in prims if p.HasAPI(P.RigidBodyAPI)}
    joints = [
        p for p in stage.Traverse() if p.IsA(P.RevoluteJoint) or p.IsA(P.PrismaticJoint)
    ]
    joints = [
        str(p.GetPath())
        for p in joints
        if joint_targets(p) and joint_targets(p) <= bodies
    ]
    soft = [str(p.GetPath()) for p in prims if is_soft(p)]
    coll = [
        p
        for p in prims
        if p.HasAPI(P.CollisionAPI)
        and P.CollisionAPI(p).GetCollisionEnabledAttr().Get()
    ]
    box = G.BBoxCache(0, ["default", "render"], useExtentsHint=False)
    bounds = None
    for p in visible:
        b = box.ComputeWorldBound(p).ComputeAlignedRange()
        if bounds is None:
            bounds = b
        else:
            bounds.UnionWith(b)
    extent_mm = (
        [round(float(x) * 1000, 2) for x in bounds.GetSize()]
        if bounds and not bounds.IsEmpty()
        else []
    )
    behavior = record["behavior"]
    missing = []
    for body in bodies:
        mass = P.MassAPI(stage.GetPrimAtPath(body))
        if not mass or not any(
            a.HasAuthoredValueOpinion() and a.Get() > 0
            for a in (mass.GetMassAttr(), mass.GetDensityAttr())
        ):
            missing.append(str(body))
    problems = []
    if not visible:
        problems.append("no visible geometry")
    if behavior == "flexible":
        if not soft:
            problems.append("no authored deformable")
    else:
        if not coll:
            problems.append("no collider")
        if behavior == "static" and bodies:
            problems.append("dynamic body on expected static support")
        if behavior != "static" and not bodies:
            problems.append("no rigid body")
        if len(joints) < int(record["minimum_moving_joints"]):
            problems.append("missing joint")
        if missing:
            problems.append("mass or density missing")
    row = dict(
        id=record["id"],
        label=record["label"],
        behavior=behavior,
        paths=";".join(map(str, roots)),
        visible_parts=len(visible),
        materials=len(mats),
        extent_mm="x".join(map(str, extent_mm)),
        colliders=len(coll),
        body_count=len(bodies),
        mass_unspecified=";".join(missing),
        joints=";".join(joints),
        deformable=";".join(soft),
        authored_physics="pass" if not problems else "; ".join(problems),
    )
    return row, bodies


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", type=Path)
    parser.add_argument("mapping", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--offsets", type=int, nargs="+", default=[0, -3, 3])
    parser.add_argument("--only", nargs="+")
    parser.add_argument("--grasp-only", action="store_true")
    args = parser.parse_args()
    t = time.monotonic()
    stage_path = args.stage.resolve()
    s = Usd.Stage.Open(str(stage_path))
    assert G.GetStageMetersPerUnit(s) == 1 and G.GetStageUpAxis(s) == "Z"
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    all_ids = [r for r in csv_rows(HERE / "inventory.csv") if r["scope"] == "include"]
    mapping = {r["id"]: r for r in csv_rows(args.mapping)}
    inv = []
    targets = {}
    for record in all_ids:
        if args.only and record["id"] not in args.only:
            continue
        row = mapping.get(record["id"], {})
        roots = [
            Sdf.Path(p.strip()) for p in row.get("paths", "").split(";") if p.strip()
        ]
        result, bodies = static_obj(s, record, roots)
        result["mapping_notes"] = row.get("notes", "")
        inv.append(result)
        if record["grasp"] == "yes" and result["visible_parts"]:
            targets[record["id"]] = bodies
    save_rows(out / "asset-static.csv", inv)
    if not args.grasp_only:
        full_scene(s, out)
    grasp_rows = []
    for target, bodies in targets.items():
        try:
            grasp_rows.extend(grasp(stage_path, bodies, target, args.offsets, out))
        except Exception as exc:
            grasp_rows.append(
                dict(id=target, status="fixture blocked", detail=repr(exc))
            )
        save_rows(out / "grasps.csv", grasp_rows)
        print(
            target,
            [
                (r.get("offset_mm"), r["status"])
                for r in grasp_rows
                if r["id"] == target
            ],
            flush=True,
        )
    if not args.only and not args.grasp_only:
        probes(stage_path, out)
    write_json(
        out / "runtime.json",
        dict(
            elapsed_s=round(time.monotonic() - t, 3),
            newton=nt.__version__,
            offsets=args.offsets,
        ),
    )


if __name__ == "__main__":
    main()
