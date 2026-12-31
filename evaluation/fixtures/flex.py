"""Newton VBD cantilever response and unloaded control for authored USD surfaces."""

import csv
import os
import sys
from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import newton as nt
import warp as wp
from pxr import Usd, UsdPhysics as P

wp.config.quiet = True
wp.init()
wp.set_device("cpu")
out = Path(sys.argv.pop(1)).resolve()
step = 0.0005 if "--half" in sys.argv else 0.001
if step < 0.001:
    out = out / "half"
    out.mkdir(exist_ok=True)
    sys.argv.remove("--half")
fine = "--fine" in sys.argv
if fine:
    sys.argv.remove("--fine")
    step = 0.0001
    out = out / "fine"
    out.mkdir(exist_ok=True)


def run(scene):
    s = Usd.Stage.Open(sys.argv[1])
    s.SetEditTarget(s.GetSessionLayer())
    for p in list(s.Traverse()):
        if p and (p.IsA(P.Joint) or p.HasAPI(P.RigidBodyAPI)):
            p.SetActive(False)
    if fine:
        for p in list(s.Traverse()):
            if (
                p
                and "DeformableBodyAPI" in str(p.GetMetadata("apiSchemas"))
                and not any(
                    t in str(p.GetPath())
                    for t in ("Elastic_01", "Microfiber_cloth", "Wrapped_band")
                )
            ):
                p.SetActive(False)
    b = nt.ModelBuilder()
    data = b.add_usd(
        s,
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        load_cameras=False,
        load_sites=False,
        return_deformable_results=True,
    )
    assert b.body_count == 0
    if not data.get("path_cloth_map"):
        print("No deformable surfaces imported")
        return
    x = np.asarray(b.particle_q, dtype=float)
    mass = np.asarray(b.particle_mass, dtype=float)
    assert np.isfinite(x).all() and np.isfinite(mass).all()
    cases = []
    surface_triangles = []
    forces = np.zeros_like(x, dtype=np.float32)
    for i, (path, parts) in enumerate(sorted(data["path_cloth_map"].items())):
        if fine:
            i = next(
                j
                for t, j in [
                    ("Elastic_01", 0),
                    ("Microfiber_cloth", 3),
                    ("Wrapped_band", 39),
                ]
                if t in str(path)
            )
        a, z = parts["particle"]
        u, v = parts["tri"]
        pts = x[a:z]
        count = len(pts)
        tri = np.asarray(b.tri_indices[u:v], dtype=int).reshape(-1, 3) - a
        pairs = np.unique(
            np.sort(
                np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [0, 2]]]), axis=1
            ),
            axis=0,
        )
        assert pairs.min() >= 0 and pairs.max() < count
        g = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(count, count))
        nc, cc = connected_components(g, directed=False)
        _, _, axes = np.linalg.svd(pts - pts.mean(0), full_matrices=False)
        axis = axes[0]
        side = axes[-1]
        if axis[np.argmax(abs(axis))] < 0:
            axis = -axis
        if side[np.argmax(abs(side))] < 0:
            side = -side
        proj = (pts - pts.mean(0)) @ axis
        span = np.ptp(proj)
        t = (proj - proj.min()) / span
        anchor = np.where(t < 0.1)[0]
        if len(anchor) < 3:
            anchor = np.argsort(t)[:3]
        for idx in anchor:
            b.particle_mass[a + int(idx)] = 0.0
        tip = np.where(t > 0.8)[0]
        forces[a + tip] = mass[a + tip, None] * 9.81 * side
        rest = np.linalg.norm(pts[pairs[:, 0]] - pts[pairs[:, 1]], axis=1)
        surface_triangles.append(tri.copy())
        cases.append(
            dict(
                id=f"A-{scene}-{i + 1:02d}",
                path=path,
                a=a,
                z=z,
                triangles=len(tri),
                components=nc,
                unanchored=nc - len(set(cc[anchor])),
                mass_g=1000 * mass[a:z].sum(),
                span_mm=1000 * span,
                pins=len(anchor),
                tip_count=len(tip),
                force_mN=1000 * np.linalg.norm(forces[a + tip].sum(0)),
                anchor=anchor,
                tip=tip,
                side=side,
                pairs=pairs,
                rest=rest,
            )
        )
    print(
        "SURFACES", scene, len(cases), len(x), "shape_count", b.shape_count, flush=True
    )
    b.color()
    m = b.finalize(device="cpu")
    assert m.particle_count == len(x)
    m.set_gravity((0.0, 0.0, 0.0))

    def sample(load, dt):
        solver = nt.solvers.SolverVBD(
            m, iterations=8, particle_enable_self_contact=False
        )
        s0, s1 = m.state(), m.state()
        c = m.control()
        seq = [x.copy()]
        for j in range(1, round(0.3 / dt) + 1):
            s0.clear_forces()
            if load and j * dt <= 0.10000001:
                s0.particle_f.assign(forces)
            solver.step(s0, s1, c, None, dt)
            s0, s1 = s1, s0
            if j % round(0.01 / dt) == 0:
                seq.append(s0.particle_q.numpy().copy().astype(float))
        return np.asarray(seq)

    ctrl = sample(False, step)
    load = sample(True, step)
    print("LOAD", scene, load.shape, np.isfinite(load).all(), flush=True)
    assert ctrl.shape == load.shape == (31, len(x), 3)
    if os.environ.get("M_EXPERIMENTS_ROUND3_RECORD") == "1" and step == 0.001:
        for i, case in enumerate(cases):
            np.savez_compressed(
                out / f"surface-recording-{i:02d}.npz",
                path=case["path"],
                triangles=surface_triangles[i],
                rest=x[case["a"] : case["z"]],
                poses=load[:, case["a"] : case["z"]],
                seconds=np.arange(len(load)) * 0.01,
            )

    records = []
    trace = []
    for case in cases:
        a, z, tip, pins, side, pairs, rest = [
            case.pop(k) for k in ("a", "z", "tip", "anchor", "side", "pairs", "rest")
        ]
        free = ctrl[:, a:z]
        obs = load[:, a:z]
        delta = (obs[:, tip] - free[:, tip]).mean(axis=1) @ side * 1000
        disp = np.linalg.norm(obs - free, axis=2) * 1000
        drift = np.linalg.norm(free - x[a:z], axis=2) * 1000
        strain = (
            np.abs(
                np.linalg.norm(obs[:, pairs[:, 0]] - obs[:, pairs[:, 1]], axis=2)
                / np.maximum(rest, 1.0e-10)
                - 1
            )
            * 100
        )
        for i in range(31):
            trace.append(
                dict(
                    id=case["id"],
                    time_s=i / 100,
                    load_on=int(0 < i <= 10),
                    tip_response_mm=delta[i],
                    max_delta_mm=disp[i].max(),
                    max_control_drift_mm=drift[i].max(),
                    max_abs_edge_strain_pct=strain[i].max(),
                )
            )
        case.update(
            min_rest_edge_mm=1000 * rest.min(),
            tip_100ms_mm=delta[10],
            tip_300ms_mm=delta[-1],
            peak_mm=disp.max(),
            control_drift_mm=drift.max(),
            pin_drift_mm=disp[:, pins].max(),
            max_abs_edge_strain_pct=strain.max(),
        )
        flags = []
        if not np.isfinite(obs).all() or not np.isfinite(free).all():
            flags.append("nonfinite")
        if case["unanchored"]:
            flags.append("disconnected")
        if drift.max() > 1:
            flags.append("control drift")
        if disp[:, pins].max() > 0.01:
            flags.append("pin drift")
        if strain.max() > 20:
            flags.append("strain")
        if disp.max() > 3 * case["span_mm"]:
            flags.append("runaway")
        if delta[10] < 0.01:
            flags.append("weak response")
        case["screen"] = ", ".join(flags) or "responded"
        records.append(case)
    for fn, rows in [("surfaces", records), ("surface-traces", trace)]:
        with (out / f"{fn}-{scene}.csv").open("w") as f:
            w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
            w.writeheader()
            w.writerows(rows)


run("desk")
