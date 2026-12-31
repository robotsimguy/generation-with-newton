"""Bidirectional force-response checks on anchored Newton mechanisms."""

from joint_fixture import build, groups
from pathlib import Path
from pxr import Usd, UsdPhysics as P
import numpy as np
import newton as nt
import mujoco as mj
import csv
import sys
from scipy.spatial.transform import Rotation

out = Path(sys.argv.pop(1)).resolve()
long = "--retest" in sys.argv
if long:
    sys.argv.remove("--retest")
    out = out / "retest"
    out.mkdir(exist_ok=True)
repair = "--loop-test" in sys.argv
if repair:
    sys.argv.remove("--loop-test")
    out = out / "loop-test"
    out.mkdir(exist_ok=True)
rows = []
history = []


def coordinates(m):
    starts = m.joint_qd_start.numpy()
    return {
        label: int(starts[i])
        for i, label in enumerate(m.joint_label)
        if starts[i + 1] > starts[i]
    }


def simulate(m, sol, idx, target, uid, mode):
    mm, d = sol.mj_model, sol.mj_data
    mj.mj_resetData(mm, d)
    s, t = m.state(), m.state()
    c = m.control()
    nt.eval_fk(m, s.joint_q, s.joint_qd, s)
    q0 = s.joint_q.numpy().copy()
    assert mm.nv == mm.nq == len(q0) - int(repair) and len(q0) == m.joint_dof_count
    effective = 1.0 / max(float(mm.dof_invweight0[idx]), 1.0e-9)
    force_cap = (
        10.0 if mm.jnt_type[idx] == mj.mjtJoint.mjJNT_SLIDE else (4.0 if long else 1.0)
    )
    omega = 135 if long else 45
    k = effective * omega**2
    damping = effective * 2 * omega
    cf = c.joint_f.numpy()
    x = []
    eff = []
    pose = []
    touch = []
    for j in range(2000 if long else 800):
        ramp = (
            min(j / 500.0, 1.0, max(0.0, (1400 - j) / 500.0))
            if long
            else min(j / 200.0, 1.0, max(0.0, (600 - j) / 200.0))
        )
        tq = (
            float(
                np.clip(
                    k * (q0[idx] + ramp * target - s.joint_q.numpy()[idx])
                    - damping * s.joint_qd.numpy()[idx],
                    -force_cap,
                    force_cap,
                )
            )
            if mode != "zero"
            else 0.0
        )
        cf[idx] = tq
        sol.step(s, t, c, None, 0.001)
        s, t = t, s
        x.append(float(s.joint_q.numpy()[idx] - q0[idx]))
        eff.append(tq)
        touch.append(int(d.ncon))
        if j % 10 == 9:
            pose.append(s.body_q.numpy().copy())
            history.append(
                dict(
                    id=uid,
                    probe=mode,
                    time_s=(j + 1) / 1000,
                    angle_rad_or_m=x[-1],
                    effort_Nm_or_N=tq,
                    contacts=touch[-1],
                )
            )
    assert np.isfinite(x).all() and not np.any(d.warning.number)
    return np.array(x), np.array(eff), np.array(pose), max(touch)


def fixed_check(m, poses, jp, s):
    j = P.Joint(s.GetPrimAtPath(jp))

    def body(rel):
        refs = rel.GetTargets()
        if refs and str(refs[0]) in m.body_label:
            idx = list(m.body_label).index(str(refs[0]))
            q = poses[:, idx, :]
            return q[:, :3], Rotation.from_quat(q[:, 3:7])
        return np.zeros((len(poses), 3)), Rotation.identity(len(poses))

    x, r = body(j.GetBody0Rel())
    y, t = body(j.GetBody1Rel())
    rel = r.inv().apply(y - x)
    ang = r.inv() * t
    return np.linalg.norm(rel - rel[0], axis=1).max() * 1000, np.rad2deg(
        (ang[0].inv() * ang).magnitude()
    ).max()


def run(f):
    a, n = "trial", "desk"
    raw = Usd.Stage.Open(str(f))
    for batch, (nodes, js) in enumerate(groups(f)):
        if repair and (a, n, batch) != ("C", "flower", 0):
            continue
        ident = lambda jp: f"{a}-{n}-{batch + 1:02d}-{jp.name}"
        base = lambda jp: dict(
            id=ident(jp),
            pipeline=a,
            scene=n,
            usd_joint=str(jp),
            kind=raw.GetPrimAtPath(jp).GetTypeName()[7:-5],
        )
        try:
            s, m, sol, fix = build(f, nodes, js, rootfix=False, loop=repair)
            if repair:
                assert sol.mj_model.neq == 2 and sol.mj_model.njnt == 11
        except Exception as ex:
            for jp in sorted(js):
                rows.append(
                    dict(**base(jp), status="assembly blocked", detail=str(ex)[:160])
                )
            print("BLOCKED", a, n, len(js), str(ex)[:110], flush=True)
            continue
        mm = sol.mj_model
        index = coordinates(m)
        allposes = []
        for jp in sorted(js):
            item = base(jp)
            uid = item["id"]
            if item["kind"] == "Fixed":
                continue
            if str(jp) not in index or index[str(jp)] >= mm.nv:
                rows.append(
                    dict(
                        **item,
                        status="no coordinate",
                        detail="Loop closure constraint"
                        if repair
                        else "Missing scalar joint",
                    )
                )
                continue
            idx = index[str(jp)]
            slide = item["kind"] == "Prismatic"
            scale = 1000.0 if slide else 180 / np.pi
            q0 = float(m.joint_q.numpy()[idx])
            assert jp.name in mm.joint(idx).name, (jp, idx, mm.joint(idx).name)
            lo, hi = mm.jnt_range[idx] - q0
            unbounded = max(abs(lo), abs(hi)) > 1e6
            zero, _, poses, contacts = simulate(m, sol, idx, 0.0, uid, "zero")
            trials = []
            flags = []
            if np.abs(zero).max() * scale > (0.5 if slide else 2.0):
                flags.append("control drift")
            for mode, limit in [("negative", lo), ("positive", hi)]:
                if abs(limit) * scale < 0.1:
                    continue
                target = np.sign(limit) * min(
                    0.7 * abs(limit), 0.025 if slide else np.pi / 3
                )
                delta, eff, poses, hits = simulate(m, sol, idx, target, uid, mode)
                allposes.append(poses)
                window = slice(850, 900) if long else slice(350, 400)
                response = float(np.median(delta[window] - zero[window]))
                error = abs(float(np.median(delta[-50:])))
                exceed = max(0, float(np.max(delta) - hi), float(lo - np.min(delta)))
                if not 0.7 <= response / target <= 1.3:
                    flags.append("limited travel")
                if error > max(abs(target) * 0.15, (0.5 if slide else 1.5) / scale):
                    flags.append("return error")
                if exceed * scale > (0.5 if slide else 2.0):
                    flags.append("limit overrun")
                trials.append(
                    dict(
                        direction=mode,
                        request=round(target * scale, 5),
                        response=round(response * scale, 5),
                        residual=round(error * scale, 5),
                        excess=round(exceed * scale, 5),
                        effort=round(float(np.abs(eff).max()), 8),
                        contacts=hits,
                    )
                )
            if not trials:
                flags.append("no range")
            record = dict(
                **item,
                root_added=fix,
                status=", ".join(dict.fromkeys(flags)) or "moved and returned",
                unit="mm" if slide else "deg",
                control_max=round(float(np.max(abs(zero))) * scale, 5),
                control_contacts=contacts,
            )
            for tr in trials:
                side = tr.pop("direction")
                for k, v in tr.items():
                    record[side + "_" + k] = v
            rows.append(record)
            print(
                "PROBE",
                uid,
                record["status"],
                [(v["request"], v["response"], v["residual"]) for v in trials],
                flush=True,
            )
        for jp in sorted(js):
            if base(jp)["kind"] != "Fixed":
                continue
            if not allposes:
                rows.append(dict(**base(jp), status="no motion test"))
                continue
            poses = np.concatenate(allposes)
            mmdev, degdev = fixed_check(m, poses, jp, s)
            rows.append(
                dict(
                    **base(jp),
                    root_added=fix,
                    status="fixed stable"
                    if mmdev < 0.5 and degdev < 1
                    else "fixed drift",
                    fixed_delta_mm=mmdev,
                    fixed_delta_deg=degdev,
                )
            )


run(Path(sys.argv.pop(1)).resolve())
for label, items in [("joints", rows), ("motion-traces", history)]:
    with (
        out / (label + ("-" + sys.argv[1] if len(sys.argv) > 1 else "") + ".csv")
    ).open("w") as dst:
        w = csv.DictWriter(
            dst,
            fieldnames=list(dict.fromkeys(k for r in items for k in r)),
            lineterminator="\n",
        )
        w.writeheader()
        w.writerows(items)
