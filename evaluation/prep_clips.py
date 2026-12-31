"""Prepare one per-asset replay from the final test's recorded states."""

import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from pxr import UsdGeom as G
from replay_usd import bound, create, pouch, rig

HERE = Path(__file__).resolve().parent


def rows(path):
    if not path.exists():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n")


def matrices(q):
    result = np.broadcast_to(np.eye(4), (*q.shape[:-1], 4, 4)).copy()
    result[..., :3, :3] = (
        Rotation.from_quat(q[..., 3:7].reshape(-1, 4))
        .as_matrix()
        .reshape(*q.shape[:-1], 3, 3)
    )
    result[..., :3, 3] = q[..., :3]
    return result


def support(scene, run, path, hidden):
    for root in hidden:
        if scene.GetPrimAtPath(root):
            G.Imageable(scene.GetPrimAtPath(root)).MakeInvisible()
    standard = run
    diagnostic = run.with_name(run.name + "-supplemental-96MiB")
    enlarged = (diagnostic / "gravity-recording.npz").is_file() and (
        diagnostic / "scene-check.json"
    ).is_file()
    if enlarged:
        run = diagnostic
    state = json.loads((run / "scene-check.json").read_text()).get(
        "rigid_gravity", "blocked"
    )
    raw = run / "gravity-recording.npz"
    if not raw.exists():
        return dict(
            kind="still",
            stage=str(path),
            caption="Support check",
            detail="No valid solver states",
        )
    with np.load(raw) as t:
        q = matrices(t["poses"][::2])
        labels = t["paths"].tolist()
        seconds = t["seconds"][::2].tolist()
    keep = [i for i, label in enumerate(labels) if scene.GetPrimAtPath(label)]
    for i in keep:
        x = G.Xformable(scene.GetPrimAtPath(labels[i]))
        world = x.ComputeLocalToWorldTransform(0)
        x.MakeMatrixXform().Set(world)
        x.SetResetXformStack(True)
    tape = path.with_suffix(".json")
    save(
        tape,
        dict(
            paths=[labels[i] for i in keep],
            frames=q[:, keep].tolist(),
            base=q[0, keep].tolist(),
            seconds=seconds,
        ),
    )
    motions = rows(run / "gravity.csv")
    peak = max((float(r["peak_mm"]) for r in motions), default=None)
    detail = f"Full scene step {state}"
    if peak is not None:
        detail += f" · largest rigid displacement {peak:.1f} mm"
    caption = "Whole-scene gravity test · support inspection"
    if enlarged:
        original = json.loads((standard / "scene-check.json").read_text()).get(
            "rigid_gravity", "blocked"
        )
        caption = "Supplementary gravity test · 96 MiB arena"
        detail = f"Supplementary step {state} · standard fixture {original}"
        if peak is not None:
            detail += f" · peak {peak:.1f} mm"
    return dict(
        kind="transform",
        stage=str(path),
        tape=str(tape),
        caption=caption,
        detail=detail,
    )


def flexible(run, out, asset):
    raw = next(iter(sorted((run / "vbd").glob("surface-recording-*.npz"))), None)
    if raw is None:
        return None
    with np.load(raw) as t:
        q = t["poses"]
        tris = t["triangles"]
        seconds = t["seconds"]
        path = str(t["path"])
    valid = [i for i, frame in enumerate(q) if np.isfinite(frame).all()]
    if not valid:
        return None
    lo, hi = q[valid].reshape(-1, 3).min(0), q[valid].reshape(-1, 3).max(0)
    chosen = [i for i in range(0, len(q), 2) if i in valid]
    stages = []
    for i in chosen:
        stage_path = out / f"{asset}-{i:03d}.usda"
        s = create(stage_path)
        pouch(s, q[i], tris)
        rig(s, (lo + hi) / 2, float(max(hi - lo)))
        s.GetRootLayer().Save()
        stages.append(str(stage_path))
    result = next(
        (r for r in rows(run / "vbd/surfaces-desk.csv") if r["path"] == path), {}
    )
    description = result.get("screen", "unverified")
    if result.get("tip_100ms_mm"):
        description += (
            f" · tip response {float(result['tip_100ms_mm']):.1f} mm at 0.10 s"
        )
    return dict(
        kind="frames",
        stages=stages,
        seconds=seconds[chosen].tolist(),
        caption="Newton VBD · recorded simulation surface · slowed replay",
        detail=description,
    )


def main():
    method, stage, run, out = sys.argv[1:]
    stage, run, out = (Path(x).resolve() for x in (stage, run, out))
    assert (run / "runtime.json").is_file(), "Use the finished final Newton test"
    out.mkdir(parents=True, exist_ok=False)
    trials = [r for r in rows(run / "grasps.csv") if r.get("control") != "True"]
    assets = rows(run / "asset-static.csv")
    hidden = [
        p
        for item in assets
        if item["behavior"] == "flexible"
        for p in item["paths"].split(";")
        if p
    ]
    clips = []
    for row in assets:
        asset = row["id"]
        clip = dict(id=asset, name=row["label"], method=method)
        paths = [x for x in row["paths"].split(";") if x]
        sample = run / "poses" / f"trial-desk-{asset}.json"
        base = out / (asset + ".usda")
        if sample.is_file():
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(HERE / "stage_round3_grasp.py"),
                    str(stage),
                    str(sample),
                    str(base),
                    "--grasp",
                ],
                check=True,
            )
            selected = [r for r in trials if r["id"] == asset]
            center = next(r for r in selected if r["offset_mm"] == "0")
            passes = sum(
                r["status"] == "pass"
                and (r["offset_mm"] != "0" or not r.get("fit_review", "unverified"))
                for r in selected
            )
            detail = center["status"].capitalize()
            if center["status"] == "pass" and center.get("fit_review"):
                detail = f"Visible-fit check failed · {center['fit_review']}"
            pending = dict(
                stage=str(base),
                tape=str(sample),
                kind="grasp",
                caption="Franka · centered grasp test",
                detail=f"{detail} · {passes}/3 offsets credited",
            )
        elif row["behavior"] == "flexible" and (pending := flexible(run, out, asset)):
            pass
        else:
            scene = create(base, stage)
            focus, span = bound(scene, paths)
            rig(scene, focus, span)
            if row["behavior"] == "static":
                pending = support(scene, run, base, hidden)
            else:
                pending = dict(
                    stage=str(base),
                    kind="still",
                    caption="Final fixture blocked",
                    detail="No valid solver frames. Authored scene shown for reference.",
                )
            scene.GetRootLayer().Save()
        clips.append(dict(clip, **pending))
    assert len(clips) == 21, len(clips)
    save(out / "clips.json", clips)


if __name__ == "__main__":
    main()
