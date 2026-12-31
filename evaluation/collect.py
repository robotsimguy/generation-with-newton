"""Create per-asset and per-method comparison tables from frozen test results."""

import argparse
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
METHODS = {
    "short-prompt": "Short prompt",
    "longer-prompt": "Longer prompt",
    "complete-pipeline": "Complete pipeline",
}
VERSIONS = {
    "baseline": "Initial, static checks",
    "static-revision": "Static-only revision",
    "newton-revision": "Newton-guided revision",
}


def read(path):
    if not path.is_file():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def load(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def write(path, rows):
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def qualified_joints(folder):
    sets = []
    for path in ("joint-short/joints.csv", "joint-retest/retest/joints.csv"):
        sets.append(
            {
                r["usd_joint"]
                for r in read(folder / path)
                if r.get("status") == "moved and returned"
                and r.get("root_added") == "False"
            }
        )
    return sets[0], sets[1]


def joint_state(joints, needed, folder):
    if len(joints) < needed:
        return "missing required joint"
    short, retest = qualified_joints(folder)
    j = set(joints)
    both = len(j & short & retest)
    return "pass" if both >= needed else f"{both}/{len(joints)} passed both"


def deforms(paths, folder):
    if not paths:
        return "missing deformable"
    for rel in ("vbd/surfaces-desk.csv", "vbd-half-step/half/surfaces-desk.csv"):
        data = {r["path"]: r for r in read(folder / rel)}
        if not data:
            return "fixture blocked or no surface imported"
        for path in paths:
            matches = [
                r["screen"]
                for p, r in data.items()
                if p == path or p.startswith(path + "/")
            ]
            if not matches:
                return "unverified"
            flags = sorted(set(m for m in matches if m != "responded"))
            if flags:
                return "; ".join(flags)
    return "pass"


def grasp(rows, center_required):
    expected = [r for r in rows if r.get("control") != "True"]
    if not expected:
        return "", "", "unverified"
    if any(not r["offset_mm"] for r in expected):
        return 0, 0, "fixture blocked"
    if any(r.get("control") == "True" and r["status"] == "pass" for r in rows):
        return 0, len(expected), "invalid open control"
    count = 0
    for r in expected:
        if r["status"] != "pass":
            continue
        if (
            center_required
            and r["offset_mm"] == "0"
            and r.get("fit_review", "unverified")
        ):
            continue
        count += 1
    return count, len(expected), "pass" if count == len(expected) else "trial failed"


def run(where):
    assets = [r for r in read(HERE / "inventory.csv") if r["scope"] == "include"]
    summary = []
    details = []
    for method, label in METHODS.items():
        for version, description in VERSIONS.items():
            folder = where / method / version
            static = {r["id"]: r for r in read(folder / "asset-static.csv")}
            vision = {r["id"]: r for r in read(folder / "visual-review.csv")}
            log = load(folder / "scene-check.json")
            runtime = load(folder / "runtime.json")
            persist = load(folder / "work-log.json")
            trials = read(folder / "grasps.csv")
            held = read(folder.parent / (folder.name + "-wide") / "grasps.csv")
            grav = {r["path"]: r for r in read(folder / "gravity.csv")}
            rows = []
            for a in assets:
                i = a["id"]
                stat = static.get(i, {})
                v = vision.get(i, {})
                present = int(stat.get("visible_parts", 0)) > 0
                flag = "yes" if present else "missing" if i in static else "pending"
                row = dict(
                    method=label,
                    version=description,
                    id=i,
                    object=a["label"],
                    group=a["behavior"],
                    present=flag,
                    visual=v.get("visual", ""),
                    geometry=v.get("geometry", ""),
                    review=v.get("notes", ""),
                    authored=stat.get("authored_physics", "pending"),
                    mapping_notes=stat.get("mapping_notes", ""),
                )
                if present and a["grasp"] == "yes":
                    count, total, state = grasp(
                        [r for r in trials if r["id"] == i], True
                    )
                    row.update(
                        main_grasp_passes=count,
                        main_grasp_attempts=total,
                        grasp_outcome=state,
                    )
                    count, total, state = grasp(
                        [r for r in held if r["id"] == i], False
                    )
                    row.update(
                        wide_grasp_passes=count,
                        wide_grasp_attempts=total,
                        wide_outcome=state,
                    )
                    if v.get("fixture_out_of_scope"):
                        row["grasp_outcome"] = v["fixture_out_of_scope"]
                if present and a["behavior"] == "articulated":
                    paths = [p for p in stat.get("joints", "").split(";") if p]
                    row["joint_outcome"] = joint_state(
                        paths, int(a["minimum_moving_joints"]), folder
                    )
                if present and a["behavior"] == "flexible":
                    row["vbd_outcome"] = deforms(
                        [p for p in stat.get("deformable", "").split(";") if p], folder
                    )
                paths = stat.get("paths", "").split(";")
                result = [
                    r
                    for p, r in grav.items()
                    if any(p == x or p.startswith(x + "/") for x in paths if x)
                ]
                if result:
                    row["peak_body_motion_mm"] = round(
                        max(float(r["peak_mm"]) for r in result), 3
                    )
                    row["late_body_motion_mm"] = round(
                        max(float(r["last_100ms_mm"]) for r in result), 3
                    )
                applicable = [
                    row[k]
                    for k in ("grasp_outcome", "joint_outcome", "vbd_outcome")
                    if k in row
                ]
                if stat and not present:
                    row["newton_outcome"] = "missing"
                elif applicable:
                    row["newton_outcome"] = (
                        "pass"
                        if all(x == "pass" for x in applicable)
                        else "; ".join(
                            dict.fromkeys(x for x in applicable if x != "pass")
                        )
                    )
                elif present and a["behavior"] == "static":
                    row["newton_outcome"] = (
                        "support smoke pass"
                        if log.get("rigid_gravity") == "pass"
                        and row["authored"] == "pass"
                        else "support unverified"
                    )
                else:
                    row["newton_outcome"] = "unverified"
                rows.append(row)
            details.extend(rows)
            fully_reviewed = [
                r for r in rows if r["visual"] != "" and r["geometry"] != ""
            ]
            short, retest = qualified_joints(folder)
            raw_main = sum(
                r["status"] == "pass" and r.get("control") != "True" for r in trials
            )
            clean_centers = sum(
                r["status"] == "pass"
                and r.get("control") != "True"
                and r.get("offset_mm") == "0"
                and r.get("fit_review", "unchecked") == ""
                for r in trials
            )
            gravity_peak = max(
                (float(r["peak_mm"]) for r in grav.values()), default=None
            )
            gravity_late = max(
                (float(r["last_100ms_mm"]) for r in grav.values()), default=None
            )
            summary.append(
                dict(
                    method=label,
                    version=description,
                    reference_objects=len(rows),
                    present=sum(r["present"] == "yes" for r in rows) if static else "",
                    visual_review_count=len(fully_reviewed),
                    visual_close=sum(str(r["visual"]) == "2" for r in fully_reviewed)
                    if fully_reviewed
                    else "",
                    geometry_close=sum(
                        str(r["geometry"]) == "2" for r in fully_reviewed
                    )
                    if fully_reviewed
                    else "",
                    authored_pass=sum(r["authored"] == "pass" for r in rows)
                    if static
                    else "",
                    full_scene_import=log.get(
                        "import", log.get("import_flag", "pending")
                    ),
                    full_scene_rigid_step=log.get("rigid_gravity", ""),
                    objects_passing_assigned_interactions=sum(
                        r["newton_outcome"] == "pass" for r in rows
                    )
                    if trials
                    else "",
                    main_raw_passes=raw_main if trials else "",
                    clean_centered_passes=clean_centers if trials else "",
                    joints_passing_both=len(short & retest)
                    if (folder / "probe-status.json").exists()
                    else "",
                    wrap_vbd=next(
                        (
                            r.get("vbd_outcome", "")
                            for r in rows
                            if r["id"] == "glasses_wrap"
                        ),
                        "",
                    ),
                    peak_gravity_mm=round(gravity_peak, 3)
                    if gravity_peak is not None
                    else "",
                    late_gravity_mm=round(gravity_late, 3)
                    if gravity_late is not None
                    else "",
                    verified_support_smoke=sum(
                        r["newton_outcome"] == "support smoke pass" for r in rows
                    )
                    if log
                    else "",
                    grasp_targets=sum(a["grasp"] == "yes" for a in assets),
                    main_grasps_pass=sum(
                        int(r.get("main_grasp_passes", "") or 0) for r in rows
                    )
                    if trials
                    else "",
                    main_grasp_trials=sum(
                        int(r.get("main_grasp_attempts", "") or 0) for r in rows
                    )
                    if trials
                    else "",
                    wide_grasps_pass=sum(
                        int(r.get("wide_grasp_passes", "") or 0) for r in rows
                    )
                    if held
                    else "",
                    wide_grasp_trials=sum(
                        int(r.get("wide_grasp_attempts", "") or 0) for r in rows
                    )
                    if held
                    else "",
                    generation_or_revision_s=persist.get("wall_s", ""),
                    material_edit_rounds=persist.get("edit_rounds", ""),
                    distinct_assets_changed=persist.get("asset_count", ""),
                    newton_test_s=runtime.get("elapsed_s", ""),
                )
            )
    write(where / "per-asset-results.csv", details)
    write(where / "comparison.csv", summary)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("runs", type=Path)
    directory = p.parse_args().runs
    directory.mkdir(parents=True, exist_ok=True)
    run(directory)
