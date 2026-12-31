"""Signed visual-mesh fit against the Newton fingertip box faces."""

import numpy as np
from pathlib import Path
from pxr import Usd, UsdGeom as G, UsdShade as H
import json
import csv

R = Path(__file__).resolve().parent


def get(label, stage_path, poses_dir):
    a, n, k = label.split("-")
    stage = Usd.Stage.Open(str(stage_path))
    rec = json.load(open(poses_dir / f"{label}.json"))
    mats = set()
    tex = set()
    meshes = []
    for j, path in enumerate(rec["paths"]):
        polys = []
        for p in Usd.PrimRange(
            stage.GetPrimAtPath(path), Usd.TraverseInstanceProxies()
        ):
            if (
                not p.IsA(G.Mesh)
                or G.Imageable(p).ComputeVisibility() == "invisible"
                or G.Imageable(p).ComputePurpose() in ("guide", "proxy")
            ):
                continue
            mesh = G.Mesh(p)
            P = np.asarray(mesh.GetPointsAttr().Get(), float)
            if not len(P):
                continue
            M = (
                np.linalg.inv(rec["initial"][j])
                @ np.array(mesh.ComputeLocalToWorldTransform(0)).T
            )
            P = P @ M[:3, :3].T + M[:3, 3]
            idx = np.array(mesh.GetFaceVertexIndicesAttr().Get())
            cnt = np.array(mesh.GetFaceVertexCountsAttr().Get())
            start = np.cumsum(cnt) - cnt
            for t in range(1, max(cnt) - 1):
                ids = start[cnt > t + 1]
                polys.append(P[idx[np.stack([ids, ids + t, ids + t + 1], axis=1)]])
            mat = H.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
            if mat:
                mats.add(str(mat.GetPath()))
                sh = mat.ComputeSurfaceSource()[0]
                if (
                    sh
                    and sh.GetInput("diffuseColor")
                    and sh.GetInput("diffuseColor").HasConnectedSource()
                ):
                    tex.add(str(mat.GetPath()))
        if polys:
            meshes.append((j, np.concatenate(polys)))

    def world(state):
        out = []
        for i, tri in meshes:
            T = np.array(rec["states"][state]["poses"][i])
            out.append(tri @ T[:3, :3].T + T[:3, 3])
        return np.concatenate(out)

    t = world("195") * 1000

    def pad_fit(pads):
        scores = []
        for pos, half in pads:
            cx, cy, cz = np.array(pos) * 1000
            hx, hy, hz = np.array(half) * 1000
            side = np.sign(cy)
            # Clip visual triangles to the footprint of each inward-facing pad.
            region = [
                (0, cx - hx, 1),
                (0, cx + hx, -1),
                (2, cz - hz, 1),
                (2, cz + hz, -1),
                (1, 0.0, side),
            ]
            keep = np.ones(len(t), bool)
            for dim, lim, sg in region:
                keep &= np.max((t[:, :, dim] - lim) * sg, axis=1) >= 0
            pts = t[keep]
            if not len(pts):
                continue
            # Include fully inside vertices, all edge / plane cuts and pad-corner rays.
            inside = np.ones(pts.shape[:2], bool)
            for dim, lim, sg in region:
                inside &= (pts[:, :, dim] - lim) * sg >= 0
            vals = [pts[:, :, 1][inside] * side]
            start = pts.reshape(-1, 3)
            delta = np.roll(pts, -1, axis=1).reshape(-1, 3) - start
            for axis, lim, _ in region:
                u = (lim - start[:, axis]) / np.where(
                    abs(delta[:, axis]) > 1e-12, delta[:, axis], 1e-12
                )
                cut = start + delta * u[:, None]
                sel = (u >= 0) & (u <= 1)
                for dim, l, sg in region:
                    sel &= (cut[:, dim] - l) * sg >= -1e-7
                vals.append(cut[sel, 1] * side)
            U = pts[:, 1] - pts[:, 0]
            V = pts[:, 2] - pts[:, 0]
            det = U[:, 0] * V[:, 2] - V[:, 0] * U[:, 2]
            det[abs(det) < 1.0e-12] = np.nan
            for x in (cx - hx, cx + hx):
                for z in (cz - hz, cz + hz):
                    X = x - pts[:, 0, 0]
                    Z = z - pts[:, 0, 2]
                    u = (X * V[:, 2] - Z * V[:, 0]) / det
                    v = (Z * U[:, 0] - X * U[:, 2]) / det
                    y = (pts[:, 0, 1] + U[:, 1] * u + V[:, 1] * v) * side
                    vals.append(y[(u >= 0) & (v >= 0) & (u + v <= 1) & (y >= 0)])
            y = np.concatenate(vals)
            # Choose the surface nearest to this face, excluding distant material beyond the finger.
            y = y[y <= abs(cy) + hy + 1.0]
            if len(y):
                scores.append(abs(cy) - hy - y.max())
        return round(float(min(scores)), 2) if scores else None

    pads = rec["states"]["195"]["pads"]
    gaps = [pad_fit(pads[:5]), pad_fit(pads[5:])]
    row = rec["states"]["195"]["telemetry"]
    floor = round(float(world("10")[:, :, 2].min() * 1000), 2)
    hfloor = round(float(t[:, :, 2].min()), 2)
    result = rec["result"]["status"]
    issues = []
    if abs(floor) > 2:
        issues.append("rest height")
    if result == "pass":
        if any(x is None or x > 2 for x in gaps):
            issues.append("visible gap")
        if any(x is not None and x < -2 for x in gaps):
            issues.append("pad overlap")
        if hfloor < 0:
            issues.append("table overlap")
    return [
        a,
        n,
        k,
        result,
        "direct",
        len(mats),
        len(tex),
        len(t),
        floor,
        hfloor,
        *gaps,
        round(row[1], 2),
        round(row[2], 4),
        round(row[3], 4),
        round(row[4], 4),
        ", ".join(issues),
    ]
