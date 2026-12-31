"""USD stage helpers for recorded solver poses."""

import os
import numpy as np
from pxr import (
    Gf,
    Sdf,
    Usd,
    UsdGeom as G,
    UsdLux as L,
    UsdRender as U,
    UsdShade as S,
    Vt,
)


def create(out, source=None):
    s = Usd.Stage.CreateNew(str(out))
    if source:
        s.GetRootLayer().subLayerPaths = [os.path.relpath(source.resolve(), out.parent)]
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    return s


def bound(s, paths):
    box = Gf.Range3d()
    cache = G.BBoxCache(0, ["default", "render"])
    for x in paths:
        p = s.GetPrimAtPath(x)
        if p:
            box.UnionWith(cache.ComputeWorldBound(p).ComputeAlignedRange())
    return np.asarray(list(box.GetMidpoint())), max(list(box.GetSize()))


def aim(position, focus):
    return (
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*position), Gf.Vec3d(*focus), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )


def rig(s, focus, span):
    for p in list(s.Traverse()):
        if p.IsA(G.Camera) or p.IsA(U.Product) or p.HasAPI(L.LightAPI):
            p.SetActive(False)
    span = max(0.11, span)
    cam = G.Camera.Define(s, "/Capture/Camera")
    cam.CreateFocalLengthAttr(41)
    cam.CreateHorizontalApertureAttr(36)
    cam.CreateVerticalApertureAttr(22.5)
    cam.CreateClippingRangeAttr((0.001, 100))
    cam.AddTransformOp().Set(aim(focus + np.array([-0.44, -1.13, 1.09]) * span, focus))
    for i, (offset, col) in enumerate(
        [
            ((-0.4, -0.55, 0.8), (1.0, 0.95, 0.86)),
            ((0.5, 0.1, 0.7), (0.86, 0.93, 1.0)),
            ((-0.05, 0.57, 0.68), (1.0, 0.99, 0.94)),
        ]
    ):
        light = L.RectLight.Define(s, f"/Capture/Key{i}")
        light.CreateWidthAttr(0.65 * span)
        light.CreateHeightAttr(0.48 * span)
        light.CreateIntensityAttr(24000.0 * span * span)
        light.CreateColorAttr(Gf.Vec3f(*col))
        light.AddTransformOp().Set(aim(focus + np.asarray(offset) * span, focus))
    L.DomeLight.Define(s, "/Capture/Fill").CreateIntensityAttr(470.0)
    view = U.Var.Define(s, "/Capture/Color")
    view.CreateSourceNameAttr("LdrColor")
    product = U.Product.Define(s, "/Capture/Product")
    product.CreateCameraRel().SetTargets([cam.GetPath()])
    product.CreateResolutionAttr(Gf.Vec2i(768, 480))
    product.CreateOrderedVarsRel().SetTargets([view.GetPath()])
    product.GetPrim().CreateAttribute(
        "omni:rtx:rendermode", Sdf.ValueTypeNames.Token
    ).Set("RealTimePathTracing")


def pouch(s, points, tris):
    m = G.Mesh.Define(s, "/Recorded/PouchSimulationSurface")
    m.CreatePointsAttr(
        Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(points, dtype=np.float32))
    )
    m.CreateFaceVertexCountsAttr([3] * len(tris))
    m.CreateFaceVertexIndicesAttr(tris.flatten().astype(np.int32).tolist())
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    mat = S.Material.Define(s, "/Recorded/Wrapping")
    shader = S.Shader.Define(s, "/Recorded/Wrapping/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(0.045, 0.049, 0.056)
    )
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.65)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    S.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
