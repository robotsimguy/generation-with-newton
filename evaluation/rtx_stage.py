"""Prepare review cameras and recorded Newton grasp stages for OVRTX."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys
import numpy as np
import trimesh
from pxr import Usd, UsdGeom as G, UsdShade as S, UsdLux as L, UsdRender as U,Gf,Vt,Sdf

HERE=Path(__file__).resolve().parent
P=argparse.ArgumentParser(description=__doc__)
P.add_argument("stage",type=Path); P.add_argument("info",type=Path); P.add_argument("output",type=Path)
P.add_argument("--grasp",action="store_true")
a=P.parse_args()
out=a.output.resolve()
out.parent.mkdir(parents=True,exist_ok=True)
s=Usd.Stage.CreateNew(str(out))
s.GetRootLayer().subLayerPaths=[os.path.relpath(a.stage.resolve(),out.parent)]
G.SetStageUpAxis(s,"Z");G.SetStageMetersPerUnit(s,1.)
for prim in list(s.Traverse()):
    if prim.IsA(G.Camera) or prim.IsA(U.Product) or prim.HasAPI(L.LightAPI):
        prim.SetActive(False)

def look(eye,target):
    return Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(0,0,1)).GetInverse()

def mat(stage,path,color,rough=.35):
    m=S.Material.Define(stage,path); q=S.Shader.Define(stage,path+"/Preview")
    q.CreateIdAttr("UsdPreviewSurface")
    q.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    q.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(rough)
    m.CreateSurfaceOutput().ConnectToSource(q.ConnectableAPI(),"surface")
    return m

def pose(p, xyz):
    x=G.Xformable(p)
    x.MakeMatrixXform().Set(Gf.Matrix4d(*np.asarray(xyz).T.ravel().tolist()))
    x.SetResetXformStack(True)

if a.grasp:
    rec=json.loads(a.info.read_text())
    nodes=[Sdf.Path(x) for x in rec["paths"]]
    frame=rec["states"]["195"]["poses"]
    for p in list(s.Traverse()):
        path=p.GetPath()
        if p.IsA(G.Gprim) and not any(path.HasPrefix(k) for k in nodes):
            p.SetActive(False)
        elif p.IsA(G.Gprim) and G.Imageable(p).ComputePurpose() in ("guide","proxy"):
            p.SetActive(False)
    originals=[np.array(G.Xformable(s.GetPrimAtPath(x)).ComputeLocalToWorldTransform(0)).T for x in nodes]
    for path,original,t,ini in zip(nodes,originals,frame,rec["initial"]):
        pose(s.GetPrimAtPath(path),np.array(t)@np.linalg.inv(ini)@original)
    G.Xform.Define(s,"/Bench/Franka")
    for i,(name,pre,count) in enumerate([("Palm","hand",5),("Left","finger",2),("Right","finger",2)]):
        base=G.Xform.Define(s,"/Bench/Franka/"+name).GetPrim()
        pose(base,frame[-3+i])
        for j in range(count):
            file=HERE/"fixtures/hand"/f"{pre}_{j}.obj"
            mesh=trimesh.load(file,force="mesh",process=False)
            q=G.Mesh.Define(s,str(base.GetPath())+f"/Part{j}")
            transform=np.diag([-1,1,-1] if name=="Left" else [1,-1,-1])
            q.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(mesh.vertices@transform,dtype="f")))
            q.CreateFaceVertexCountsAttr([3]*len(mesh.faces))
            q.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(mesh.faces.ravel().astype("i")))
            q.CreateSubdivisionSchemeAttr("none")
            shade=mat(s,str(q.GetPath())+"/Finish",(.13,.15,.17) if j else (.76,.77,.8),.35)
            S.MaterialBindingAPI.Apply(q.GetPrim()).Bind(shade)
    desk=G.Cube.Define(s,"/Bench/Surface")
    desk.CreateSizeAttr(1.)
    desk.AddTranslateOp().Set((0.,0.,-.012));desk.AddScaleOp().Set((6.,6.,.024))
    S.MaterialBindingAPI.Apply(desk.GetPrim()).Bind(mat(s,"/Bench/TableFinish",(.055,.08,.11),.59))
    target=np.array([0.,0.,.115])
    eye=np.array([-.40,-.242,.213])
    focal=49.
    gain=1.
else:
    bounds=None
    cache=G.BBoxCache(0,["default","render"],useExtentsHint=False)
    with a.info.open() as f:
        for row in csv.DictReader(f):
            if row["id"] in {"desk","riser","clear_clip","document"}:
                continue
            for path in row["paths"].split(";"):
                if not path.strip(): continue
                prim=s.GetPrimAtPath(path.strip())
                if not prim or not prim.IsActive(): continue
                box=cache.ComputeWorldBound(prim).ComputeAlignedRange()
                if bounds is None:
                    bounds=box
                else:
                    bounds.UnionWith(box)
    target=np.asarray(bounds.GetMidpoint())
    width=max(.25,float(max(list(bounds.GetSize())[:2])))
    eye=target+width*np.array([-.12,-.99,1.33])
    focal=40.
    gain=1.7
cam=G.Camera.Define(s,"/Capture/ReviewCamera")
cam.CreateFocalLengthAttr(focal)
cam.CreateHorizontalApertureAttr(36.)
cam.CreateVerticalApertureAttr(22.5)
cam.CreateClippingRangeAttr((.001,100.))
cam.AddTransformOp().Set(look(eye,target))
for i,(where,color,width,power) in enumerate([((-.33,-.38,.58),(1,.94,.85),.45,11),((.52,-.09,.6),(.8,.89,1),.38,7),((-.04,.4,.65),(1,.98,.95),.28,9)]):
    light=L.RectLight.Define(s,f"/Capture/Softbox{i}")
    light.CreateWidthAttr(width);light.CreateHeightAttr(width*.75)
    light.CreateIntensityAttr(power*1080*gain)
    light.CreateColorAttr(color);light.AddTransformOp().Set(look(np.asarray(where)+target,target))
dome=L.DomeLight.Define(s,"/Capture/Fill");dome.CreateIntensityAttr(325.);dome.CreateColorAttr((.87,.91,1.))
v=U.Var.Define(s,"/Capture/Color")
v.CreateSourceNameAttr("LdrColor")
product=U.Product.Define(s,"/Capture/Product")
product.CreateCameraRel().SetTargets([cam.GetPath()])
product.CreateResolutionAttr(Gf.Vec2i(1024,640))
product.CreateOrderedVarsRel().SetTargets([v.GetPath()])
product.GetPrim().CreateAttribute("omni:rtx:rendermode",Sdf.ValueTypeNames.Token).Set("RealTimePathTracing")
s.GetRootLayer().Save()
