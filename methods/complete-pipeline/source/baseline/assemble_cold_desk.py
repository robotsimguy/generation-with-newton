"""Assemble independent assets and check the newly reviewed desk requirements."""
from pathlib import Path
import shutil,sys,json,csv,re
from hashlib import file_digest
from datetime import datetime,timezone
import numpy as np
from pxr import Usd,UsdGeom as G,UsdPhysics as P,UsdShade as M,Sdf,Gf,UsdUtils
from workflow import author_surfaces, check_joints, inspect_behavior, inspection_camera, validate_inventory
root=Path(sys.argv[1]).resolve()
src=Usd.Stage.Open(str(root/'Assets/Generated/Modeled-Desk.usdc'))
layout=json.loads((root/'Assets/Generated/Authored-layout.json').read_text())
inventory=json.loads(Path(sys.argv[2]).read_text())
validate_inventory(inventory)
assert src and G.GetStageMetersPerUnit(src)==1 and G.GetStageUpAxis(src)=='Z'
out=root/'Assets/Objects'
out.mkdir()
output=root/'scene.usd'

def stage_at(path,name):
    s=Usd.Stage.CreateNew(str(path))
    world=G.Xform.Define(s,name).GetPrim()
    s.SetDefaultPrim(world)
    G.SetStageUpAxis(s,'Z')
    G.SetStageMetersPerUnit(s,1)
    return s,world

scene,world=stage_at(output,'/World')
main=G.Xform.Define(scene,'/World/Modeled').GetPrim()
ph=P.Scene.Define(scene,'/World/Physics')
ph.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
ph.CreateGravityMagnitudeAttr(9.81)
G.Scope.Define(scene,'/World/Views')
inspection_camera(scene,'Overview',(0,.025,.085),(.57,-.94,1.04),1.22)
inspection_camera(scene,'Overhead',(0,.032,0),(.03,-.13,1.36),1.15)

def short_object_name(prim):
    prop=prim.GetAttribute('userProperties:blender:object_name')
    if prop and prop.Get():
        return re.sub(r'\.\d{3}$','',prop.Get())

def mapped_body(r,n):
    matches=[p for p in r.GetChildren() if short_object_name(p)==n]
    assert len(matches)==1,(n,matches,r)
    return matches[0]

def bake_material_links(s,sp,dst):
    scoped=G.Scope.Define(s,dst.GetPath().AppendChild('Looks')).GetPrim()
    for p in Usd.PrimRange(sp):
        binding=M.MaterialBindingAPI(p)
        old=binding.GetDirectBinding().GetMaterial()
        if not old:continue
        orig=old.GetPath()
        local=scoped.GetPath().AppendChild(orig.name)
        if not s.GetPrimAtPath(local):
            assert Sdf.CopySpec(src.GetRootLayer(),orig,s.GetRootLayer(),local)
            for q in Usd.PrimRange(s.GetPrimAtPath(local)):
                for attr in q.GetAttributes():
                    if attr.GetTypeName()==Sdf.ValueTypeNames.Asset and attr.Get():
                        name=Path(attr.Get().path).name
                        target=(root/'Assets/Generated/textures'/name)
                        assert target.is_file(),name
                        attr.Set(Sdf.AssetPath('../Generated/textures/'+name))
        target_path=p.GetPath().ReplacePrefix(sp.GetPath(),dst.GetPath())
        target=s.GetPrimAtPath(target_path)
        M.MaterialBindingAPI.Apply(target).Bind(M.Material.Get(s,local))

def rigid(prim,mass,colliders):
    P.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True)
    bb=G.BBoxCache(0,['default','render','proxy','guide'])
    components=[]
    for shape in colliders:
        a=shape
        while a and a!=prim and not a.IsPseudoRoot():a=a.GetParent()
        if a!=prim:continue
        r=bb.ComputeRelativeBound(shape,prim).ComputeAlignedRange()
        dims=np.maximum(np.asarray(r.GetSize(),float),.00035)
        xyz=np.asarray(r.GetMidpoint(),float)
        components.append((np.prod(dims),dims,xyz))
    assert components,prim.GetPath()
    weights=[comp[0] for comp in components]
    com=np.average([comp[2] for comp in components],axis=0,weights=weights)
    inertia=np.zeros(3)
    for weight,dx,center in components:
        m=mass*weight/sum(weights)
        q=dx**2/12+(center-com)**2
        inertia+=m*(q.sum()-q)
    mp=P.MassAPI.Apply(prim)
    mp.CreateMassAttr(mass)
    mp.CreateCenterOfMassAttr(Gf.Vec3f(*com))
    mp.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))

def author_rigid(s,asset,key,spec):
    e=asset.GetPath()
    collision=[]
    phys=M.Material.Define(s,e.AppendChild('Contact'))
    mp=P.MaterialAPI.Apply(phys.GetPrim())
    surface=key in {'Worktop','Organizer','PhoneShelf','SmallWoodStand'}
    mp.CreateStaticFrictionAttr(.52 if surface else .44)
    mp.CreateDynamicFrictionAttr(.40 if surface else .33)
    mp.CreateRestitutionAttr(.03)
    for p in Usd.PrimRange(asset):
        a=p.GetAttribute('userProperties:Collider')
        if a and a.Get():
            shapes=[child for child in Usd.PrimRange(p) if child.IsA(G.Mesh)]
            assert len(shapes)==1,p
            shape=shapes[0]
            P.CollisionAPI.Apply(shape).CreateCollisionEnabledAttr(True)
            P.MeshCollisionAPI.Apply(shape).CreateApproximationAttr(a.Get())
            M.MaterialBindingAPI.Apply(shape).Bind(phys,materialPurpose='physics')
            collision.append(shape)
    if spec['behavior']=='rigid':
        rigid(asset,spec['mass'],collision)
    elif spec['behavior']=='articulated':
        bodies={n:mapped_body(asset,n) for n in spec['bodies']}
        for key_name,b in bodies.items():rigid(b,spec['bodies'][key_name],collision)
        for j in layout['joints'][key]:
            first=next(b for b in bodies.values() if short_object_name(b)==re.sub(r'\.\d{3}$','',j['base']))
            second=next(b for b in bodies.values() if short_object_name(b)==re.sub(r'\.\d{3}$','',j['child']))
            joint=P.RevoluteJoint.Define(s,e.AppendChild(j['name']))
            joint.CreateBody0Rel().SetTargets([first.GetPath()])
            joint.CreateBody1Rel().SetTargets([second.GetPath()])
            xf=G.XformCache(0)
            a=xf.GetLocalToWorldTransform(first)
            b=xf.GetLocalToWorldTransform(second)
            pt=a.GetInverse().Transform(b.ExtractTranslation())
            joint.CreateLocalPos0Attr(Gf.Vec3f(pt))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0))
            joint.CreateLocalRot0Attr(Gf.Quatf(1))
            joint.CreateLocalRot1Attr(Gf.Quatf(1))
            joint.CreateAxisAttr(j['axis'])
            joint.CreateLowerLimitAttr(j['limits'][0])
            joint.CreateUpperLimitAttr(j['limits'][1])
            joint.CreateCollisionEnabledAttr(False)
        # Newton resolves the joint tree directly from the first body.
        P.ArticulationRootAPI.Apply(first)

def author_soft(s,asset,key):
    # The Complete pipeline's generic deformable schema writer is used
    # unchanged. Rehome the material into the object's reusable namespace.
    data=author_surfaces(s,{key:asset},{key:[layout['surfaces'][key]]})
    prim=s.GetPrimAtPath(data[key][0]['mesh'])
    old_path=prim.GetRelationship('material:binding:physics').GetTargets()[0]
    new_path=asset.GetPath().AppendChild('Contact')
    lyr=s.GetRootLayer()
    assert Sdf.CopySpec(lyr,old_path,lyr,new_path)
    M.MaterialBindingAPI.Apply(prim).Bind(M.Material.Get(s,new_path),materialPurpose='physics')
    s.RemovePrim('/World')

reports={}
assets={}
for key,item in inventory.items():
    sp=src.GetPrimAtPath('/World/'+key)
    assert sp and sp.GetAttribute('userProperties:id').Get()==key
    dest=out/(key+'.usd')
    sys.stdout.write(f'Assembling {key}\n')
    s,asset=stage_at(dest,'/Asset')
    assert Sdf.CopySpec(src.GetRootLayer(),sp.GetPath(),s.GetRootLayer(),asset.GetPath())
    asset=s.GetDefaultPrim()
    x=G.Xformable(asset)
    x.ClearXformOpOrder()
    for a in list(asset.GetAttributes()):
        if a.GetName().startswith('xformOp:'):asset.RemoveProperty(a.GetName())
    bake_material_links(s,sp,asset)
    obj=layout['objects'][key]
    if obj['behavior']=='deformable':
        author_soft(s,asset,key)
    else:
        author_rigid(s,asset,key,obj)
    s.GetRootLayer().Save()
    placed=G.Xform.Define(scene,main.GetPath().AppendChild(key))
    placed.GetPrim().GetReferences().AddReference('./'+dest.relative_to(root).as_posix())
    placed.GetPrim().SetDisplayName(item['title'])
    placed.AddTranslateOp().Set(Gf.Vec3d(*item['location_m']))
    placed.AddRotateZOp().Set(item['yaw_deg'])
    found=inspect_behavior(placed.GetPrim(),item['required_behavior'])
    check_joints(asset,placed.GetPrim())
    reports[key]={'prim':str(placed.GetPath()),'requirement':item['required_behavior'],**found}
    assets[key]=str(placed.GetPath())
scene.GetRootLayer().Save()
layers,deps,missing=UsdUtils.ComputeAllDependencies(str(output))
if missing or not all(Path(p).resolve().is_relative_to(root) for p in [*(layer.realPath for layer in layers),*deps]):
    raise ValueError((deps,missing))
report={'stage':str(output.name),'assets':len(assets),'layers':len(layers),'local_dependencies':len(deps),
        'utc':datetime.now(timezone.utc).isoformat(),'camera_source':'desk.mp4 main-left only',
        'physics':'static USD checks only','failed':[k for k,v in reports.items() if v['issues']],'objects':reports}
(root/'Behavior-Report.json').write_text(json.dumps(report,indent=2)+'\n')
shutil.copy2(sys.argv[2],root/'Review.json')
map_ids={
'desk':'Worktop','riser':'BackShelf','document':'ShelfDocument','clear_clip':'ClearStand','organizer':'Organizer',
'phone_ledge':'PhoneShelf','narrow_stand':'SmallWoodStand','stand_foot':'SmallWoodStand/Slotted_foot',
'phone':'Handset','headphone_band':'Headphones','silver_flat':'SilverUnit','open_tin':'PartsTin','dark_insert':'DarkTool',
'chrome_case':'ChromeCase','chrome_insert':'OvalModule','power_bank':'PowerBank','earbud_case_active':'ChargingCase',
'earbud_case_other':'SpareCase','earbud_left':'EarbudL','earbud_right':'EarbudR','tracker':'KeyFob','glasses':'Sunglasses',
'glasses_wrap':'GlassesSleeve','cloth':'Cloth','gray_sleeve':'DarkPouch','orb':'GoldWire','bust':'WhiteStand',
'blue_bottle':'BlueBottle','placard':'NarrowBox'}
with (root/'mapping.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,['id','paths','notes'])
    w.writeheader()
    for ident,k in map_ids.items():
        asset_name=k.split('/')[0]
        if asset_name not in inventory or ident=='stand_foot':
            continue
        target='/World/Modeled/'+k
        assert scene.GetPrimAtPath(target),target
        msg=inventory[asset_name]['note']
        if ident=='stand_foot':msg='Integrated stand component. Rigid body shared with narrow stand.'
        w.writerow({'id':ident,'paths':target,'notes':msg})
with (root/'review-crosswalk.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['title','path','behavior','source_frame','evidence'])
    for k,item in inventory.items():w.writerow([item['title'],assets[k],item['required_behavior']['kind'],item['frame'],item['note']])
print('assembled',len(assets),'layers',len(layers),'dependencies',len(deps),'failed',report['failed'])
