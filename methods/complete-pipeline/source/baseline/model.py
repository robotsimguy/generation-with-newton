"""Create editable geometry and export a USD visual layer. All dimensions use metres."""
from pathlib import Path
import json
from math import cos,sin,pi,radians,sqrt
import bpy
import numpy as np
from mathutils import Vector

out=Path.cwd()
inventory=json.loads((out/'geometry/Review.json').read_text())
bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
scene.unit_settings.system='METRIC'
scene.unit_settings.scale_length=1
scene.view_settings.view_transform='AgX'
scene.render.engine='CYCLES'
scene.cycles.samples=18
scene.cycles.use_denoising=True
scene.render.resolution_x=1440
scene.render.resolution_y=1000
scene.render.resolution_percentage=100
scene.world=bpy.data.worlds.new('Neutral studio')
scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.27,.31,.36,1)
scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.32
generated=out/'scene/Assets/Generated'
generated.mkdir(parents=True,exist_ok=True)
tex=generated/'textures'
tex.mkdir(exist_ok=True)
parts=bpy.data.collections.new('Desk objects')
scene.collection.children.link(parts)
author={'objects':{},'joints':{},'surfaces':{}}
materials={}
active=None
primary=None

def put(o,parent):
    for c in list(o.users_collection): c.objects.unlink(o)
    parts.objects.link(o)
    if parent: o.parent=parent
    return o

def mat(name,c,rough=.42,metal=0,transmission=0,coat=0):
    m=bpy.data.materials.new(name)
    m.diffuse_color=(*c,1)
    m.use_nodes=True
    n=m.node_tree.nodes.get('Principled BSDF')
    for k,v in {'Base Color':(*c,1),'Roughness':rough,'Metallic':metal,'Transmission Weight':transmission,'Coat Weight':coat}.items():n.inputs[k].default_value=v
    materials[name]=m
    return m

def image_tint(m,style):
    rng=np.random.default_rng(75 if style=='wood' else 22)
    u,v=np.meshgrid(np.linspace(0,1,768,dtype=np.float32),np.linspace(0,1,768,dtype=np.float32))
    if style=='wood':
        phase=150*v+5*np.sin(u*6)+2*np.sin(u*14+v*20)+1.5*np.sin(v*30+u*22)
        t=.79+.09*np.sin(phase)+.04*np.sin(phase*2.8)+.027*rng.normal(size=u.shape)+.055*np.sin(v*56.8)
        rgb=np.stack([.50*t,.217*t,.073*t],axis=2)
    else:
        a=((u+v)*75)%1
        b=((u-v)*75)%1
        direction=np.mod(np.floor((u+v)*75)-np.floor((u-v)*75),2)==0
        t=.019+np.where(direction,.017*np.sin(np.pi*a)**2,.016*np.sin(np.pi*b)**2)
        rgb=np.stack([t*.76,t*.85,t],axis=2)
    data=np.concatenate([np.clip(rgb,0,1),np.ones((*u.shape,1))],axis=2)
    img=bpy.data.images.new(style.title()+'Color',width=768,height=768,alpha=False)
    img.colorspace_settings.name='sRGB'
    img.pixels.foreach_set(data.astype(np.float32).ravel())
    img.filepath_raw=str(tex/(style+'Color.png'))
    img.file_format='PNG'
    img.save()
    img.pack()
    nodes=m.node_tree.nodes
    image=nodes.new('ShaderNodeTexImage')
    image.image=img
    m.node_tree.links.new(image.outputs['Color'],nodes.get('Principled BSDF').inputs['Base Color'])

wood=mat('Honey walnut veneer',(.49,.21,.067),.32,coat=.34)
image_tint(wood,'wood')
endwood=mat('Amber edge grain',(.37,.145,.043),.36,coat=.28)
mat('Wood recessed finish',(.30,.116,.035),.47)
image_tint(mat('Carbon twill',(.025,.028,.032),.43),'weave')
mat('Dark anodized frame',(.017,.021,.027),.34,.72)
mat('Screen glass',(.004,.007,.012),.105,.15,coat=.65)
mat('Polished chrome',(.54,.58,.62),.20,.91)
mat('Soft touch silicone',(.034,.037,.046),.64)
mat('Graphite polymer',(.019,.022,.029),.37)
mat('White polymer',(.88,.86,.81),.29,coat=.38)
mat('Off white ceramic',(.80,.83,.84),.30,coat=.2)
mat('Cool satin aluminium',(.45,.49,.54),.34,.86)
mat('Pale magnetic ring',(.62,.64,.66),.41)
mat('Smoke tinted acrylic',(.048,.048,.054),.21,.14,.28,coat=.32)
mat('Black acetate',(.032,.028,.022),.26,coat=.22)
mat('Gray leather',(.050,.054,.061),.72)
mat('Black leather',(.023,.027,.032),.79)
mat('Bone microfiber',(.62,.66,.64),.91)
mat('Paper',(.76,.72,.69),.68)
mat('Warm paper shadow',(.44,.42,.39),.74)
mat('Clear acrylic',(.66,.78,.88),.12,0,.80)
mat('Translucent blue PET',(.016,.24,.62),.25,0,.56)
mat('Blue cap',(.025,.35,.74),.62)
mat('Brushed gold',(.63,.36,.081),.27,.81)
mat('Port interior',(.014,.018,.020),.58)
mat('Warm green LED',(.20,.68,.47),.34)
mat('Headphone fabric',(.059,.065,.076),.76)

def finish(o,name,parent,m):
    put(o,parent)
    o.name=name
    o.data.materials.append(materials[m])
    return o

def empty(name,pos=(0,0,0),parent=None):
    o=put(bpy.data.objects.new(name,None),parent)
    o.empty_display_size=.012
    o.location=pos
    return o

def mesh(name,pts,faces,material,parent,smooth=False):
    data=bpy.data.meshes.new(name)
    data.from_pydata(pts,[],faces)
    data.update()
    obj=finish(bpy.data.objects.new(name,data),name,parent,material)
    if smooth:
        for poly in obj.data.polygons:poly.use_smooth=True
    return obj

def bpy_setactive(o):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active=o

def register(o, approximate='convexHull'):
    if approximate:
        o['Collider']=approximate
    return o

def box(n,p,d,m,parent=None,bevel=.0018,collider=None,rot=None):
    parent=parent or primary
    bpy.ops.mesh.primitive_cube_add(size=1)
    o=bpy.context.object
    o.dimensions=d
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    finish(o,n,parent,m)
    o.location=p
    if rot:o.rotation_euler=rot
    if bevel:
        b=o.modifiers.new('Rounded milled edges','BEVEL')
        b.width=min(bevel,min(d)*.47)
        b.segments=4
        b=o.modifiers.new('Face weighted edge normals','WEIGHTED_NORMAL')
        b.keep_sharp=True
    return register(o,collider)

def ell(n,p,scale,m,parent=None,rot=None,collider=None):
    parent=parent or primary
    bpy.ops.mesh.primitive_uv_sphere_add(segments=32,ring_count=16)
    o=bpy.context.object
    o.scale=scale
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    finish(o,n,parent,m)
    o.location=p
    if rot:o.rotation_euler=rot
    for poly in o.data.polygons:poly.use_smooth=True
    return register(o,collider)

def rod(n,start,end,r,m,parent=None,collider=None,vert=28):
    parent=parent or primary
    a,b=Vector(start),Vector(end)
    bpy.ops.mesh.primitive_cylinder_add(vertices=vert,radius=r,depth=(b-a).length)
    o=finish(bpy.context.object,n,parent,m)
    o.location=(a+b)*.5
    o.rotation_euler=(b-a).to_track_quat('Z','Y').to_euler()
    for poly in o.data.polygons:poly.use_smooth=len(poly.vertices)==4
    return register(o,collider)

def path(n,points,r,m,parent=None,closed=False,sides=8):
    parent=parent or primary
    d=bpy.data.curves.new(n,'CURVE')
    d.dimensions='3D'
    d.resolution_u=8
    d.bevel_depth=r
    d.bevel_resolution=max(1,sides//4)
    d.use_fill_caps=True
    sp=d.splines.new('POLY')
    sp.points.add(len(points)-1)
    for point,xyz in zip(sp.points,points):
        point.co=(*xyz,1)
    sp.use_cyclic_u=closed
    o=finish(bpy.data.objects.new(n,d),n,parent,m)
    bpy_setactive(o)
    bpy.ops.object.convert(target='MESH')
    return bpy.context.object

def loop(n,c,rx,ry,r,m,parent=None,plane='XY'):
    pts=[]
    for i in range(64):
        a=2*pi*i/64
        u,v=rx*cos(a),ry*sin(a)
        pts.append((c[0]+u,c[1]+v,c[2]) if plane=='XY' else (c[0]+u,c[1],c[2]+v))
    return path(n,pts,r,m,parent,True)

def shell(n,p,rxy,dz,width,m,parent=None):
    # Curved planar lip with a central opening. A 48-sector annulus leaves the aperture clear.
    parent=parent or primary
    count=48
    verts=[]
    for z in (p[2]-dz/2,p[2]+dz/2):
        for inner in (0,width):
            verts.extend((p[0]+(rxy[0]-inner)*cos(2*pi*i/count),
                          p[1]+(rxy[1]-inner)*sin(2*pi*i/count),z) for i in range(count))
    faces=[]
    for i in range(count):
        j=(i+1)%count
        for a,b in [(0,2),(2,3),(3,1),(1,0)]: faces.append((a*count+i,b*count+i,b*count+j,a*count+j))
    return mesh(n,verts,faces,m,parent,True)

def label(n,txt,pos,size,m,parent=None,rot=None):
    parent=parent or primary
    curve=bpy.data.curves.new(n,'FONT')
    curve.body=txt
    curve.size=size
    curve.extrude=.00004
    curve.align_x='CENTER'
    o=finish(bpy.data.objects.new(n,curve),n,parent,m)
    o.location=pos
    if rot:o.rotation_euler=rot
    bpy_setactive(o)
    bpy.ops.object.convert(target='MESH')

def key(k):
    global active,primary
    active=k
    i=inventory[k]
    o=empty(k,i['location_m'])
    o.rotation_euler.z=radians(i['yaw_deg'])
    kind=i['required_behavior']['kind']
    o['id']=k
    o['description']=i['note']
    author['objects'][k]={'behavior':kind,'mass':i['mass_kg'],'bodies':{}}
    primary=o
    return o

def body(n,loc,mass):
    o=empty(n,loc,primary)
    author['objects'][active]['bodies'][n]=mass
    return o

def hinge(n,a,b,axis,low,high):
    author['joints'].setdefault(active,[]).append(dict(name=n,base=a.name,child=b.name,axis=axis,limits=[low,high],pivot=list(b.location)))

def soft(n,dx,dy,m,thick,young,mass,bend=3e-6,fold=0.0,inflate=.001,nx=21,ny=13):
    pts=[]
    for j in range(ny):
        v=(j/(ny-1)-.5)
        for i in range(nx):
            u=(i/(nx-1)-.5)
            z=.003+inflate*(1+cos(2*pi*u)*cos(pi*v))+fold*max(abs(v)-.27,0)
            pts.append((u*dx*(1-.10*abs(v)),v*dy,z))
    arr=[]
    for j in range(ny-1):
        for i in range(nx-1):
            a=j*nx+i
            arr.extend([(a,a+1,a+nx+1),(a,a+nx+1,a+nx)])
    o=mesh(n,pts,arr,m,primary,True)
    author['surfaces'][active]=dict(name=n,visible=True,points=pts,rest=pts,faces=arr,thickness_m=thick,young_pa=young,mass_kg=mass,bend_n=bend,stage_thickness=True)
    return o

def colbox(n,p,d,m,parent=None,bevel=.0018):
    return box(n,p,d,m,parent,bevel,'convexHull')

key('Worktop')
colbox('Rounded work surface',(0,0,-.020),(1.10,.72,.040),'Carbon twill',bevel=.019)
for x in [-.46,.46]:box('Dark support', (x,.245,-.272),(.035,.037,.465),'Dark anodized frame',bevel=.006)

key('BackShelf')
colbox('Raised shelf',(0,.251,.253),(1.03,.176,.025),'Dark anodized frame',bevel=.008)
for x in [-.464,.464]:
    for y in [.177,.324]:colbox('Square section leg',(x,y,.123),(.016,.016,.246),'Dark anodized frame',bevel=.002)
    colbox('Support rail',(x,.250,.017),(.018,.150,.020),'Dark anodized frame')

key('Organizer')
colbox('Tray floor',(0,-.032,.006),(.359,.260,.012),'Honey walnut veneer',bevel=.003)
colbox('Front solid edge',(0,-.157,.012),(.359,.012,.019),'Amber edge grain')
for x in [-.175,.175]:colbox('Milled side boundary',(x,-.032,.011),(.010,.255,.021),'Honey walnut veneer')
colbox('Lower upright',(-.001,.089,.088),(.359,.018,.176),'Honey walnut veneer',bevel=.004)
# Dark opening through the upper right wing, shaped with separate rails.
colbox('Raised left panel',(-.104,.089,.187),(.153,.018,.082),'Honey walnut veneer',bevel=.006)
colbox('Overhanging upper rail',(.057,.089,.218),(.242,.018,.026),'Honey walnut veneer',bevel=.009)
colbox('Slotted lower rail',(.117,.090,.182),(.113,.019,.016),'Honey walnut veneer',bevel=.004)
colbox('Upper shoulder',(.013,.089,.185),(.097,.018,.029),'Honey walnut veneer',bevel=.006)
rod('Wood hanging peg',(-.030,.079,.184),(-.030,.042,.184),.0065,'Amber edge grain',collider='convexHull')
for x in [.008,.161]:
    for y in [-.127,-.103]:
        rod('Small dark screw well',(x,y,.012),(x,y,.0128),.0036,'Wood recessed finish')
# Rear brackets carry the phone ledge and do not conceal its removability.
for x in [.020,.145]:colbox('Shelf mounting block',(x,.058,.062),(.022,.060,.016),'Amber edge grain')
box('Recess grain surface',(.075,-.071,.0119),(.163,.135,.0016),'Wood recessed finish',bevel=.0004)
loop('Round routing recess',(-.112,-.095,.013),.008,.008,.001,'Amber edge grain')

key('PhoneShelf')
colbox('Shallow ledge slab',(0,0,-.003),(.170,.093,.012),'Honey walnut veneer',bevel=.0045)
for y in [-.044,.044]:colbox('Long raised wooden lip',(0,y,.004),(.166,.008,.009),'Honey walnut veneer',bevel=.002)
for x in [-.078,.078]:colbox('Rounded short ledge lip',(x,0,.003),(.009,.085,.008),'Amber edge grain')

key('SmallWoodStand')
colbox('Slotted foot',(0,0,.009),(.085,.069,.018),'Amber edge grain',bevel=.004)
colbox('Rounded upramp',(0,.012,.052),(.086,.012,.093),'Honey walnut veneer',bevel=.005, ) 
box('Black insertion slot',(0,-.015,.019),(.064,.006,.001),'Port interior')

key('Handset')
colbox('Silver frame',(0,0,.005),(.148,.072,.010),'Polished chrome',bevel=.0046)
box('Glossy flush display',(0,0,.0105),(.143,.068,.0017),'Screen glass',bevel=.0007)
box('Screen speaker slot',(-.058,0,.0115),(.003,.013,.00065),'Port interior',bevel=.00025)
for y in [-.019,-.004,.012]:
    box('Side button',(y,-.0362,.005),(.009,.002,.003),'Cool satin aluminium',bevel=.00065)
box('Bottom USB port',(.074,0,.005),(.0009,.011,.004),'Port interior',bevel=.0004)

key('Headphones')
base=body('Band',(0,0,.013),.105)
oval=[(.066*cos(a*pi/24),.053*sin(a*pi/24),.049+.004*cos(a*pi/24)) for a in range(24)]
path('Curved graphite headband',oval,.0075,'Graphite polymer',base)
path('Headband inner padding',[(x*.96,y*.90,z-.004) for x,y,z in oval[3:-3]],.006,'Headphone fabric',base)
for i,(a,b) in enumerate(zip(oval[::2],oval[2::2])):
    rod(f'Band segment collider {i}',a,b,.005,'Graphite polymer',base,'convexHull')
for s in [-1,1]:
    piece=body('LeftCup' if s<0 else 'RightCup',(s*.065,0,.033),.0615)
    colbox('Oval shell',(0,-.004,.004),(.043,.063,.032),'Graphite polymer',piece,.012)
    box('Metal cup seam',(0,-.004,.0175),(.039,.057,.003),'Cool satin aluminium',piece,.001)
    ell('Soft ear cushion',(0,.001,-.009),(.025,.034,.011),'Headphone fabric',piece)
    box('Headphone hinge trim',(0,.028,.022),(.012,.018,.009),'Dark anodized frame',piece)
    hinge('LeftSwivel' if s<0 else 'RightSwivel',base,piece,'Z',-45,70)

def case(k,w,d,h,mass,finish_name='White polymer',angle=90):
    key(k)
    b=body('Base',(0,0,0),mass*.79)
    l=body('Lid',(0,d*.45,h),mass*.21)
    # Shape includes a shallow central cavity and molded pocket rims.
    colbox('Case base shell',(0,0,h*.39),(w,d,h*.78),finish_name,b,.0058)
    for x in [-w*.468,w*.468]:
        colbox('Cavity sidewall',(x,0,h*.849),(w*.068,d*.92,h*.275),finish_name,b,.0017)
    for y in [-d*.445,d*.445]:
        colbox('Cavity lengthwall',(0,y,h*.848),(w*.945,d*.109,h*.276),finish_name,b,.0013)
    for x in [-w*.228,w*.228]:
        shell('Ear seat rim',(x,-d*.023,h*.796),(w*.20,d*.34),.0018,.0025,'Off white ceramic',b)
        ell('Ear pocket shadow',(x,-d*.023,h*.785),(w*.146,d*.22,.0007),'Pale magnetic ring',b)
        for xx in [-.0027,.0027]:
            ell('Gold contact',(x+xx,.0001,h*.796),(.0012,.0012,.0006),'Brushed gold',b)
    ell('Charge status lamp',(0,-d*.499,h*.57),(.00125,.0006,.00106),'Warm green LED',b)
    box('Charging socket',(0,-d*.33,.0005),(.0085,.004,.0011),'Port interior',b,.0005)
    rod('Hinge barrel',(-w*.36,d*.45,h),(w*.36,d*.45,h),.0013,'Cool satin aluminium',b)
    # Closed lid geometry sits against the top rim. In the observed open
    # state the same geometry rotates rigidly about the rear hinge axis.
    a=-radians(angle)
    co,si=cos(a),sin(a)
    def rot(p):return (p[0],p[1]*co-p[2]*si,p[1]*si+p[2]*co)
    colbox('Lid cap',rot((0,-d*.45,.0043)),(w*.983,d*.98,.0086),finish_name,l,.0037).rotation_euler.x=a
    for x in [-w*.226,w*.226]:
        ell('Lid inner mold',rot((x,-d*.44,.0006)),(w*.18,d*.28,.0011),'Off white ceramic',l,(a,0,0))
    hinge('Opening',b,l,'X',-max(6,112-angle),max(angle,7))

case('ChargingCase',.059,.036,.020,.045,angle=87)
case('SpareCase',.047,.032,.022,.041,angle=0)
case('ChromeCase',.052,.049,.028,.051,'Polished chrome',angle=0)
box('Smoke lid insert',(0,-.024,.009),(.043,.039,.0025),'Smoke tinted acrylic',bpy.data.objects['Lid.002'],bevel=.0011)
ell('Chrome emblem',(0,-.024,.0106),(.005,.005,.00063),'Off white ceramic',bpy.data.objects['Lid.002'])

for s,k in [(-1,'EarbudL'),(1,'EarbudR')]:
    key(k)
    ell('Ear head',(s*.002,.004,.009),(.010,.008,.0086),'White polymer',collider='convexHull')
    ell('Soft replaceable tip',(s*.010,.004,.009),(.0058,.0053,.0060),'Off white ceramic',collider='convexHull')
    ell('Speaker aperture',(s*.0148,.004,.009),(.0012,.0024,.0025),'Port interior')
    colbox('Curved stem',(0,-.007,.006),(.0071,.025,.0092),'White polymer',bevel=.003)
    box('Charge strip',(0,-.018,.006),(.0067,.0022,.0091),'Cool satin aluminium',bevel=.0009)
    ell('Mic grille',(s*.0034,-.004,.009),(.0006,.0018,.0011),'Port interior')

key('PowerBank')
colbox('Satin outer body',(0,0,.0065),(.097,.065,.013),'Off white ceramic',bevel=.0056)
box('White charge face',(0,0,.0131),(.094,.062,.0011),'White polymer',bevel=.0005)
loop('Magnetic inset ring',(.010,0,.0141),.0231,.0231,.00095,'Pale magnetic ring')
box('Alignment strip',(-.024,0,.0141),(.014,.0034,.0008),'Pale magnetic ring')
for y in [-.009,-.005,-.001,.003]:ell('Status dot',(.047,y,.0043),(.0007,.00063,.00063),'Warm green LED')
box('USB inlet',(.049,.014,.006),(.001,.010,.0033),'Port interior')
label('Small housing marks','M A G N E T I C',(-.026,-.020,.014),.003,'Pale magnetic ring',rot=(0,0,pi/2))

key('KeyFob')
colbox('Tapered white tab',(0,-.013,.003),(.019,.037,.006),'White polymer',bevel=.0029)
rod('Round tag',(0,.013,0),(0,.013,.006),.0158,'White polymer',collider='convexHull')
rod('Black tag face',(0,.013,.0061),(0,.013,.0067),.0129,'Graphite polymer')
loop('Cord eyelet',(0,-.030,.004),.00225,.0021,.00078,'Cool satin aluminium')

key('Sunglasses')
frame=body('Frame',(0,0,.010),.024)
for x in [-.032,.032]:
    ell('Dark curved lens',(x,0,.010),(.027,.021,.0031),'Smoke tinted acrylic',frame,collider='convexHull')
    loop('Gloss acetate rim',(x,0,.010),.029,.0222,.0019,'Black acetate',frame)
    box('Frame hinge block',(x*1.89,.002,.005),(.009,.008,.010),'Black acetate',frame)
path('Nose bridge',[(-.013,-.003,.011),(-.007,0,.015),(0,.002,.015),(.007,0,.015),(.013,-.003,.011)],.0023,'Black acetate',frame)
for sign in [-1,1]:
    temp=body('LeftTemple' if sign<0 else 'RightTemple',(sign*.062,sign*.004,.008),.0045)
    pts=[(0,0,0),(-sign*.031,-.001,0),(-sign*.083,sign*.008,-.0015),(-sign*.111,sign*.011,-.004)]
    path('Tapered spectacle temple',pts,.0026,'Black acetate',temp)
    for a,b in zip(pts[:-1],pts[1:]):rod('Temple rigid core',a,b,.0019,'Black acetate',temp,'convexHull')
    hinge('LeftOpening' if sign<0 else 'RightOpening',frame,temp,'Z',-93 if sign<0 else -3,3 if sign<0 else 93)

key('GlassesSleeve')
soft('Sleeve curved front',.166,.080,'Black leather',.0014,22e6,.027,.00024,fold=.030,inflate=.006)
for y in [-.034,.034]:
    path('Stitched seam',[(-.078+i*.006,y,.008) for i in range(27)],.00055,'Graphite polymer')
box('Snap closure lip',(-.020,0,.014),(.121,.018,.004),'Black leather',bevel=.0017)
ell('Snap head',(.002,0,.0165),(.0032,.0032,.0013),'Cool satin aluminium')

key('SilverUnit')
colbox('Thin alloy shell',(0,0,.0039),(.083,.050,.0078),'Cool satin aluminium',bevel=.0035)
box('Two-piece parting line',(0,0,.0011),(.081,.0505,.0011),'Soft touch silicone',bevel=.00045)
box('Side recess',(.041,0,.0042),(.001,.012,.0022),'Port interior',bevel=.0004)

key('PartsTin')
colbox('Shallow tin bottom',(0,0,.0018),(.081,.059,.0036),'Soft touch silicone')
for y in [-.029,.029]:colbox('Raised chrome rim',(0,y,.0039),(.080,.002,.0078),'Polished chrome',bevel=.0008)
for x in [-.040,.040]:colbox('Rounded rim return',(x,0,.0039),(.002,.058,.0078),'Polished chrome',bevel=.00085)

key('WhiteStand')
rod('Pedestal foot',(0,0,.001),(0,0,.012),.050,'Off white ceramic',collider='convexHull')
rod('Pedestal upright',(0,0,.012),(0,0,.062),.014,'Off white ceramic',collider='convexHull')
ell('Shoulders',(0,.000,.056),(.029,.019,.014),'Off white ceramic',collider='convexHull')
ell('Neck',(0,0,.074),(.015,.015,.024),'Off white ceramic',collider='convexHull')
ell('Sculpted skull',(0,.001,.105),(.020,.023,.032),'Off white ceramic',collider='convexHull')
ell('Face jaw',(0,-.012,.096),(.0175,.014,.021),'Off white ceramic')
ell('Nose bridge',(0,-.0235,.108),(.006,.007,.012),'Off white ceramic')
for s in (-1,1):
    ell('Ear',(s*.019,0,.109),(.0045,.0046,.007),'Off white ceramic')
    path('Eye lid',[(s*.003+s*i*.00135,-.024+.0002*i,.114+sin(pi*i/7)*.0012) for i in range(8)],.0007,'Off white ceramic')

key('BlueBottle')
colbox('Faceted clear blue reservoir',(0,0,.042),(.024,.023,.084),'Translucent blue PET',bevel=.009)
rod('Bottle throat',(0,0,.080),(0,0,.095),.009,'Translucent blue PET')
rod('Blue screw cap',(0,0,.094),(0,0,.107),.0093,'Blue cap',collider='convexHull')
for i in range(24):
    a=i*pi/12
    rod('Knurled cap line',(.00915*cos(a),.00915*sin(a),.096),(.00915*cos(a),.00915*sin(a),.105),.00028,'Blue cap',vert=8)

key('GoldWire')
rod('Gold plinth',(0,0,0),(0,0,.007),.031,'Brushed gold',collider='convexHull')
rod('Crown stem',(0,0,.006),(0,0,.073),.0025,'Brushed gold',collider='convexHull')
crown=[(.045*cos(i*pi/4),.045*sin(i*pi/4),.091+.006*(i%2)) for i in range(8)]
loop('Wire equator',(0,0,.092),.044,.044,.0011,'Brushed gold')
for i,a in enumerate(crown):
    c=crown[(i+3)%len(crown)]
    rod('Crown spoke',a,(0,0,.057),.00095,'Brushed gold',collider='convexHull',vert=12)
    rod('Upper star lacing',a,c,.0007,'Brushed gold',vert=12)
    rod('Top cage strut',a,(0,0,.123),.00088,'Brushed gold',vert=12)

scene.render.image_settings.file_format='PNG'
def aim(o,point):o.rotation_euler=(Vector(point)-o.location).to_track_quat('-Z','Y').to_euler()
def make_camera(n,location,target,scale):
    d=bpy.data.cameras.new(n)
    d.type='ORTHO'
    d.ortho_scale=scale
    o=bpy.data.objects.new(n,d)
    scene.collection.objects.link(o)
    o.location=location
    aim(o,target)
    return o
scene.camera=make_camera('Desk three-quarter',(.57,-.94,1.04),(0,.025,.085),1.22)
make_camera('Desk overhead',(.03,-.13,1.36),(0,.032,0),1.15)
make_camera('Desk details',(-.03,-.76,.77),(-.046,-.019,.048),.78)
for n,pos,target,e,size,color in [
    ('Large softbox',(-.51,-.29,1.0),(0,0,.060),72,.80,(1,.84,.71)),
    ('Cool fill',(.63,-.25,.71),(0,0,.10),46,.56,(.72,.83,1)),
    ('Rear edge',(.18,.59,.70),(0,.02,.10),36,.55,(1,.91,.83)),
]:
    d=bpy.data.lights.new(n,'AREA')
    d.energy=e
    d.size=size
    d.color=color
    o=bpy.data.objects.new(n,d)
    scene.collection.objects.link(o)
    o.location=pos
    aim(o,target)
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type=='VIEW_3D':
            area.spaces.active.region_3d.view_perspective='CAMERA'
            area.spaces.active.shading.color_type='MATERIAL'
bpy.ops.wm.save_as_mainfile(filepath=str(generated/'Desk.blend'))
(generated/'Authored-layout.json').write_text(json.dumps(author,indent=2)+'\n')
bpy.ops.wm.usd_export(filepath=str(generated/'Modeled-Desk.usdc'),root_prim_path='/World',
    selected_objects_only=False,export_animation=False,export_meshes=True,export_materials=True,
    export_textures_mode="KEEP",relative_paths=True,generate_preview_surface=True,export_cameras=True,export_lights=False,export_custom_properties=True)
