"""Generic m_experiments workflow functions used by this experiment.

Adapted from experiments/plan_c_usd/assemble.py, behavior.py, desk/rigid.py
and desk/soft.py in m_experiments. The extract includes the routines used
for local assembly and checks.
"""

from collections import defaultdict
from math import inf, isclose, isfinite
import re

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

def check_joints(source_root, imported_root):
    source_stage = source_root.GetStage()
    imported_stage = imported_root.GetStage()

    def map_path(path):
        assert path.HasPrefix(source_root.GetPath()), f'Joint body outside asset: {path}'
        return path.ReplacePrefix(source_root.GetPath(), imported_root.GetPath())

    joints = []
    for prim in Usd.PrimRange(source_root):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        placed_prim = imported_stage.GetPrimAtPath(map_path(prim.GetPath()))
        assert placed_prim and placed_prim.GetTypeName() == prim.GetTypeName()
        for attr in prim.GetAttributes():
            if 'physics:' in attr.GetName():
                assert placed_prim.GetAttribute(attr.GetName()).Get() == attr.Get(), attr.GetPath()
        joint = UsdPhysics.Joint(placed_prim)
        for relation in prim.GetRelationships():
            if relation.GetName() not in ('physics:body0', 'physics:body1'):
                continue
            targets = relation.GetTargets()
            assert all(source_stage.GetPrimAtPath(target) for target in targets)
            referenced = joint.GetPrim().GetRelationship(relation.GetName()).GetTargets()
            assert referenced == [map_path(target) for target in targets]
            assert all(imported_stage.GetPrimAtPath(target) for target in referenced)
        joints.append({
            'path': str(placed_prim.GetPath()),
            'type': placed_prim.GetTypeName(),
            'axis': placed_prim.GetAttribute('physics:axis').Get(),
            'lower_limit': placed_prim.GetAttribute('physics:lowerLimit').Get(),
            'upper_limit': placed_prim.GetAttribute('physics:upperLimit').Get(),
        })
    return joints


def inspection_camera(stage, name, target, eye, width, aspect=1.42857):
    camera = UsdGeom.Camera.Define(stage, '/World/Views/' + name)
    target = Gf.Vec3d(*target)
    eye = target + Gf.Vec3d(*eye).GetNormalized() * 2.8
    matrix = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
    camera.AddTransformOp().Set(matrix)
    camera.CreateProjectionAttr('orthographic')
    camera.CreateHorizontalApertureAttr(width*10)
    camera.CreateVerticalApertureAttr(width*10/aspect)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.01, 100))



KINDS = {'static', 'rigid', 'articulated', 'deformable', 'review_required'}


AXIS_JOINTS = {
    'PhysicsRevoluteJoint': 'revolute',
    'PhysicsPrismaticJoint': 'prismatic',
}


MOTION_JOINTS = set(AXIS_JOINTS) | {'PhysicsSphericalJoint', 'PhysicsDistanceJoint', 'PhysicsJoint'}


BODY_SCHEMA = 'OmniPhysicsDeformableBodyAPI'


SURFACE_SCHEMA = 'OmniPhysicsSurfaceDeformableSimAPI'


VOLUME_SCHEMA = 'OmniPhysicsVolumeDeformableSimAPI'


def validate_inventory(inventory):
    if not inventory:
        raise ValueError('The reviewed object inventory is empty.')
    for key, item in inventory.items():
        behavior = item.get('required_behavior')
        if not isinstance(behavior, dict) or behavior.get('kind') not in KINDS:
            raise ValueError(f'{key}: review and specify required_behavior.kind')
        kind = behavior['kind']
        allowed = {'kind'}
        if kind == 'articulated':
            allowed |= {'joint_type', 'minimum_joints', 'limit_policy'}
            count = behavior.get('minimum_joints')
            joint_type = behavior.get('joint_type')
            if joint_type not in AXIS_JOINTS.values() or type(count) is not int or count < 1:
                raise ValueError(f'{key}: specify a revolute or prismatic joint_type and positive minimum_joints')
            limits = behavior.get('limit_policy', 'bounded')
            if limits not in {'bounded', 'continuous'} or (limits == 'continuous' and joint_type != 'revolute'):
                raise ValueError(f'{key}: continuous travel is supported only for revolute joints')
        elif kind == 'deformable':
            allowed.add('representation')
            if behavior.get('representation') not in {'surface', 'volume'}:
                raise ValueError(f'{key}: specify surface or volume deformable representation')
        elif kind == 'review_required':
            allowed.add('reason')
            if not isinstance(behavior.get('reason'), str) or not behavior['reason'].strip():
                raise ValueError(f'{key}: record what needs review')
        if behavior.keys() - allowed:
            raise ValueError(f'{key}: unknown required_behavior fields {sorted(behavior.keys()-allowed)}')


def enabled_body(prim):
    return bool(prim and prim.HasAPI(UsdPhysics.RigidBodyAPI)
                and UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get())


def enabled_collider(prim):
    return bool(prim.HasAPI(UsdPhysics.CollisionAPI)
                and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get())


def schemas(prim):
    # USD can store codeless Omni schemas without the simulation plug-in loaded.
    applied = prim.GetMetadata('apiSchemas')
    return set(prim.GetAppliedSchemas()) | set(applied.GetAppliedItems() if applied else [])


def positive(value):
    return value is not None and isfinite(value) and value > 0


def value(prim, name):
    attr = prim.GetAttribute(name)
    return attr.Get() if attr else None


def nearest_body(prim):
    while prim and not prim.IsPseudoRoot():
        if enabled_body(prim):
            return prim
        prim = prim.GetParent()
    return None


def physics_material(prim):
    return UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')[0].GetPrim()


def mass_specified(body, colliders):
    body_mass = UsdPhysics.MassAPI(body)
    if body_mass and (positive(body_mass.GetMassAttr().Get()) or positive(body_mass.GetDensityAttr().Get())):
        return True
    for shape in colliders:
        shape_mass = UsdPhysics.MassAPI(shape)
        physics = UsdPhysics.MaterialAPI(physics_material(shape))
        if not ((shape_mass and (positive(shape_mass.GetMassAttr().Get()) or
                                  positive(shape_mass.GetDensityAttr().Get())))
                or (physics and positive(physics.GetDensityAttr().Get()))):
            return False
    return bool(colliders)


def body_issues(bodies, colliders, *, needs_dynamic=True):
    owned = defaultdict(list)
    for collider in colliders:
        body = nearest_body(collider)
        if body:
            owned[body.GetPath()].append(collider)
    issues = []
    if not bodies:
        return ['no enabled rigid body']
    if needs_dynamic and not any(not UsdPhysics.RigidBodyAPI(body).GetKinematicEnabledAttr().Get() for body in bodies):
        issues.append('all rigid bodies are kinematic')
    for body in bodies:
        shapes = owned[body.GetPath()]
        if not shapes:
            issues.append(f'{body.GetName()} has no enabled collider')
        elif not mass_specified(body, shapes):
            issues.append(f'{body.GetName()} has no positive mass or collider density')
    return issues


def joint_issues(joint, limit_policy):
    stage = joint.GetPrim().GetStage()
    first = joint.GetBody0Rel().GetTargets()
    second = joint.GetBody1Rel().GetTargets()
    targets = first + second
    # A world-anchored link is allowed. At least one end must resolve to a
    # rigid body, and the joint must not connect a body to itself.
    if len(first) > 1 or len(second) > 1 or not targets or any(not stage.GetPrimAtPath(p) for p in targets):
        return ['invalid body targets']
    bodies = [nearest_body(stage.GetPrimAtPath(path)) for path in targets]
    if not any(bodies) or len(targets) != len(set(targets)) or (len(bodies) == 2 and bodies[0] == bodies[1]):
        return ['invalid or coincident joint bodies']
    lower = value(joint.GetPrim(), 'physics:lowerLimit')
    upper = value(joint.GetPrim(), 'physics:upperLimit')
    if limit_policy == 'continuous':
        if (lower, upper) != (-inf, inf):
            return ['requires continuous rotation without angle stops']
    elif lower is None or upper is None or not (isfinite(lower) and isfinite(upper) and lower < upper):
        return ['missing finite, nonzero joint travel limits']
    if value(joint.GetPrim(), 'physics:axis') not in {'X', 'Y', 'Z'}:
        return ['missing joint axis']
    return []


def deformable_issues(prims, representation):
    bodies = [p for p in prims if BODY_SCHEMA in schemas(p)]
    if not bodies:
        return ['no authored Omni Physics deformable body']
    api, rest_attr, width = ((SURFACE_SCHEMA, 'restTriVtxIndices', 3) if representation == 'surface'
                             else (VOLUME_SCHEMA, 'restTetVtxIndices', 4))
    issues = []
    for body in bodies:
        if value(body, 'omniphysics:deformableEnabled') is False:
            issues.append(f'{body.GetName()} is disabled')
            continue
        meshes = [p for p in Usd.PrimRange(body) if api in schemas(p)]
        if len(meshes) != 1:
            issues.append(f'{body.GetName()} needs one {representation} simulation mesh')
            continue
        prim = meshes[0]
        if representation == 'surface':
            mesh = UsdGeom.Mesh(prim)
            counts = mesh.GetFaceVertexCountsAttr().Get() if mesh else None
            indices = mesh.GetFaceVertexIndicesAttr().Get() if mesh else None
            elements = list(zip(*[iter(indices)] * 3, strict=True)) if indices and len(indices) % 3 == 0 else []
            topology = counts and len(counts) == len(elements) and all(n == 3 for n in counts)
        else:
            mesh = UsdGeom.TetMesh(prim)
            elements = mesh.GetTetVertexIndicesAttr().Get() if mesh else None
            topology = bool(elements)
        points = mesh.GetPointsAttr().Get() if mesh else None
        rest_points = value(prim, 'omniphysics:restShapePoints')
        rest_elements = value(prim, 'omniphysics:' + rest_attr)
        if (not topology or not points or not rest_points or not rest_elements
                or len(elements) != len(rest_elements) or not valid_elements(elements, points, width)
                or not valid_elements(rest_elements, rest_points, width)):
            issues.append(f'{prim.GetName()} needs valid simulation topology and rest geometry')
        if representation == 'surface' and not enabled_collider(prim):
            issues.append(f'{prim.GetName()} needs collision on the surface mesh')
        if representation == 'volume' and not any(enabled_collider(p) for p in Usd.PrimRange(body)):
            issues.append(f'{body.GetName()} needs a deformable collider')
        material = physics_material(prim)
        if not material or 'OmniPhysicsDeformableMaterialAPI' not in schemas(material):
            issues.append(f'{prim.GetName()} needs a bound deformable physics material')
            continue
        if not (positive(value(body, 'omniphysics:mass')) or positive(value(material, 'omniphysics:density'))):
            issues.append(f'{body.GetName()} needs positive deformable mass or material density')
        if not positive(value(material, 'omniphysics:youngsModulus')):
            issues.append(f'{prim.GetName()} needs positive elastic stiffness')
        if representation == 'surface' and not positive(value(material, 'omniphysics:surfaceThickness')):
            issues.append(f'{prim.GetName()} needs positive surface thickness')
    return issues


def valid_elements(elements, points, width):
    if not all(all(isfinite(component) for component in point) for point in points):
        return False
    for element in elements:
        if len(set(element)) != width or min(element) < 0 or max(element) >= len(points):
            return False
        a, b, c = (Gf.Vec3d(points[i]) for i in element[:3])
        cross = Gf.Cross(b - a, c - a)
        if width == 3 and Gf.Dot(cross, cross) <= 0:
            return False
        if width == 4 and Gf.Dot(cross, Gf.Vec3d(points[element[3]]) - a) == 0:
            return False
    return True


def inspect_behavior(root, requirement):
    if not root:
        return {'observed': 'missing', 'issues': ['object has no prim in the assembled scene']}
    prims = list(Usd.PrimRange(root))
    bodies = [prim for prim in prims if enabled_body(prim)]
    colliders = [prim for prim in prims if enabled_collider(prim)]
    moving = [UsdPhysics.Joint(prim) for prim in prims if prim.GetTypeName() in MOTION_JOINTS
              and UsdPhysics.Joint(prim).GetJointEnabledAttr().Get()]
    soft = any(BODY_SCHEMA in schemas(prim) for prim in prims)
    observed = ('mixed' if soft and bodies else 'deformable' if soft else 'articulated' if moving
                else 'rigid' if bodies else 'static' if colliders else 'visual_only')
    result = {'observed': observed, 'rigid_bodies': len(bodies), 'colliders': len(colliders),
              'moving_joints': [str(joint.GetPath()) for joint in moving]}
    kind = requirement['kind']
    if kind == 'review_required':
        issues = [requirement['reason']]
    elif kind != observed:
        issues = [f'requires {kind} physics but the composed USD has {observed}']
    elif kind == 'deformable':
        issues = deformable_issues(prims, requirement['representation'])
    elif kind == 'static':
        issues = []
    else:
        issues = body_issues(bodies, colliders)
        if kind == 'articulated':
            matches = [joint for joint in moving
                       if AXIS_JOINTS.get(joint.GetPrim().GetTypeName()) == requirement['joint_type']]
            if len(matches) < requirement['minimum_joints']:
                issues.append(f'needs {requirement["minimum_joints"]} enabled {requirement["joint_type"]} joint(s)')
            for joint in matches:
                issues.extend(f'{joint.GetPrim().GetName()}: {reason}'
                              for reason in joint_issues(joint, requirement.get('limit_policy', 'bounded')))
    result['issues'] = issues
    return result



def part_name(root, prim):
    while prim and prim != root:
        attr = prim.GetAttribute('userProperties:blender:object_name')
        if attr and attr.Get():
            name = attr.Get().rsplit(' · ', 1)[-1]
            return re.sub(r'\.\d{3}$', '', name)
        prim = prim.GetParent()
    return ''



def set_value(prim, name, kind, value):
    prim.CreateAttribute(name, kind, custom=False).Set(value)


def bind_pose(prim, points):
    prim.AddAppliedSchema('OmniPhysicsDeformablePoseAPI:bind')
    pre = 'deformablePose:bind:omniphysics:'
    set_value(prim, pre+'purposes', Sdf.ValueTypeNames.TokenArray, ['bindPose'])
    set_value(prim, pre+'points', Sdf.ValueTypeNames.Point3fArray, points)


def simulation_mesh(stage, root, spec):
    if spec['visible']:
        candidates = [prim for prim in Usd.PrimRange(root) if prim.IsA(UsdGeom.Mesh)
                      and part_name(root, prim) == spec['name']]
        if len(candidates) != 1:
            raise ValueError(f'Missing one-piece render mesh for {root.GetPath()}/{spec["name"]}')
        mesh = UsdGeom.Mesh(candidates[0])
        source = mesh.GetPointsAttr().Get()
        if len(source) != len(spec['points']) or any(
            not isclose(a, b, abs_tol=2e-4) for v, w in zip(source, spec['points'], strict=True)
            for a, b in zip(v, w, strict=True)
        ):
            raise ValueError(f'Model topology changed for {mesh.GetPath()}')
        return mesh

    mesh = UsdGeom.Mesh.Define(stage, root.GetPath().AppendChild('SimulationMesh'))
    points = Vt.Vec3fArray([Gf.Vec3f(*p) for p in spec['points']])
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([3]*len(spec['faces']))
    mesh.CreateFaceVertexIndicesAttr([i for tri in spec['faces'] for i in tri])
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(points))
    mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
    return mesh


def author_surfaces(stage, modeled, layout):
    report = {}
    cache = UsdGeom.XformCache()
    for key, surfaces in layout.items():
        root = modeled[key]
        created = []
        for index, spec in enumerate(surfaces):
            mesh = simulation_mesh(stage, root, spec)
            prim = mesh.GetPrim()
            anchor = prim.GetParent() if spec.get('bind_details') else root if not spec['visible'] else prim
            for schema in ('PhysicsDeformableBodyAPI', 'OmniPhysicsDeformableBodyAPI'):
                anchor.AddAppliedSchema(schema)
            for schema in ('PhysicsSurfaceDeformableSimAPI', 'OmniPhysicsSurfaceDeformableSimAPI'):
                prim.AddAppliedSchema(schema)
            UsdPhysics.CollisionAPI.Apply(prim)

            # The flower solver reads thickness in stage units. Existing
            # desk exports use their original object-local thickness convention.
            transform = cache.GetLocalToWorldTransform(prim)
            scale = transform.TransformDir(Gf.Vec3d(1, 0, 0)).GetLength()
            thickness_unit = UsdGeom.GetStageMetersPerUnit(stage) if spec.get('stage_thickness') else scale
            local_thickness = spec['thickness_m']/thickness_unit
            points = Vt.Vec3fArray([Gf.Vec3f(*p) for p in spec['rest']])
            # Use the actual render mesh's triangles, so winding and diagonals
            # in the rest shape match the physics mesh after export.
            source_faces = mesh.GetFaceVertexIndicesAttr().Get()
            faces = Vt.Vec3iArray([Gf.Vec3i(*tri) for tri in zip(*[iter(source_faces)]*3, strict=True)])
            if len(faces) != len(spec['faces']):
                raise ValueError(f'Missing surface triangles for {prim.GetPath()}')
            for ns in ('physics', 'omniphysics'):
                set_value(anchor, f'{ns}:mass', Sdf.ValueTypeNames.Float, spec['mass_kg'])
                set_value(prim, f'{ns}:restShapePoints', Sdf.ValueTypeNames.Point3fArray, points)
            set_value(prim, 'physics:restTriVertexIndices', Sdf.ValueTypeNames.Int3Array, faces)
            set_value(prim, 'omniphysics:restTriVtxIndices', Sdf.ValueTypeNames.Int3Array, faces)
            face_thickness = spec.get('face_thickness_m')
            if face_thickness is not None and len(face_thickness) != len(faces):
                raise ValueError(f'Expected one thickness per simulation triangle on {prim.GetPath()}')
            set_value(prim, 'physics:thicknesses', Sdf.ValueTypeNames.FloatArray,
                      [v/thickness_unit for v in face_thickness] if face_thickness else [local_thickness])
            set_value(prim, 'physics:thicknesses:elementType', Sdf.ValueTypeNames.Token,
                      'face' if face_thickness else 'constant')
            shaped_rest = spec.get('shaped_rest', key == 'wrap')
            set_value(prim, 'physics:restBendAnglesDefault', Sdf.ValueTypeNames.Token, 'restShape' if shaped_rest else 'flat')
            set_value(prim, 'omniphysics:restBendAnglesDefault', Sdf.ValueTypeNames.Token,
                      'restShapeDefault' if shaped_rest else 'flatDefault')
            if not spec['visible'] or spec.get('bind_details'):
                bind_pose(prim, mesh.GetPointsAttr().Get())
                for piece in Usd.PrimRange(anchor):
                    if piece != prim and piece.IsA(UsdGeom.PointBased):
                        bind_pose(piece, UsdGeom.PointBased(piece).GetPointsAttr().Get())

            material = UsdShade.Material.Define(stage, f'/World/PhysicsMaterials/Flexible_{key}_{index}')
            mat = material.GetPrim()
            for schema in ('PhysicsMaterialAPI', 'PhysicsSurfaceDeformableMaterialAPI',
                           'OmniPhysicsBaseMaterialAPI', 'OmniPhysicsDeformableMaterialAPI',
                           'OmniPhysicsSurfaceDeformableMaterialAPI'):
                mat.AddAppliedSchema(schema)
            for ns in ('physics', 'omniphysics'):
                values = {'dynamicFriction': .44, 'staticFriction': .54,
                          'youngsModulus': spec['young_pa'], 'poissonsRatio': .32}
                if not face_thickness:
                    values.update(surfaceStretchStiffness=spec['young_pa']*spec['thickness_m'],
                                  surfaceShearStiffness=.38*spec['young_pa']*spec['thickness_m'],
                                  surfaceBendStiffness=spec['bend_n'])
                for name, v in values.items():
                    set_value(mat,f'{ns}:{name}',Sdf.ValueTypeNames.Float,v)
            set_value(mat, 'omniphysics:surfaceThickness', Sdf.ValueTypeNames.Float, local_thickness)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, materialPurpose='physics')
            entry = {'mesh': str(prim.GetPath()), 'vertices': len(points), 'triangles': len(faces),
                     'mass_kg': spec['mass_kg'], 'estimated_thickness_m': spec['thickness_m']}
            for mark, indices in spec.get('landmarks', {}).items():
                set_value(prim, 'flower:'+mark, Sdf.ValueTypeNames.IntArray, indices)
                entry.setdefault('landmarks', {})[mark] = indices
            created.append(entry)
        report[key] = created
    return report

