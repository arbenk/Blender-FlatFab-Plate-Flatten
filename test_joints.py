# Run from the project directory with Blender --background --factory-startup --python-exit-code 1 --python test_joints.py
import bpy, zipfile, types, sys
m = types.ModuleType('flat_test')
sys.modules[m.__name__] = m
exec(compile(zipfile.ZipFile('dist/flatfab_plate_flatten.zip').read('__init__.py'), 'addon', 'exec'), m.__dict__)
m.register()
s = bpy.context.scene
p = s.flatfab_settings
assert p.solidify_thickness_mm == 3 and p.joint_tolerance_mm == 1.5 and p.joint_tolerance_width_only
p.solidify_thickness_mm = 4
assert p.joint_tolerance_mm == 2
p.solidify_thickness_mm = 3
s.unit_settings.scale_length = 0.001
bpy.ops.object.select_all(action='DESELECT')

def plate(name, dims, loc):
    bpy.ops.mesh.primitive_cube_add(size=1, location=loc)
    o = bpy.context.object
    o.name = name
    o.dimensions = dims
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return o
import bmesh
f = bpy.ops.flatfab

def signature():
    bpy.context.view_layer.update()
    result = []
    for obj in (a, b):
        bm = bmesh.new()
        bm.from_object(obj, bpy.context.evaluated_depsgraph_get())
        assert bm.faces and all((e.is_manifold for e in bm.edges)), obj.name
        result.append((round(bm.calc_volume(), 2), sorted((tuple((round(c, 3) for c in v.co)) for v in bm.verts))))
        bm.free()
    return result

def panel(name, verts):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], [(0, 1, 2, 3)])
    o = bpy.data.objects.new(name, mesh)
    s.collection.objects.link(o)
    o.modifiers.new('Plate', 'SOLIDIFY').thickness = 3
    return o
for scenario in ['CROSS', 'THROUGH', 'SYMMETRIC', 'H_CLASP', 'EDGE_CONNECT']:
    kind = 'THROUGH' if scenario == 'SYMMETRIC' else scenario
    p.joint_through_reverse = False
    bpy.ops.object.select_all(action='DESELECT')
    if kind == 'H_CLASP':
        a = panel('A', [(-60, 0, 0), (60, 0, 0), (60, 60, 0), (-60, 60, 0)])
        b = panel('B', [(-60, 0, 0), (60, 0, 0), (60, 0, 60), (-60, 0, 60)])
    else:
        a = plate('A', (120, 80, 3), (0, 0, 0))
        b = plate('B', (120, 80, 3), (0, 80, 0)) if kind == 'EDGE_CONNECT' else plate('B', (120, 3, 80) if scenario == 'SYMMETRIC' else (80, 3, 70), (0, 0, 0))
    a.select_set(True)
    b.select_set(True)
    bpy.context.view_layer.objects.active = a
    p.joint_type = kind
    p.joint_round_slots = False
    p.joint_tolerance_mm = 1.5
    p.joint_tooth_count = 2
    raw = signature()
    f.create_joint()
    first = signature()
    print(kind, [x[0] for x in raw], [x[0] for x in first], flush=True)
    if kind == 'EDGE_CONNECT':
        for o in (a, b):
            for mod in o.modifiers:
                if mod.operation == 'DIFFERENCE':
                    assert abs(max((abs(v.co.y - 40) for v in mod.object.data.vertices)) - p.joint_edge_depth_mm) < 0.1
    assert first != raw
    old = s.flatfab_joints[0].joint_id
    if kind == 'CROSS':
        p.joint_cross_reverse = True
    if kind == 'THROUGH':
        p.joint_through_reverse = True
    if kind == 'H_CLASP':
        p.joint_h_count = 1
        p.joint_h_total_length_mm = 25
        p.joint_h_reverse = True
    if kind == 'EDGE_CONNECT':
        p.joint_edge_depth_mm = 6
        p.joint_tooth_count = 3
        p.joint_edge_wedge = True
    p.joint_round_slots = True
    p.joint_tolerance_mm = 0.5
    f.create_joint()
    expected = m.joint_params_from_settings(p)
    b.select_set(False)
    m._sync_selection(bpy.context)
    p.joint_type = 'EDGE_INSERT'
    p.joint_tolerance_mm = 0
    p.joint_round_slots = False
    b.select_set(True)
    m._sync_selection(bpy.context)
    assert p.joint_type == kind and m.joint_params_from_settings(p) == expected
    p.joint_tolerance_mm = 0.7
    m._sync_selection(bpy.context)
    assert abs(p.joint_tolerance_mm - 0.7) < 0.001
    p.joint_tolerance_mm = 0.5
    changed = signature()
    assert changed != first and changed != raw
    assert len(s.flatfab_joints) == 1
    assert not any((o.get(m.JOINT_ID_TAG) == old for o in s.objects))
    f.create_joint()
    assert signature() == changed
    r = s.flatfab_joints[0]
    f.regenerate_joint(joint_id=r.joint_id)
    assert signature() == changed
    assert len([o for o in s.objects if o.get(m.JOINT_HELPER_TAG)]) == sum((mod.type == 'BOOLEAN' for o in (a, b) for mod in o.modifiers))
    p.joint_tolerance_mm = 1.2
    f.apply_joint_params(joint_id=s.flatfab_joints[0].joint_id)
    p.joint_tolerance_mm = 0
    f.load_joint_params(joint_id=s.flatfab_joints[0].joint_id)
    assert abs(p.joint_tolerance_mm - 1.2) < 0.001
    print(scenario, 'PASS', flush=True)
    m.clear_joint_geometry(s.flatfab_joints[0].joint_id)
    s.flatfab_joints.clear()
    for obj in (a, b):
        bpy.data.objects.remove(obj, do_unlink=True)
