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
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


def flats():
    bpy.context.view_layer.update()
    return m.generated_objects(bpy.data.collections[p.output_collection])


def check_export():
    assert f.preflight() == {'FINISHED'}
    assert f.update_uv() == {'FINISHED'}
    with tempfile.TemporaryDirectory() as folder:
        for fmt in ['SVG', 'DXF', 'PDF']:
            p.export_format = fmt
            path = Path(folder) / ('layout.' + fmt.lower())
            assert f.export_layout(filepath=str(path)) == {'FINISHED'}
            assert path.stat().st_size > 100
            if fmt == 'SVG':
                paths = list(ET.parse(path).iter('{http://www.w3.org/2000/svg}path'))
                assert paths and all(el.attrib['d'].endswith('Z') for el in paths)
                if kind in {'H_CLASP', 'EDGE_CONNECT'}:
                    assert len(paths) == 2, 'Detached tooth outlines'
            if fmt == 'DXF':
                assert b'LWPOLYLINE' in path.read_bytes()
            if fmt == 'PDF':
                assert path.read_bytes().startswith(b'%PDF')


def blocked(op, **kwargs):
    try:
        status = op(**kwargs)
    except RuntimeError as exc:
        assert '已过期' in str(exc) or '重算连接' in str(exc), str(exc)
        return
    assert status == {'CANCELLED'}


for kind in ['CROSS','THROUGH','H_CLASP','EDGE_CONNECT','EDGE_INSERT']:
    bpy.ops.object.select_all(action='DESELECT')
    if kind == 'EDGE_INSERT':
        a = plate('A', (100,100,3), (0,0,-1.5))
        b = plate('B', (60,3,30), (0,0,15))
    elif kind == 'H_CLASP':
        a = panel('A', [(-60,0,0),(60,0,0),(60,60,0),(-60,60,0)])
        b = panel('B', [(-60,0,0),(60,0,0),(60,0,60),(-60,0,60)])
        b.modifiers[0].offset = 1
    else:
        a = plate('A', (120,80,3), (0,0,0))
        b = plate('B', (120,80,3), (0,80,0)) if kind == 'EDGE_CONNECT' else plate('B', (80,3,70), (0,0,0))
    a.select_set(True)
    b.select_set(True)
    bpy.context.view_layer.objects.active = a
    p.joint_type = kind
    p.joint_tooth_count = 2
    p.joint_extension_mm = 2
    p.joint_cross_ratio = 30
    for rounded in (False, True):
        p.joint_round_slots = rounded
        f.create_joint()
        if kind == 'H_CLASP':
            assert not m._interferences(bpy.context, [a,b])
        f.bevel()
        f.flatten_selected()
        assert len(flats()) == 2
        f.rotate_selected_90(direction='CCW')
        f.mirror_selected(axis='X')
        f.repack_preserve()
        f.flatten_selected()
        check_export()
        bpy.ops.object.select_all(action='DESELECT')
        a.select_set(True)
        b.select_set(True)
    print('WORKFLOW PASS', kind)
    if kind != 'EDGE_INSERT':
        m.clear_joint_geometry(s.flatfab_joints[0].joint_id)
        s.flatfab_joints.clear()
        for obj in (a,b):
            bpy.data.objects.remove(obj, do_unlink=True)

a.name = 'Base'
b.name = 'Fin'
a.location.x += 250
b.location.x += 250
bpy.context.view_layer.update()
assert abs(b.dimensions.x-60) < .001 and abs(b.dimensions.z-35) < .001
check_export()
old = {x.name:m._layout_matrix(x) for x in flats()}
p.joint_tooth_count = 4
p.joint_extension_mm = -0.3
p.joint_tolerance_width_only = False
p.joint_fit_mm = 0.1
f.create_joint()
assert len(s.flatfab_joints) == 1
bpy.context.view_layer.update()
assert abs(b.dimensions.z - 32.7) < .001
assert abs(a.modifiers[0].object.dimensions.y-3.2) < .001
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder) / 'old.pdf'
    blocked(f.export_layout, filepath=str(path))
    assert not path.exists()
blocked(f.update_uv)
f.flatten_selected(sync_all=True)
# The assembly moved 250 mm onto the old layout. Only the display may shift.
assert old == {x.name:m._layout_matrix(x) for x in flats()}
assert m.combined_world_xy_bounds_bu(flats())[0] > m._model_bounds(bpy.context)[2]
check_export()
b.location.z += 50
bpy.context.view_layer.update()
blocked(f.flatten_selected)
assert len(flats()) == 2
b.location.z -= 50
bpy.context.view_layer.update()
with tempfile.TemporaryDirectory() as folder:
    path = str(Path(folder) / 'reload.blend')
    bpy.ops.wm.save_as_mainfile(filepath=path, copy=True)
    bpy.ops.wm.open_mainfile(filepath=path)
    s = bpy.context.scene
    p = s.flatfab_settings
    assert set(m._names(s.flatfab_joints[0])) == {'Base','Fin'}
    check_export()
from mathutils import Matrix
a, b = m._ends(s.flatfab_joints[0])
for obj in (a, b):
    obj.matrix_world = Matrix.Rotation(0.6, 4, 'X') @ obj.matrix_world
bpy.context.view_layer.update()
assert f.preflight() == {'FINISHED'}
x, y = flats()
initial = y.matrix_world.copy()
y.matrix_world = x.matrix_world.copy()
bpy.context.view_layer.update()
assert f.preflight() == {'CANCELLED'}
y.matrix_world = initial
bpy.context.view_layer.update()
assert f.preflight() == {'FINISHED'}
print('SYNC PASS')

# Material calibration, compensation and independent gauge output.
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
bpy.ops.object.select_all(action='DESELECT')
p.stock_name = '透明亚克力'
p.solidify_thickness_mm = 2.92
p.kerf_mm = 0.16
p.joint_fit_mm = 0.04
p.joint_tolerance_width_only = False
f.stock(action='SAVE')
p.solidify_thickness_mm = 5
p.kerf_mm = 0
f.stock(action='LOAD')
assert abs(p.solidify_thickness_mm - 2.92) < 0.0001 and abs(p.kerf_mm - 0.16) < 0.0001
assert f.gauge() == {'FINISHED'}
g = bpy.context.object
assert len(g['flatfab_gauge_mm']) == 7
p.export_page_mode = 'CONTENT'
f.flatten_selected()
flats = m.generated_objects(bpy.data.collections[p.output_collection])
bpy.context.view_layer.update()
base = m.export_object_data(s, flats)
p.use_kerf = True
shift = m._manufacturing_data(s, flats)
assert base == m.export_object_data(s, flats)

def size(chain):
    return max((x for x, y in chain)) - min((x for x, y in chain))
assert abs(size(shift[0]['chains'][0]) - size(base[0]['chains'][0]) - 0.16) < 0.0001
for reverse in [False, True]:
    outer = [(0, 0), (20, 0), (20, 20), (0, 20), (0, 0)]
    inner = [(5, 5), (15, 5), (15, 15), (5, 15), (5, 5)]
    if reverse:
        outer.reverse()
        inner.reverse()
    assert m._contour_depths([inner, outer]) == [1, 0]
    assert abs(size(m._offset_contour(outer, 0.08)) - 20.16) < 0.0001
    assert abs(size(m._offset_contour(inner, -0.08)) - 9.84) < 0.0001
assert f.preflight() == {'FINISHED'}
f.update_uv()
with tempfile.TemporaryDirectory() as folder:
    p.gauge_labels = True
    gauge_path = Path(folder) / 'separate.svg'
    assert f.gauge_svg(filepath=str(gauge_path)) == {'FINISHED'}
    svg = ET.parse(gauge_path)
    assert len(list(svg.iter('{http://www.w3.org/2000/svg}text'))) == 7
    assert base == m.export_object_data(s, flats)
    for fmt in ['SVG', 'DXF', 'PDF']:
        path = Path(folder) / ('gauge.' + fmt.lower())
        p.export_format = fmt
        assert f.export_layout(filepath=str(path)) == {'FINISHED'}
        assert path.stat().st_size > 100
        if fmt == 'SVG':
            import re
            pts = [tuple(map(float, pair.split(','))) for pair in re.findall('[-.0-9]+,[-.0-9]+', next(ET.parse(path).iter('{http://www.w3.org/2000/svg}path')).attrib['d'])]
            widths = sorted((round(abs(x - u), 3) for (x, y), (u, v) in zip(pts, pts[1:]) if abs(y - v) < 0.0001 and 2.5 < abs(x - u) < 3))
            print('GAUGE CUTS', widths)
            assert widths == [2.61, 2.66, 2.71, 2.76, 2.81, 2.86, 2.91]
    path = str(Path(folder) / 'stock.blend')
    bpy.ops.wm.save_as_mainfile(filepath=path, copy=True)
    bpy.ops.wm.open_mainfile(filepath=path)
    p = bpy.context.scene.flatfab_settings
    assert len(p.stock_presets) == 1 and f.stock(action='LOAD') == {'FINISHED'}
    assert f.stock(action='REMOVE') == {'FINISHED'}
print('MATERIAL PASS')

# Model and flat outlines, staged synchronization and assembly collisions.
s = bpy.data.scenes.new('Fabrication')
bpy.context.window.scene = s
s.unit_settings.scale_length = 0.001
p = s.flatfab_settings
p.output_collection = 'Outline test'
p.export_page_mode = 'CONTENT'
o = plate('Rounded', (100, 80, 3), (0, 0, 0))
for radius in [2, 3, 1]:
    p.outline_radius_mm = radius
    o.select_set(True)
    assert f.outline() == {'FINISHED'}
    assert len(o.modifiers) == 1
    assert f.flatten_selected() == {'FINISHED'}
    bpy.context.view_layer.update()
    data = m.export_object_data(s, m.generated_objects(bpy.data.collections[p.output_collection]))
    c = data[0]['chains'][0]
    assert len(c) > 40
    assert abs(abs(m._poly_area2(c)) - (8000 - (4 - 3.14159) * radius ** 2)) < 0.1
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
f.outline(remove=True)
assert not o.modifiers
print('OUTLINE PASS')
p.joint_lead_mm = 1.0
a = plate('Base2', (180, 100, 3), (0, 0, -1.5))
b = plate('B2', (60, 3, 30), (0, 25, 15))
c = plate('C2', (60, 3, 30), (0, -25, 15))
a.select_set(True)
b.select_set(True)
p.joint_extension_mm = 2
p.joint_round_slots = True
p.joint_tooth_count = 2
p.export_page_mode = 'CONTENT'
p.sync_uv = True
p.use_kerf = True
p.kerf_mm = 0.14
assert f.create_edge_insert_batch() == {'FINISHED'}
assert len(s.flatfab_joints) == 2
assert len(b.modifiers[0].object.data.vertices) == 12
assert f.outline() == {'FINISHED'}
assert f.flatten_selected() == {'FINISHED'}
f.mirror_selected(axis='X')
f.rotate_selected_90(direction='CW')
f.repack_preserve()
bpy.context.view_layer.update()

def layout():
    return {o.name: o.matrix_world.copy() for o in m.generated_objects(bpy.data.collections[p.output_collection])}

def ids():
    return {r.object_a: r.joint_id for r in s.flatfab_joints}
old = layout()
before = ids()
bpy.ops.object.select_all(action='DESELECT')
b.select_set(True)
bpy.context.view_layer.objects.active = b
b.location.x += 10
assert f.sync_project() == {'FINISHED'}
print('SYNC', s.flatfab_last_result)
assert layout() == old and ids()['B2'] != before['B2'] and (ids()['C2'] == before['C2'])
assert bpy.context.selected_objects == [b]
assert f.preflight() == {'FINISHED'}
assert m.UV_MAP_NAME in b.data.uv_layers
before = ids()
f.sync_project()
assert ids() == before
b.location.x -= 10
c.location.z += 100
assert f.sync_project() == {'CANCELLED'}
assert layout() == old and ids() == before
c.location.z -= 100
assert f.sync_project() == {'FINISHED'}
assert not m._interferences(bpy.context, [a, b, c])
assert f.assembly() == {'CANCELLED'}
a.select_set(True)
assert f.assembly() == {'FINISHED'}
assert '重叠 0 对' in s.flatfab_last_result
probe = plate('Probe', (10, 10, 3), (0, 0, 1))
assert abs(m._interferences(bpy.context, [a, probe])[0][2] - 50) < 0.001
assert not any((x.name.startswith('FlatFab_Check') for x in bpy.data.objects))
print('COMBINED PASS')

s=bpy.data.scenes.new('Init')
bpy.context.window.scene=s
for _ in range(2):
    assert f.initialize()=={'FINISHED'}
    bpy.context.view_layer.update()
    assert s.unit_settings.length_unit=='CENTIMETERS'
    assert all(abs(m.bu_to_mm(s,v)-d)<.001 for v,d in zip(bpy.context.object.dimensions,(100,100,3)))
assert len(s.objects)==2 and not m._interferences(bpy.context,list(s.objects))
print('INIT PASS')
p=s.flatfab_settings
p.hole_x=17
p.hole_y=17
assert f.holes()=={'FINISHED'}
assert f.outline()=={'FINISHED'}
a=bpy.context.object
bpy.ops.object.duplicate(linked=False)
c=bpy.context.object
c.location.x+=20
bpy.context.view_layer.update()
m._sync_selection(bpy.context)
for key in ('ff_hole_id',m.OUTLINE_ID):
 assert c[key]!=a[key]
assert m._holes_ready(s,c) and m._outline_ready(c,s)
assert f.holes(action='DELETE')=={'FINISHED'}
assert m._holes_ready(s,a)
print('FEATURE COPY PASS')
for i,j in [(-1,1),(-1,-1),(1,1),(1,-1),(0,0),(-1,0)]:
 s=bpy.data.scenes.new('H')
 bpy.context.window.scene=s
 p=s.flatfab_settings
 s.unit_settings.scale_length=.01
 p.joint_type='H_CLASP'
 p.output_collection=s.name+"Layout"
 p.export_page_mode='CONTENT'
 a=panel('A',[(-5,0,0),(5,0,0),(5,6,0),(-5,6,0)])
 b=panel('B',[(-5,0,0),(5,0,0),(5,0,6),(-5,0,6)])
 for o,offset in [(a,i),(b,j)]:
  o.modifiers[0].offset=offset
  o.modifiers[0].thickness=.3
  o.select_set(True)
 bpy.context.view_layer.objects.active=a
 if j==0:
  b.modifiers[0].thickness=.5
 assert f.create_joint()=={'FINISHED'}
 assert not m._interferences(bpy.context,[a,b]),(i,j)
 p.joint_h_reverse=True
 p.joint_h_count=1
 assert f.create_joint()=={'FINISHED'}
 assert len(s.flatfab_joints)==1
 assert not m._interferences(bpy.context,[a,b]),(i,j)
 assert f.flatten_selected()=={'FINISHED'}
 loops=[len(m.edge_chains_from_mesh(o,s)) for o in m.generated_objects(bpy.data.collections[p.output_collection])]
 assert loops==[1,1],(i,j,loops)
print('H OFFSETS PASS')
for linked in (False,True):
 bpy.ops.object.select_all(action="DESELECT")
 a.select_set(True)
 bpy.context.view_layer.objects.active=a
 bpy.ops.object.duplicate(linked=linked)
 c=bpy.context.object
 m._sync_selection(bpy.context)
 assert len(c.modifiers)==1 and (c.data==a.data)==linked
bpy.ops.object.select_all(action="DESELECT")
for o in (a,b): o.select_set(True)
bpy.context.view_layer.objects.active=a
bpy.ops.object.duplicate(linked=False)
pair=bpy.context.selected_objects
for o in pair: o.location.x+=20
bpy.context.view_layer.update()
m._sync_selection(bpy.context)
assert len(s.flatfab_joints)==2
assert set(m._ends(s.flatfab_joints[1]))==set(pair)
def operands():
 return [x.object.as_pointer() for o in pair for x in o.modifiers if x.type=='BOOLEAN']
before=operands()
assert f.regenerate_joint(joint_id=s.flatfab_joints[0].joint_id)=={'FINISHED'}
assert before and before==operands()
print('COPY PASS')
