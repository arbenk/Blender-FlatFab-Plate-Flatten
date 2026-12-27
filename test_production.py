import bpy,zipfile,types,sys
m=types.ModuleType('flat_test')
sys.modules[m.__name__]=m
exec(compile(zipfile.ZipFile('dist/flatfab_plate_flatten.zip').read('__init__.py'),'addon','exec'),m.__dict__)
m.register()
s=bpy.context.scene
p=s.flatfab_settings
assert p.solidify_thickness_mm==3 and p.joint_tolerance_mm==1.5 and p.joint_tolerance_width_only
p.solidify_thickness_mm=4
assert p.joint_tolerance_mm==2
p.solidify_thickness_mm=3
s.unit_settings.scale_length=.001
bpy.ops.object.select_all(action='DESELECT')
def plate(name,dims,loc):
 bpy.ops.mesh.primitive_cube_add(size=1,location=loc)
 o=bpy.context.object;o.name=name;o.dimensions=dims
 bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
 return o
f=bpy.ops.flatfab

p.use_sheet_size=True
p.multi_sheet=True
p.sheet_width_mm=100
p.sheet_height_mm=75
p.sheet_margin_mm=5
p.gap_mm=3
p.stock_name="透明"
objs=[]
for i, thick in enumerate([3,3,3,3,5]):
    o=plate("Part"+str(i),(60,30,thick),(i*100,0,0))
    if i==3:
        p.stock_name='黑色'
    assert f.set_stock()=={'FINISHED'}
    objs.append(o)
for o in objs:
    o.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
def flats():
    bpy.context.view_layer.update()
    return m.generated_objects(bpy.data.collections[p.output_collection])
def pages():
    return m._pages(s, flats(), m._manufacturing_data(s, flats()))
assert len(pages())==4
assert f.repack_preserve()=={'FINISHED'}
assert f.preflight()=={'FINISHED'}
assert f.update_uv()=={'FINISHED'}
before=[o.matrix_world.copy() for o in flats()]
p.sheet_width_mm=20
try:
    f.repack()
    raise AssertionError('Oversize allowed')
except RuntimeError:
    pass
assert before==[o.matrix_world for o in flats()]
p.sheet_width_mm=100
assert f.repack()=={'FINISHED'}
print('MULTI PASS')
assert f.utilization()=={'FINISHED'}
report=m._sheet_report(s,flats())
assert abs(sum(x['area'] for x in report.values())-9000)<.1
assert '30.0%' in p.usage_report
assert m._net_area({'chains':[[(0,0),(10,0),(10,10),(0,10),(0,0)],[(2,2),(4,2),(4,4),(2,4),(2,2)]]})==96
print('AREA PASS')
bpy.ops.object.select_all(action="DESELECT")
mesh=bpy.data.meshes.new("L")
mesh.from_pydata([(0,0,0),(80,0,0),(80,20,0),(20,20,0),(20,60,0),(0,60,0)],[],[list(range(6))])
ell=bpy.data.objects.new("L",mesh)
s.collection.objects.link(ell)
ell.modifiers.new("板","SOLIDIFY").thickness=3
small=plate("small",(45,25,3),(140,0,0))
ell.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
assert len(pages())==2
p.contour_nesting=True
assert f.repack()=={'FINISHED'}
assert len(pages())==1
assert f.preflight()=={'FINISHED'}
print('CONTOUR PASS')
p.number_prefix='A'
assert f.number()=={'FINISHED'}
assert {ell[m.PART_CODE],small[m.PART_CODE]}=={'A001','A002'}
saved_code=small[m.PART_CODE]
small.name="裁片"
assert f.number()=={'FINISHED'} and small[m.PART_CODE]==saved_code
p.export_labels=True
p.label_mode='CODE'
assert sorted(m._part_label(d,p) for d in m.export_object_data(s,flats()))==['A001','A002']
print('NUMBER PASS')
import tempfile, pathlib, xml.etree.ElementTree as ET
p.split_cuts=True
layer_sample=[{'source':'板','name':'flat','center':(10,10),'chains':[[(0,0),(20,0),(20,20),(0,20),(0,0)],[(5,5),(8,5),(8,8),(5,8),(5,5)]]}]
with tempfile.TemporaryDirectory() as tmp:
    path=pathlib.Path(tmp)/'check.svg'
    page=m.compute_export_page(p,layer_sample)
    m.export_svg(path,p,layer_sample,page)
    groups=ET.parse(path).getroot().findall('{*}g')
    assert [g.get('id') for g in groups][:2]==['CUT_INNER','CUT_OUTER']
    assert groups[0].get('stroke')!=groups[1].get('stroke')
    m.export_dxf(path,p,layer_sample,page)
    dx=path.read_text(encoding='utf8').split('ENTITIES')[1]
    assert dx.index('CUT_INNER')<dx.index('CUT_OUTER')
print('LAYERS PASS')
import csv,io
with tempfile.TemporaryDirectory() as tmp:
    path=pathlib.Path(tmp)/'清单.csv'
    assert f.bom(filepath=str(path))=={'FINISHED'}
    rows=list(csv.reader(io.StringIO(path.read_text(encoding='utf-8-sig'))))
    assert len(rows)==3 and {r[1] for r in rows[1:]}=={'A001','A002'}
    assert abs(sum(float(r[8]) for r in rows[1:])-3525)<.01
    assert m._csv_text('=SUM(A1)')=="'=SUM(A1)"
print('BOM PASS')
p.contour_nesting=False
f.repack()
assert len(pages())==2
with tempfile.TemporaryDirectory() as tmp:
    for fmt in ['SVG','DXF','PDF']:
        p.export_format=fmt
        file=pathlib.Path(tmp)/'job.zip'
        assert f.batch_export(filepath=str(file))=={'FINISHED'}
        with zipfile.ZipFile(file) as job:
            assert job.testzip() is None and 'BOM.csv' in job.namelist()
            names=[n for n in job.namelist() if n.endswith('.'+fmt.lower())]
            assert len(names)==2
            for name in names:
                raw=job.read(name)
                if fmt=='SVG':
                    root=ET.fromstring(raw)
                    assert float(root.get('width')[:-2])==100
                    pts=[float(x) for el in root.iter('{http://www.w3.org/2000/svg}path') for x in m.re.findall(r'[-0-9.]+(?=,)',el.get('d'))]
                    assert min(pts)>4.9 and max(pts)<95.1
                if fmt=='DXF':
                    assert b'CUT_OUTER' in raw
                if fmt=='PDF':
                    assert raw.startswith(b'%PDF')
print('BATCH PASS')
s=bpy.data.scenes.new("Features")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection='FeaturesLayout'
p.export_page_mode='CONTENT'
o=plate("Stock",(100,70,3),(0,0,0))
def select_stock():
 bpy.ops.object.select_all(action='DESELECT')
 o.select_set(True)
 bpy.context.view_layer.objects.active=o
for kind in ('CIRCLE','RECT','ROUND','SLOT','CUSTOM','SINK'):
 p.hole_kind=kind
 p.hole_nx=2
 p.hole_dx=20
 assert f.holes()=={'FINISHED'} and m._holes_ready(s,o)
 assert len(o.modifiers)==1
assert f.flatten_selected()=={'FINISHED'}
select_stock()
p.hole_dx=30
assert f.holes()=={'FINISHED'}
assert f.sync_project()=={'FINISHED'}
select_stock()
assert f.holes(action='DELETE')=={'FINISHED'} and not o.modifiers
print('HOLES PASS')
import bmesh
def volume(obj):
 bpy.context.view_layer.update()
 bm=bmesh.new()
 bm.from_object(obj,bpy.context.evaluated_depsgraph_get())
 result=abs(bm.calc_volume(signed=True))
 bm.free()
 return result
p.hole_kind='NUT'
for edge in 'BTRL':
 p.nut_edge=edge
 assert f.holes()=={'FINISHED'}
 assert abs(volume(o)-(21000-6*(3.3*9.3+5.7*2.6)))<.1,volume(o)
assert f.flatten_selected()=={'FINISHED'}
print('NUT PASS')
def trial(kind):
 scene=bpy.data.scenes.new(kind)
 bpy.context.window.scene=scene
 scene.unit_settings.scale_length=.001
 settings=scene.flatfab_settings
 settings.output_collection=kind+"Layout"
 settings.joint_type=kind
 if kind=='KEY':
  a=plate(kind+"A",(60,60,3),(-30,0,0))
  b=plate(kind+"B",(60,60,3),(30,0,0))
 else:
  a=plate(kind+"A",(80,60,3),(0,0,-1.5))
  b=plate(kind+"B",(60,3,30),(0,0,15))
 a.select_set(True)
 assert f.create_joint()=={'FINISHED'}
 return scene,settings,a,b
s,p,a,b=trial('KEY')
r=s.flatfab_joints[0]
ins=r.insert
def check_key():
 bpy.context.view_layer.update()
 for board in (a,b):
  expected=60*60*3-(p.pin_depth+p.pin_gap)*(1.3*p.pin_width+2*p.pin_gap)*3
  assert abs(volume(board)-expected)<.05,(volume(board),expected)
 assert abs(ins.matrix_world.translation.z)<.001
 assert not m._interferences(bpy.context,[a,b,ins])
check_key()
before=volume(ins)
p.pin_width=10
assert f.create_joint()=={'FINISHED'}
check_key()
assert len(s.flatfab_joints)==1 and r.insert==ins
assert abs(volume(ins)-before)>.01
m._require_current_joint(s,r)
p.pin_width=1
m._load_record(bpy.context,r)
assert p.pin_width==10
ins.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
assert f.delete_joint(joint_id=r.joint_id)=={'FINISHED'}
assert not any(obj.get('ff_accessory') for obj in s.objects)
print('KEY PASS')
s,p,a,b=trial('SLIDE')
r=s.flatfab_joints[0]
ins=r.insert
before=volume(a)
p.rail_travel=12
assert f.create_joint()=={'FINISHED'}
assert len(s.flatfab_joints)==1 and r.insert==ins
assert abs(volume(a)-before)>.01
assert abs(volume(a)-(80*60*3-26.2*3.2*3))<.1
assert not m._interferences(bpy.context,[a,b])
m._require_current_joint(s,r)
p.rail_travel=1
m._load_record(bpy.context,r)
assert p.rail_travel==12

assert f.flatten_selected()=={'FINISHED'}
assert f.delete_joint(joint_id=r.joint_id)=={'FINISHED'}
assert not any(obj.get('ff_accessory') for obj in s.objects)
print('SLIDE PASS')
s,p,a,b=trial('WEDGE')
r=s.flatfab_joints[0]
ins=r.insert
before=volume(ins)
p.lock_length=30
assert f.create_joint()=={'FINISHED'}
assert len(s.flatfab_joints)==1 and r.insert==ins
assert abs(volume(ins)-before)>.01
m._require_current_joint(s,r)
p.lock_length=1
m._load_record(bpy.context,r)
assert p.lock_length==30
assert not m._interferences(bpy.context,[a,b,ins])
ins.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
assert f.delete_joint(joint_id=r.joint_id)=={'FINISHED'}
assert not any(obj.get('ff_accessory') for obj in s.objects)
print('WEDGE PASS')
s,p,a,b=trial('LATCH')
r=s.flatfab_joints[0]
ins=r.insert
before=volume(ins)
p.lock_head=5
assert f.create_joint()=={'FINISHED'}
assert len(s.flatfab_joints)==1 and r.insert==ins
assert abs(volume(ins)-before)>.01
m._require_current_joint(s,r)
p.lock_head=1
m._load_record(bpy.context,r)
assert p.lock_head==5
assert not m._interferences(bpy.context,[a,b,ins])
saved=r.joint_id
p.lock_stock=25
try:
 f.create_joint()
except RuntimeError:
 pass
assert r.joint_id==saved and r.insert==ins
m._require_current_joint(s,r)
ins.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
assert f.delete_joint(joint_id=r.joint_id)=={'FINISHED'}
assert not any(obj.get('ff_accessory') for obj in s.objects)
print('LATCH PASS')
bpy.data.collections['KEYLayout'].name='OldKeyLayout'
s,p,a,b=trial('KEY')
r=s.flatfab_joints[0]
ins=r.insert
def expect_stale():
 bpy.context.view_layer.update()
 try:
  m._require_current_joint(s,r)
 except RuntimeError:
  return
 raise AssertionError('stale joint accepted')
ins.location.x+=2
expect_stale()
assert m._sync_joints(bpy.context)==1
a.modifiers[0].object.data.vertices[0].co.y+=1
expect_stale()
assert m._sync_joints(bpy.context)==1
a.modifiers[0].operation='UNION'
expect_stale()
assert m._sync_joints(bpy.context)==1
assert f.flatten_selected()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
assert {m._source(x) for x in flats}=={a,b,ins}
print('BOUND PASS')
s=bpy.data.scenes.new("Checks")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection='ChecksLayout'
p.export_page_mode='CONTENT'
p.stock_name='Birch'
p.stock_color='Red'
p.stock_rotate=False
p.stock_mirror=False
p.gauge_range=True
p.gauge_start=2.8
p.gauge_end=3.2
p.gauge_step_mm=.1
p.gauge_radius=.6
p.gauge_tab=True
p.gauge_labels=True
p.gauge_choice=3.12
p.kerf_mm=.12
p.use_kerf=True
assert f.calibrate()=={'FINISHED'}
p.stock_rotate=True
assert f.stock(action='LOAD')=={'FINISHED'}
assert not p.stock_rotate and abs(p.joint_fit_mm-.06)<1e-5
assert f.gauge()=={'FINISHED'} and len(bpy.context.selected_objects)==2
assert len(m._gauge_widths(p))==5
with tempfile.TemporaryDirectory() as tmp:
 path=pathlib.Path(tmp)/'trial.svg'
 assert f.gauge_svg(filepath=str(path))=={'FINISHED'}
 assert len(ET.parse(path).findall('{*}path'))==2
assert f.flatten_selected()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
assert len(flats)==2
p.stock_kerf=True
p.kerf_mm=.3
assert abs(m._kerf(p,flats[0])-.12)<.00001
assert f.mirror_selected()=={'CANCELLED'}
assert f.rotate_selected_90()=={'CANCELLED'}
print('STOCK GAUGE PASS')
s=bpy.data.scenes.new("Audit")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="AuditLayout"
p.export_page_mode='CONTENT'
roof=plate('Roof',(60,50,3),(0,0,10))
panel=plate('Panel',(60,50,3),(0,0,0))
roof.select_set(True)
assert f.assembly()=={'FINISHED'} and p.findings=='[]'
p.travel_check=20
assert f.assembly()=={'FINISHED'} and '抽出' in m.json.loads(p.findings)[0][2]
assert f.find_issue()=={'FINISHED'}
assert panel.location.z==0
p.travel_check=0
roof.select_set(False)
p.outline_scope='TOP'
assert f.outline()=={'FINISHED'}
assert m._outline_geometry(s,panel,2,('TOP',True,0))[2]==2
assert f.flatten_selected()=={'FINISHED'}
flat=m.generated_objects(bpy.data.collections[p.output_collection])[0]
old=flat.matrix_world.copy()
panel.data.vertices[0].co.z-=.00001
assert f.sync_project()=={'FINISHED'}
assert flat.matrix_world==old
box=[(0,0),(50,0),(50,50),(0,50),(0,0)]
hole=[(1,10),(4,10),(4,14),(1,14),(1,10)]
p.min_web=1.5
assert m._limits(p,[box,hole])
p.min_web=0
p.min_hole=4
assert m._limits(p,[box,hole])
p.min_hole=2
assert not m._limits(p,[box,hole])
print('PATH CORNER LIMITS PASS')
bpy.ops.object.select_all(action="DESELECT")
flat.select_set(True)
bpy.context.view_layer.objects.active=flat
p.export_labels=True
p.split_cuts=True
p.engrave_price=2
p.stock_price=100
p.cut_price=1
for i,layer in enumerate(('MARK','GUIDE','SCORE','ENGRAVE'),1):
 p.aux_index=i
 p.aux_layer=layer
 p.aux_y=p.aux_v=4+i
 assert f.line()=={'FINISHED'}
p.aux_index=1
assert f.line(action='LOAD')=={'FINISHED'} and p.aux_layer=='MARK'
data=m._manufacturing_data(s,[flat])
page=m.compute_export_page(p,data)
with tempfile.TemporaryDirectory() as tmp:
 path=pathlib.Path(tmp)/'layers.svg'
 m.export_svg(path,p,data,page)
 root=ET.parse(path)
 assert len(root.findall('.//{*}line'))==4
 m.export_dxf(path,p,data,page)
 dx=path.read_text(encoding="utf8").split('ENTITIES')[1]
 assert all(layer in dx for layer in ['MARK','GUIDE','SCORE','ENGRAVE'])
rows=list(csv.reader(io.StringIO(m._bill(s,[flat]).decode('utf-8-sig'))))
assert float(rows[1][13])==20 and float(rows[1][14])>.3
p.aux_index=1
assert f.line(action='REMOVE')=={'FINISHED'}
print('AUX COST PASS')
s=bpy.data.scenes.new('BatchCheck')
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection='CombinedLayout'
p.export_page_mode='CONTENT'
a=plate('Q1',(50,20,3),(0,0,0))
b=plate('Q2',(50,20,3),(100,0,0))
a.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
p.bill_group=True
rows=list(csv.reader(io.StringIO(m._bill(s,flats).decode('utf-8-sig'))))
assert len(rows)==2 and int(rows[1][7])==2
fa,fb=flats
mesh=fa.data
fb.location=fa.location
bpy.context.view_layer.update()
fa.data.vertices[0].co.x+=.01
try:
 f.flatten_selected(changed_only=True)
except RuntimeError:
 pass
assert fa.data==mesh
fb.location.x+=100
assert f.flatten_selected(changed_only=True)=={'FINISHED'}
assert fa.data!=mesh
print('GROUP AND REFRESH PASS')
p.stock_name="Birch"
p.kerf_mm=.14
p.stock_rotate=False
assert f.stock(action='SAVE')=={'FINISHED'}
with tempfile.TemporaryDirectory() as tmp:
 path=pathlib.Path(tmp)/'materials.json'
 assert f.stock_export(filepath=str(path))=={'FINISHED'}
 assert f.stock(action='REMOVE')=={'FINISHED'}
 assert f.stock_import(filepath=str(path))=={'FINISHED'}
 assert f.stock_import(filepath=str(path))=={'FINISHED'} and len(p.stock_presets)==1
 p.stock_name="Birch"
 assert f.stock(action='LOAD')=={'FINISHED'} and not p.stock_rotate
p.stock_rotate=True
for original in (a,b):
 m._assign_stock(original,p)
p.reuse_offcut=True
p.offcut_w=65
p.offcut_h=35
p.use_sheet_size=True
p.multi_sheet=True
p.sheet_width_mm=120
p.sheet_height_mm=80
p.sheet_margin_mm=5
p.export_page_mode='SHEET'
p.export_format='SVG'
assert f.repack()=={'FINISHED'}
pages=m._sheet_report(s,flats)
assert len(pages)==2 and abs(pages[0]['rate']-100000/2275)<.01
with tempfile.TemporaryDirectory() as tmp:
 path=pathlib.Path(tmp)/'offcuts.zip'
 assert f.batch_export(filepath=str(path))=={'FINISHED'}
 with zipfile.ZipFile(path) as job:
  widths=sorted(float(ET.fromstring(job.read(name)).get('width')[:-2]) for name in job.namelist() if name.endswith('.svg'))
  assert widths==[65,120]
p.stock_kerf=True
p.use_kerf=True
m._source(flats[0])['ff_kerf_mm']=.18
m._source(flats[1])['ff_kerf_mm']=.24
for part,width in zip(m._manufacturing_data(s,flats),[.18,.24]):
 xs=[x for x,y in part["chains"][0]]
 assert abs(max(xs)-min(xs)-(part['bbox'][2]-part['bbox'][0])-width)<.001
print('OFFCUT STOCK IO PASS')
s,p,a,b=trial('SLIDE')
p.output_collection='PairLabels'
p.export_page_mode='CONTENT'
assert f.flatten_selected()=={'FINISHED'}
assert f.number()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
p.joint_labels=True
p.label_mode='CODE'
assert all('J001' in m._part_label(part,p) for part in m.export_object_data(s,flats))
assert 'J001' in m._bill(s,flats).decode('utf-8-sig')
print('PAIR PASS')
flats[0].scale.x=1.1
assert f.preflight()=={'CANCELLED'}
flats[0].scale.x=1
assert f.preflight()=={'FINISHED'}
s,p,a,b=trial('EDGE_INSERT')
p.output_collection='PairDetail'
p.export_page_mode='CONTENT'
assert f.flatten_selected()=={'FINISHED'}
assert f.number()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
assert '齿01↔槽01' in m._bill(s,flats).decode('utf-8-sig')
bpy.ops.object.select_all(action='DESELECT')
a.select_set(True)
b.select_set(True)
bpy.context.view_layer.objects.active=b
p.min_web=.1
assert f.assembly()=={'FINISHED'}
p.min_web=0
p.export_format='PDF'
bpy.context.view_layer.objects.active=flats[0]
flats[0].select_set(True)
assert f.line()=={'FINISHED'}
assert f.preflight()=={'CANCELLED'}
assert f.line(action='REMOVE')=={'FINISHED'}
assert f.preflight()=={'FINISHED'}
print('PREFLIGHT PAIR GUARDS PASS')
s=bpy.data.scenes.new("Failures")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="FailuresLayout"
p.export_page_mode="CONTENT"
a=plate("First",(40,25,3),(0,0,0))
b=plate("Second",(40,25,3),(80,0,0))
a.select_set(True)
arr=a.modifiers.new("Test","ARRAY")
arr.count=2
arr.relative_offset_displace.x=1.2
assert f.flatten_selected()=={'FINISHED'}
arr.count=3
assert f.preflight()=={'CANCELLED'}
other=next(o for o in m.generated_objects(bpy.data.collections[p.output_collection]) if m._source(o)==b)
other.location.y+=120
bpy.context.view_layer.update()
assert f.flatten_selected(changed_only=True)=={'FINISHED'}
assert f.preflight()=={'FINISHED'}
arr.count=3
while len(b.data.uv_layers)<8:
 b.data.uv_layers.new()
try:
 uvresult=f.update_uv()
except RuntimeError:
 uvresult={'CANCELLED'}
assert uvresult=={'CANCELLED'} and m.UV_MAP_NAME not in a.data.uv_layers
b.data.uv_layers.remove(b.data.uv_layers[-1])
assert f.update_uv()=={'FINISHED'}
assert a.data.uv_layers[m.UV_MAP_NAME].active_render
assert f.update_uv()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
dupe=flats[0].copy()
bpy.data.collections[p.output_collection].objects.link(dupe)
dupe.location.y+=80
assert f.preflight()=={'CANCELLED'}
print('UV ARRAY DUPLICATE PASS')
bpy.data.objects.remove(dupe,do_unlink=True)
def uv_values(obj):
 return [tuple(v.vector) for v in obj.data.uv_layers[m.UV_MAP_NAME].uv]
before_uv=[uv_values(obj) for obj in (a,b)]
other.location.x+=50
real=m.write_layout_uv
written=[]
def broken(obj,*args):
 result=real(obj,*args)
 written.append(obj)
 if len(written)==2:
  raise RuntimeError("simulated failure")
 return result
m.write_layout_uv=broken
try:
 try:
  result=f.update_uv()
 except RuntimeError:
  result={'CANCELLED'}
 assert result=={'CANCELLED'} and len(written)==2
 assert [uv_values(obj) for obj in (a,b)]==before_uv
finally:
 m.write_layout_uv=real
assert f.update_uv()=={'FINISHED'}
assert [uv_values(obj) for obj in (a,b)]!=before_uv
print('UV ROLLBACK PASS')
import tempfile,pathlib
s=bpy.data.scenes.new('Roundtrip')
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection='RoundtripLayout'
p.export_page_mode='SHEET'
p.sheet_width_mm=200
p.sheet_height_mm=140
p.use_sheet_size=p.multi_sheet=p.use_kerf=p.split_cuts=True
p.kerf_mm=.15
p.gap_mm=8
p.sync_uv=True
a=plate("Deck",(90,60,3),(0,0,-1.5))
b=plate("Wall",(60,3,35),(0,0,17.5))
a.select_set(True)
p.joint_type='WEDGE'
assert f.create_joint()=={'FINISHED'}
b.select_set(False)
bpy.context.view_layer.objects.active=a
p.hole_kind='SINK'
p.hole_x=17
p.hole_y=17
assert f.holes()=={'FINISHED'}
assert f.outline()=={'FINISHED'}
b.select_set(True)
assert f.flatten_selected()=={'FINISHED'}
assert f.number()=={'FINISHED'}
assert f.preflight()=={'FINISHED'}
assert f.update_uv()=={'FINISHED'}
with tempfile.TemporaryDirectory() as folder:
 path=str(pathlib.Path(folder)/'装配.blend')
 bpy.ops.wm.save_as_mainfile(filepath=path,relative_remap=False)
 bpy.ops.wm.open_mainfile(filepath=path)
 s=bpy.data.scenes['Roundtrip']
 bpy.context.window.scene=s
 p=s.flatfab_settings
 a,b=s.objects['Deck'],s.objects['Wall']
 assert f.preflight()=={'FINISHED'}
 r=s.flatfab_joints[0]
 mat=bpy.data.materials.new("AccessoryStock")
 for piece in (a,b,r.insert):
  piece.data.materials.append(mat)
 r.insert.data.uv_layers.new(name='Artwork')
 a.name='Renamed'
 bpy.ops.object.select_all(action='DESELECT')
 a.select_set(True)
 b.select_set(True)
 bpy.context.view_layer.objects.active=b
 m._load_record(bpy.context,r)
 p.lock_length=25
 assert f.create_joint()=={'FINISHED'}
 assert f.preflight()=={'CANCELLED'}
 assert f.sync_project()=={'FINISHED'}
 assert f.preflight()=={'FINISHED'}
 assert all(m.UV_MAP_NAME in o.data.uv_layers for o in (a,b,r.insert))
 assert r.insert.active_material==mat and 'Artwork' in r.insert.data.uv_layers
 for fmt in ['SVG','DXF','PDF']:
  p.export_format=fmt
  target=pathlib.Path(folder)/(fmt+'.zip')
  assert f.batch_export(filepath=str(target))=={'FINISHED'}
  with zipfile.ZipFile(target) as job:
   assert not job.testzip() and 'Renamed' in job.read('BOM.csv').decode('utf-8-sig')
print('ROUNDTRIP PASS')
s=bpy.data.scenes.new("Recovery")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="RecoveryLayout"
p.export_page_mode="CONTENT"
a=plate("Recovery",(60,40,3),(0,0,0))
assert f.holes()=={'FINISHED'}
assert f.outline()=={'FINISHED'}
for label in ("HOLES","OUTLINE"):
 for delete_helper in (False,True):
  mod=next(mod for mod in a.modifiers if mod.name.endswith(label))
  uid=mod.object.get(m.JOINT_ID_TAG)
  if delete_helper:
   bpy.data.objects.remove(mod.object,do_unlink=True)
  else:
   a.modifiers.remove(mod)
  assert f.sync_project()=={'FINISHED'}
  assert not any(h.get(m.JOINT_ID_TAG)==uid for h in s.objects)
  assert len(a.modifiers)==2 and all(mod.object for mod in a.modifiers)
assert f.flatten_selected()=={'FINISHED'}
p.clear_before_build=False
bpy.ops.object.select_all(action="DESELECT")
a.select_set(True)
assert f.flatten_selected()=={'CANCELLED'}
assert f.preflight()=={'FINISHED'}
print("RECOVERY PASS")
s,p,a,b=trial('KEY')
p.workflow='JOINTS'
r=s.flatfab_joints[0]
r.pair_number=41
p.record_search="j041"
assert len(list(m._matching_records(s,set())))==1
p.record_selected=True
assert not list(m._matching_records(s,set()))
assert len(list(m._matching_records(s,{a.name})))==1
p.record_search='独立插销'
assert len(list(m._matching_records(s,{b.name})))==1
a.name='NewName'
p.record_search='newname'
assert len(list(m._matching_records(s,{b.name})))==1
p.joint_type='EDGE_INSERT'
bpy.ops.object.select_all(action="DESELECT")
assert f.focus_joint(joint_id=r.joint_id)=={'FINISHED'}
assert set(bpy.context.selected_objects)=={a,b} and p.joint_type=='KEY'
p.pin_width=9
for page in ('PARTS','JOINTS','LAYOUT','OUTPUT'):
 p.workflow=page
 assert p.pin_width==9
assert f.create_joint()=={'FINISHED'} and len(s.flatfab_joints)==1
print('WORKFLOW UI PASS')
s=bpy.data.scenes.new('Library')
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="MixedStock"
assert f.stock_defaults()=={'FINISHED'} and len(p.stock_presets)==12
p.stock_pick='透明亚克力 3mm'
assert p.stock_name=='透明亚克力 3mm' and p.solidify_thickness_mm==3 and p.kerf_mm==0
p.kerf_mm=.12
assert f.stock(action='SAVE')=={'FINISHED'}
assert f.stock_defaults()=={'FINISHED'} and len(p.stock_presets)==12
with tempfile.TemporaryDirectory() as tmp:
 path=str(pathlib.Path(tmp)/"多组.json")
 assert f.stock_export(filepath=path)=={'FINISHED'}
 p.stock_presets.clear()
 assert f.stock_import(filepath=path)=={'FINISHED'}
 assert f.stock_import(filepath=path)=={'FINISHED'} and len(p.stock_presets)==12
p.stock_pick='桦木多层板 5mm'
assert p.solidify_thickness_mm==5 and not p.stock_rotate
p.stock_pick='透明亚克力 3mm'
assert abs(p.kerf_mm-.12)<.00001 and p.stock_rotate
a=plate("Thin",(40,25,3),(0,0,0))
b=plate("Thick",(40,25,5),(80,0,0))
a.select_set(True)
assert f.match_stock()=={'FINISHED'}
assert not a.get('flatfab_stock') and not b.get('flatfab_stock')
b.select_set(False)
assert f.set_stock()=={'FINISHED'}
b.select_set(True)
a.select_set(False)
p.stock_pick="透明亚克力 5mm"
assert f.set_stock()=={'FINISHED'}
a.select_set(True)
p.multi_sheet=p.use_sheet_size=True
assert f.flatten_selected()=={'FINISHED'}
flats=m.generated_objects(bpy.data.collections[p.output_collection])
assert {m._stock_key(s,x)[1] for x in flats}=={3,5}
assert len(m._sheet_report(s,flats))==2
bpy.ops.object.select_all(action='DESELECT')
a.select_set(True)
b.select_set(True)
p.stock_name=''
assert f.set_stock()=={'FINISHED'}
assert 'ff_kerf_mm' not in a
p.stock_presets.clear()
for thick in (3,5):
 p.stock_name=f"Wood {thick}"
 p.solidify_thickness_mm=thick
 assert f.stock(action="SAVE")=={'FINISHED'}
assert f.match_stock()=={'FINISHED'}
assert a["flatfab_stock"]=="Wood 3" and b["flatfab_stock"]=="Wood 5"
assert a.dimensions.z==3 and b.dimensions.z==5
for key in p.bl_rna.properties.keys():
 if key.startswith(('gauge_','nut_','hole_','pin_','rail_','lock_')) and key!='lock_group_name':
  assert p.bl_rna.properties[key].description,key
print("MIXED STOCK AND TOOLTIPS PASS")
s=bpy.data.scenes.new("ZeroBevel")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="ZeroLayout"
p.export_page_mode="CONTENT"
a=plate("Rounded",(60,40,3),(0,0,0))
p.bevel_mm=0
assert p.bevel_mm==0 and f.bevel()=={'FINISHED'} and not a.modifiers
assert f.outline()=={'FINISHED'}
uid=a[m.OUTLINE_ID]
assert f.flatten_selected()=={'FINISHED'}
flat=m.generated_objects(bpy.data.collections[p.output_collection])[0]
before=m.edge_chains_from_mesh(flat,s)
bpy.ops.object.select_all(action='DESELECT')
a.select_set(True)
bpy.context.view_layer.objects.active=a
p.bevel_mm=.5
assert f.bevel()=={'FINISHED'} and m.BEVEL_NAME in a.modifiers
p.bevel_mm=0
assert f.bevel()=={'FINISHED'} and m.BEVEL_NAME not in a.modifiers
assert a[m.OUTLINE_ID]==uid and f.preflight()=={'FINISHED'}
assert f.flatten_selected(refresh=True)=={'FINISHED'}
assert m.edge_chains_from_mesh(flat,s)==before
p.stock_name="Flat only"
assert f.stock(action='SAVE')=={'FINISHED'}
p.bevel_mm=1
assert f.stock(action='LOAD')=={'FINISHED'} and p.bevel_mm==0
bpy.ops.object.select_all(action='DESELECT')
a.select_set(True)
bpy.context.view_layer.objects.active=a
manual=a.modifiers.new("Manual","BEVEL")
p.bevel_mm=1
assert f.bevel()=={'FINISHED'}
a.scale.x=2
p.bevel_mm=0
assert f.bevel()=={'FINISHED'} and a.modifiers.get("Manual")==manual
assert m.BEVEL_NAME not in a.modifiers
print("ZERO BEVEL PASS")

# Keep camera/light, hidden meshes and previous previews out of placement bounds.
s=bpy.data.scenes.new('SideLayout')
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
p.output_collection="SideLayout_test"
p.export_page_mode="CONTENT"
p.clear_before_build=True
for kind in ('camera','light'):
    getattr(bpy.ops.object,kind+'_add')(location=(10000,10000,10000))
hidden=plate("Hidden",(100,200,4),(5000,0,0))
hidden.hide_set(True)
obstacle=plate('Other',(50,80,12),(200,30,0))
a=plate('Panel',(100,60,3),(0,0,0))
assert f.flatten_selected()=={'FINISHED'}
col=bpy.data.collections[p.output_collection]
def frame_bounds():
    bpy.context.view_layer.update()
    frame,=[o for o in col.objects if o.get(m.SHEET_TAG)]
    assert frame.hide_select and frame.hide_render and not frame.data.polygons
    frame_box=m.object_world_xy_bounds_bu(frame)
    x0,y0,x1,y1=m.combined_world_xy_bounds_bu(m.generated_objects(col))
    assert frame_box[0]<=x0 and frame_box[1]<=y0 and frame_box[2]>=x1 and frame_box[3]>=y1
    return tuple(round(x,3) for x in frame_box)
assert frame_bounds()==(245,-15,355,55),frame_bounds()
flat,=m.generated_objects(col)
data=m.export_object_data(s,[flat])
assert tuple(round(x,3) for x in data[0]['bbox'])==(0,0,100,60),data
for operator in (f.repack,f.repack_preserve,f.update_sheet):
    assert operator()=={'FINISHED'}
    assert frame_bounds()==(245,-15,355,55),frame_bounds()
obstacle.location.x+=90
assert f.flatten_selected(refresh=True)=={'FINISHED'}
assert frame_bounds()[0]==335
assert data[0]['chains']==m.export_object_data(s,[flat])[0]['chains']
p.clear_before_build=False
obstacle.select_set(True)
flat.select_set(False)
bpy.context.view_layer.objects.active=obstacle
assert f.flatten_selected()=={'FINISHED'}
assert len(m.generated_objects(col))==2
assert frame_bounds()[0]==335
m._check_lines(s,m.generated_objects(col))
p.use_sheet_size=p.multi_sheet=True
p.sheet_width_mm=120
p.sheet_height_mm=100
p.sheet_margin_mm=5
p.export_page_mode="SHEET"
assert f.repack()=={'FINISHED'}
assert frame_bounds()==(335,-30,595,70),frame_bounds()
assert len(m._sheet_report(s,m.generated_objects(col)))==2
assert f.repack_preserve()=={'FINISHED'}
assert frame_bounds()==(335,-30,595,70)
assert f.preflight()=={'FINISHED'}
assert f.update_uv()=={'FINISHED'}
print("SIDE LAYOUT PASS")

s=bpy.data.scenes.new("Plate references")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
s=bpy.context.scene
p=s.flatfab_settings
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete()
a=plate('左侧板',(100,80,3),(0,0,0))
p.show_plate_names=p.show_hole_numbers=True
p.hole_kind='CIRCLE'
p.hole_w=6
p.hole_nx=p.hole_ny=1
for line in m._HOLE_GRID:
 for value,label in line:
  assert f.holes(action='NEW')=={'FINISHED'}
  p.hole_origin=value
  p.hole_x=12 if value!='CENTER' and value[1]!='C' else 0
  p.hole_y=10 if value[0]!='C' else 0
  assert f.holes()=={'FINISHED'}
assert f.holes(action='LOAD',group_id=3)=={'FINISHED'}
assert p.hole_origin=='TR' and p.hole_group==3
p.hole_x=17
assert f.holes()=={'FINISHED'}
def positions(o):
 return {k:tuple(round(i,3) for i in (o.matrix_world.inverted()@pt)) for k,pt in m._hole_label_points(s,o)}
expected={str(i+1):(x,y,0) for i,(x,y) in enumerate(( (x,y) for y in (30,0,-30) for x in (-38,0,38)))}
expected['3']=(33,30,0)
assert positions(a)==expected,positions(a)
print('NINE PASS')
from mathutils import Vector
a.rotation_euler=(.45,.32,.57)
a.location=(80,110,230)
bpy.context.view_layer.update()
p.hole_origin='CURSOR'
p.hole_x=p.hole_y=0
s.cursor.location=a.matrix_world @ Vector((18,15,40))
assert f.holes()=={'FINISHED'}
assert positions(a)['3']==(18,15,0),positions(a)
s.cursor.location=a.matrix_world @ Vector((15,-15,-12))
p.hole_w=5
assert f.holes()=={'FINISHED'}
assert positions(a)['3']==(18,15,0)
assert f.holes(action='PICK')=={'FINISHED'}
assert positions(a)['3']==(15,-15,0)
assert f.holes(action='LOAD',group_id=1)=={'FINISHED'}
assert p.hole_origin=='TL'
assert f.holes(action='DELETE')=={'FINISHED'}
assert f.holes(action='NEW')=={'FINISHED'} and p.hole_group==1
assert f.holes()=={'FINISHED'}
assert positions(a)['3']==(15,-15,0)
p.output_collection='Refs'
p.export_page_mode='CONTENT'
assert f.flatten_selected()=={'FINISHED'}
flat,=m.generated_objects(bpy.data.collections[p.output_collection])
a.name='Renamed'
assert m._source_name(flat)==a.name and m._source(flat)==a
assert len(m.edge_chains_from_mesh(flat,s))==10
assert f.preflight()=={'FINISHED'}
bpy.ops.object.select_all(action='DESELECT')
a.select_set(True)
bpy.context.view_layer.objects.active=a
bpy.ops.object.duplicate(linked=False)
copy=bpy.context.object
copy.location.x+=400
bpy.context.view_layer.update()
m._sync_selection(bpy.context)
assert positions(copy)==positions(a)
assert f.holes(action='LOAD',group_id=3)=={'FINISHED'}
p.hole_nx=2
assert f.holes()=={'FINISHED'}
assert len(m._hole_label_points(s,copy))==10 and len(m._hole_label_points(s,a))==9
legacy=m._hole_records(a)['1']
legacy.pop('hole_origin')
legacy['hole_x']=12
legacy['hole_y']=9
m._replace_holes(s,copy,{'1':legacy})
saved=positions(copy)
assert f.holes(action='LOAD',group_id=1)=={'FINISHED'}
assert p.hole_origin=='CENTER' and f.holes()=={'FINISHED'}
assert positions(copy)==saved
print('HOLE REFERENCE AND LABELS PASS')

s=bpy.data.scenes.new("All hole types")
bpy.context.window.scene=s
s.unit_settings.scale_length=.001
p=s.flatfab_settings
a=plate("Reference",(100,80,3),(0,0,0))
s.cursor.location=(8,7,30)
for kind in ('CIRCLE','RECT','ROUND','SLOT','SINK','CUSTOM'):
 p.hole_kind=kind
 for origin in [key for row in m._HOLE_GRID for key,_ in row]+['CURSOR']:
  p.hole_origin=origin
  p.hole_x=p.hole_y=12
  assert f.holes()=={'FINISHED'}
  assert f.holes(action='LOAD',group_id=1)=={'FINISHED'}
  assert p.hole_origin==origin and len(m._hole_records(a))==1
  assert m._holes_ready(s,a)
  assert volume(a)<24000
 print(kind,'ORIGINS PASS')
p.hole_kind='NUT'
for edge in 'BTRL':
 p.nut_edge=edge
 for origin in ('START','END','CENTER','CURSOR'):
  p.nut_origin=origin
  p.hole_x=10
  assert f.holes()=={'FINISHED'}
  assert f.holes(action='LOAD',group_id=1)=={'FINISHED'}
  assert p.nut_origin==origin
  xy=positions(a)['1']
  axis=int(edge in 'LR')
  expected={'START':(-40,-30),'END':(40,30),'CENTER':(10,10),'CURSOR':(18,17)}[origin][axis]
  assert abs(xy[axis]-expected)<.001,(edge,origin,xy)
  assert volume(a)<24000
print('NUT ORIGINS PASS')
