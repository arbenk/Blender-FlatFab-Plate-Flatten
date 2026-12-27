"""Blender foreground smoke test. Run only in a dedicated factory-startup process."""
import bpy,zipfile,types,sys
if bpy.app.background or '--factory-startup' not in sys.argv or bpy.data.filepath:
 raise RuntimeError('Launch a dedicated foreground Blender with --factory-startup')
bpy.context.preferences.view.show_splash=False
m=types.ModuleType('flat_test')
sys.modules[m.__name__]=m
exec(compile(zipfile.ZipFile('dist/flatfab_plate_flatten.zip').read('__init__.py'),'addon','exec'),m.__dict__)
pages=set()
seen=set()
sections=set()
order=[]
orig_section=m._section
def section(layout,key,title,icon,opened=False,note=""):
 assert opened == (key in {"base","corners","joint","sheet","flatten","pack","format","checks"}),key
 body=orig_section(layout,key,title,icon,True,note)
 if body is not None:
  sections.add(key)
  order.append(key)
 return body
m._section=section
actions=[]
icons_by_action={}
orig_primary=m._primary
def primary(layout,operator,text,glyph):
 actions.append(operator)
 icon=m._action_icons[glyph]
 assert icon.icon_id==icons_by_action.setdefault((operator,text),icon.icon_id)

 return orig_primary(layout,operator,text,glyph)
m._primary=primary
orig=m.FLATFAB_PT_main.draw
def draw(self,context):
 actions.clear()
 orig(self,context)
 addon=context.preferences.addons.get(m.ADDON_ID)
 single=bool(addon and addon.preferences.interface_mode=="SINGLE")
 page=context.scene.flatfab_settings.workflow
 assert actions.count("flatfab.initialize")==int(single or page=="PARTS")
 assert actions.count("flatfab.sync_project")==int(single or page=="JOINTS")
 if "flatfab.initialize" in actions:
  assert actions[-1]=="flatfab.initialize"
 pages.add(context.scene.flatfab_settings.workflow)
 if context.scene.flatfab_settings.workflow=='JOINTS': seen.add(context.scene.flatfab_settings.joint_type)
m.FLATFAB_PT_main.draw=draw
m.register()
addon=bpy.context.preferences.addons.new()
addon.module=m.ADDON_ID
prefs=addon.preferences
assert prefs.interface_mode=="TABS"
assert [(i.identifier,i.value) for i in prefs.bl_rna.properties["interface_mode"].enum_items]==[("SINGLE",1),("TABS",0)]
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
a=plate('A',(100,100,3),(0,0,-1.5))
b=plate('B',(60,3,30),(0,0,15))
a.select_set(True)
f=bpy.ops.flatfab
f.create_joint()
p.joint_round_slots=True
p.joint_extension_mm=2
f.create_joint()
f.create_edge_insert_batch()
assert len(s.flatfab_joints)==1
bpy.context.view_layer.update()
print('GEOM',[(x.object.dimensions[:],len(x.object.data.vertices)) for x in a.modifiers])
assert abs(a.modifiers[0].object.dimensions.y-3)<.001
assert len(a.modifiers[0].object.data.vertices)>16
assert abs(b.modifiers[0].object.dimensions.z-5)<.2
p.joint_tolerance_mm=1.7
assert abs(p.joint_tolerance_mm-1.7)<.001

p.stock_name='亚克力'
p.aux_show=True
p.gauge_range=True
p.reuse_offcut=True
p.travel_check=10
p.findings='[["A","B","test"]]'
p.export_labels=True
p.use_sheet_size=True
p.multi_sheet=True
p.split_cuts=True
p.use_kerf=True
p.kerf_mm=.15
f.stock(action='SAVE')
for k in p.bl_rna.properties.keys():
 if k.startswith('ui_'): setattr(p,k,True)
area=next(a for a in bpy.context.screen.areas if a.type=='VIEW_3D')
area.spaces.active.show_region_ui=True
region=next(r for r in area.regions if r.type=='UI')
def steps():
 region.active_panel_category='制造'
 b.select_set(False)
 p.joint_type='H_CLASP'
 p.joint_extension_mm=0
 yield
 b.select_set(True)
 yield
 print('AUTO',p.joint_type,p.joint_extension_mm,flush=True)
 assert p.joint_type=='EDGE_INSERT' and p.joint_extension_mm==2
 p.joint_extension_mm=4
 yield
 assert p.joint_extension_mm==4
 f.create_joint()
 a.select_set(False)
 yield
 p.joint_extension_mm=0
 a.select_set(True)
 yield
 assert p.joint_extension_mm==4
 p.show_projection=p.show_rates=True
 for page in ['PARTS','LAYOUT','OUTPUT','JOINTS']:
  p.workflow=page
  area.tag_redraw()
  yield
 print("PAGES",pages,sections,flush=True)
 assert len(pages)==4 and len(sections)==18
 for kind in ['CROSS','THROUGH','EDGE_CONNECT','H_CLASP','EDGE_INSERT','KEY','SLIDE','WEDGE','LATCH']:
  p.export_format='DXF' if kind in {'CROSS','KEY'} else 'SVG'
  p.hole_kind='NUT'
  p.joint_type=kind
  area.tag_redraw()
  yield
  assert p.joint_type==kind
 assert len(seen)==9,seen
 p.workflow='OUTPUT'
 for fmt in ('PDF','DXF','SVG'):
  p.export_format=fmt
  p.export_page_mode='CONTENT'
  area.tag_redraw()
  yield
 p.workflow='PARTS'
 for hole in ('SINK','CUSTOM','ROUND','NUT'):
  p.hole_kind=hole
  area.tag_redraw()
  yield
 expected=sections.copy()
 sections.clear()
 p.workflow="JOINTS"
 p.joint_extension_mm=7
 order.clear()
 p.bevel_mm=0
 icons_by_action.clear()
 prefs.interface_mode="SINGLE"
 yield
 assert order.index("base")<order.index("corners")<order.index("holes")<order.index("checks")<order.index("stock")<order.index("gauge")
 assert sections==expected,(sections,expected)
 sections.clear()
 single_icons=icons_by_action.copy()
 assert ("flatfab.sync_project","同步工程") in single_icons
 prefs.interface_mode="TABS"
 yield
 for page in ("PARTS","LAYOUT","OUTPUT","JOINTS"):
  p.workflow=page
  sections.clear()
  icons_by_action.clear()
  area.tag_redraw()
  yield
  assert icons_by_action and all(single_icons[key]==value for key,value in icons_by_action.items())
 print("ICON PARITY PASS",flush=True)
 assert "joint" in sections and not sections.intersection({"sheet","base","format"})
 assert p.workflow=="JOINTS" and p.joint_extension_mm==7
 bpy.context.preferences.addons.remove(addon)
 print("SINGLE TO TABS PASS",flush=True)
 for key in m._ACTION_GLYPHS:
  icon=m._action_icons[key]
  pixels=icon.image_pixels_float[:]
  assert icon.icon_id and any(pixels[3::4])
  assert all(g>r and g>b for r,g,b,a in zip(*(pixels[i::4] for i in range(4))) if a)
 m.unregister()
 icons_by_action.clear()  # Blender assigns new icon IDs on registration.
 assert m._action_icons is None
 m.register()
 assert all(m._action_icons[k].icon_id for k in m._ACTION_GLYPHS)
 print('AUTO UI PASS',seen,flush=True)
iterator=steps()
def tick():
 try:
  next(iterator)
  return .32
 except StopIteration:pass
 except Exception:
  import traceback;traceback.print_exc()
 bpy.ops.wm.quit_blender()
bpy.app.timers.register(tick,first_interval=1)
