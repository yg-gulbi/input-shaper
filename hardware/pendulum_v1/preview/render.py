"""Cycles product views from millimetre CAD, standalone Blender 5.x, no active scene."""
import sys, bpy, math
from mathutils import Vector
from pathlib import Path
from math import radians
dest,level=sys.argv[sys.argv.index('--')+1:]
out=Path(dest)
root=Path(__file__).resolve().parents[1]
samples=int(level)
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
s.render.engine='CYCLES'
s.cycles.samples=samples
s.cycles.use_denoising=True
s.cycles.max_bounces=5
s.cycles.adaptive_threshold=.027
s.render.resolution_percentage=100 if samples>=12 else 42
s.render.image_settings.file_format='PNG'
s.render.image_settings.color_mode='RGB'
s.view_settings.view_transform='AgX'
s.view_settings.look='AgX - Medium High Contrast'
s.world=bpy.data.worlds.new('Studio')
s.world.use_nodes=True
bg=next(n for n in s.world.node_tree.nodes if n.type=='BACKGROUND')
bg.inputs[0].default_value=(.80,.90,1.,1.)
bg.inputs[1].default_value=.6
U=Vector((0,0,1))
def mat(n,c,metal=0.0,rough=.39):
    m=bpy.data.materials.new(n)
    m.use_nodes=True
    shader=next(n for n in m.node_tree.nodes if n.type=='BSDF_PRINCIPLED')
    shader.inputs['Base Color'].default_value=(*c,1)
    shader.inputs['Roughness'].default_value=rough
    shader.inputs['Metallic'].default_value=metal
    return m
floor=mat('pearl',(.75,.81,.86),0,.68)
teal=mat('lagoon',(.014,.29,.32),.12)
pocket=mat('teal pocket',(.008,.13,.16))
orange=mat('apricot',(.98,.18,.015),.08)
cup=mat('steel blue',(.108,.225,.38),.12)
cross=mat('light rim',(.29,.53,.75))
crossball=mat('apricot face',(1.,.42,.06))
cord=mat('cord',(.026,.051,.077),0,.75)
pad=mat('pad',(.035,.044,.059),.2)
jaw=mat('matte graphite',(.128,.148,.18),.62,.33)
def model(name,material,pos,section=False,angle=0):
    path=out/(name+'_half.stl') if section else root/'print'/(name+'.stl')
    bpy.ops.wm.stl_import(filepath=str(path),global_scale=.1,use_scene_unit=False)
    obj=bpy.context.object
    obj.data.materials.append(material)
    obj.location=pos
    obj.rotation_euler.z=math.radians(angle)
    if name=='rg2_handle' or section:
        obj.data.materials.append(pocket if not section else cross if name=='goal_cup' else crossball)
        for p in obj.data.polygons:
            if section and abs(p.center.y)<1e-5 and p.normal.y<-.999: p.material_index=1
            if not section and abs(abs(p.center.y)-.98)<1e-5 and abs(p.normal.y)>.999: p.material_index=1
    bpy.ops.object.shade_smooth_by_angle(angle=radians(22))
    print(name,'dims cm',tuple(obj.dimensions))
    return obj
def cylinder(center,r,h,m):
    bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=r,depth=h,location=center)
    obj=bpy.context.object
    obj.data.materials.append(m)
    bpy.ops.object.shade_smooth_by_angle(angle=radians(20))
    return obj
def optics(direction,width,height,span,z):
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    e=Vector(direction).normalized()
    r=U.cross(e).normalized()
    a=U.cross(r)
    target=U*z
    bpy.ops.object.camera_add(location=target+e*60)
    cam=bpy.context.object
    s.camera=cam
    cam.rotation_euler=(-e).to_track_quat('-Z','Y').to_euler()
    cam.data.type='ORTHO'
    cam.data.ortho_scale=span
    cam.data.clip_end=400
    s.render.resolution_x=width
    s.render.resolution_y=height
    bpy.ops.mesh.primitive_plane_add(size=550,location=(0,0,-.004))
    bpy.context.object.data.materials.append(floor)
    def light(n,vec,size,power,c):
        data=bpy.data.lights.new(n,'AREA')
        data.shape='DISK'
        data.size=size
        data.energy=power
        data.color=c
        ob=bpy.data.objects.new(n,data)
        s.collection.objects.link(ob)
        ob.location=vec+target
        ob.rotation_euler=(-vec).to_track_quat('-Z','Y').to_euler()
    k=1.65 if z>6 else 1.
    light('soft left',(-r*9-a*6+U*14)*k,12*k,2500*k*k,(1.,.946,.88))
    light('fill',(r*9-a*6+U*6)*k,10*k,1150*k*k,(.76,.87,1.))
    light('rim',(r*3+a*9+U*13)*k,9*k,2650*k*k,(1.,1.,1.))
    return r,a
def save(name):
    print('Rendering',name,samples,flush=True)
    s.render.filepath=str(out/(name+'.png'))
    bpy.ops.render.render(write_still=True)
def fingers():
    path=root.parents[2]/'ws_dsr/src/onrobot-ros2/onrobot_rg_description/meshes/rg2/visual/inner_finger.stl'
    for sign in [1,-1]:
        bpy.ops.wm.stl_import(filepath=str(path),global_scale=100.,use_scene_unit=False)
        obj=bpy.context.object
        obj.data.materials.append(jaw)
        obj.data.materials.append(pad)
        for p in obj.data.polygons:
            if p.center.y>1.60: p.material_index=1
        obj.rotation_euler=(math.pi,0,math.pi if sign<0 else 0)
        obj.location=(sign*.03961148,sign*2.874995,19.5+.4+5.2798573)
        bpy.ops.object.shade_smooth_by_angle(angle=radians(23))
r,a=optics((.91,-.49,.35),720,1500,29.8,12.28)
model('goal_cup',cup,(0,0,0))
model('ball_24',orange,U*3.4)
model('rg2_handle',teal,U*19.5)
cylinder(U*13.3,.05,18.8,cord)
cylinder(U*22.875,.20,.35,cord)
fingers()
save('suspended')
r,a=optics((.46,-1,.525),1450,603,16.1,1.59)
model('rg2_handle',teal,-5.40*r,angle=-7)
model('ball_24',orange,-1.03*r-.62*a)
model('goal_cup',cup,4.12*r+.19*a)
save('kit')
r,a=optics((0,-1,.435),1450,603,14.7,1.38)
for side in [-1,1]:
    offset=side*r*3.58
    model('goal_cup',cup,offset,side>0)
    model('ball_24',orange,offset+U*.3,side>0)
    cylinder(offset+U*5.8,.05,10,cord)
    cylinder(offset+U*.625,.2,.35,cord)
save('seated')
