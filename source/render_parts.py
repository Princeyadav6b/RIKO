"""Render each V3 module (from the CAD STL) on its own, plus an exploded full-robot view.
Run with Blender's Python (bpy). Output: /home/user/RIKO/renders/parts/*.png
"""
import glob, math, os, sys
import bpy
from mathutils import Vector

STL_DIR = '/home/user/render_work/stl'
OUT_DIR = '/home/user/RIKO/renders/parts'
os.makedirs(OUT_DIR, exist_ok=True)

LABEL = {
    '01_Head': 'Head',
    '02_Neck': 'Neck',
    '03_Torso_Battery_Computer': 'Chest, battery and computer',
    '04_Pelvis_Waist': 'Pelvis and waist',
    '05_Left_Arm_Hand': 'Left arm and hand',
    '06_Right_Arm_Hand': 'Right arm and hand',
    '07_Left_Leg': 'Left leg',
    '08_Right_Leg': 'Right leg',
    '09_Outer_Covers': 'Outer covers',
}
WHITE_COVER = {'09_Outer_Covers'}


def clear_scene():
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete()
    for m in list(bpy.data.meshes):
        if m.users == 0:
            bpy.data.meshes.remove(m)
    for mat in list(bpy.data.materials):
        if mat.users == 0:
            bpy.data.materials.remove(mat)


def make_mat(name, rgb, metal, rough):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (*rgb, 1)
    bsdf.inputs['Metallic'].default_value = metal
    bsdf.inputs['Roughness'].default_value = rough
    return mat


def import_stl(path):
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=path)
    objs = [o for o in bpy.data.objects if o not in before]
    for o in objs:
        o.rotation_euler = (0, 0, 0)
    return objs


def bbox_centre(objs):
    bpy.context.view_layer.update()
    pts = []
    for o in objs:
        for v in o.data.vertices:
            pts.append(o.matrix_world @ v.co)
    lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    return (lo + hi) / 2, (hi - lo).length


def setup_scene(target, radius, res=(1100, 1400)):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 48
    scene.cycles.use_denoising = False
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.image_settings.file_format = 'PNG'
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.exposure = -0.3
    world = bpy.data.worlds.new('W')
    world.use_nodes = True
    world.node_tree.nodes['Background'].inputs['Color'].default_value = (0.30, 0.33, 0.36, 1)
    scene.world = world
    # camera 3/4 view
    cam_data = bpy.data.cameras.new('Cam')
    cam_data.lens = 50
    cam_data.clip_start = 1.0
    cam_data.clip_end = 1.0e6
    cam = bpy.data.objects.new('Cam', cam_data)
    scene.collection.objects.link(cam)
    dist = radius * 2.0
    cam.location = target + Vector((dist * 0.75, -dist * 0.95, dist * 0.35))
    track = cam.constraints.new('TRACK_TO')
    empty = bpy.data.objects.new('Target', None)
    empty.location = target
    scene.collection.objects.link(empty)
    track.target = empty
    track.track_axis = 'TRACK_NEGATIVE_Z'
    track.up_axis = 'UP_Y'
    scene.camera = cam
    # lights
    for loc, energy in [((3, -3, 4), 3.0), ((-3, 2, 2), 1.2)]:
        ld = bpy.data.lights.new('L', 'AREA')
        ld.energy = energy * 1000 * (radius / 500) ** 2
        ld.size = radius * 1.2
        lo = bpy.data.objects.new('L', ld)
        scene.collection.objects.link(lo)
        lo.location = target + Vector(loc) * radius
        lo.constraints.new('TRACK_TO').target = empty
    return scene


def render(path):
    bpy.context.scene.render.filepath = path
    bpy.ops.render.render(write_still=True)
    print('wrote', path, flush=True)


def main():
    files = sorted(glob.glob(os.path.join(STL_DIR, '*.stl')))
    if not files:
        sys.exit('no STL files yet')
    # 1) each module alone
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        clear_scene()
        objs = import_stl(f)
        mat_cover = make_mat('cover', (0.85, 0.85, 0.84), 0.0, 0.3)
        mat_struct = make_mat('struct', (0.09, 0.095, 0.10), 0.7, 0.3)
        for o in objs:
            o.data.materials.clear()
            o.data.materials.append(mat_cover if name in WHITE_COVER else mat_struct)
            bpy.ops.object.shade_smooth() if False else None
        centre, size = bbox_centre(objs)
        print('DEBUG', name, [round(x) for x in centre], round(size), flush=True)
        setup_scene(centre, size / 2)
        render(os.path.join(OUT_DIR, f'{name}.png'))
    # 2) exploded full robot: modules pushed outward from the robot centre
    clear_scene()
    groups = {}
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        groups[name] = import_stl(f)
    everything = [o for g in groups.values() for o in g]
    robot_c, robot_size = bbox_centre(everything)
    mat_cover = make_mat('cover', (0.85, 0.85, 0.84), 0.0, 0.3)
    mat_struct = make_mat('struct', (0.09, 0.095, 0.10), 0.7, 0.3)
    for name, objs in groups.items():
        c, _ = bbox_centre(objs)
        out = (c - robot_c)
        out.z = 0
        if out.length < 1:
            out = Vector((0, -1, 0))
        out = out.normalized() * robot_size * 0.35
        out.z = (c.z - robot_c.z) * 0.45
        for o in objs:
            o.location += out
            o.data.materials.clear()
            o.data.materials.append(mat_cover if name in WHITE_COVER else mat_struct)
    centre, size = bbox_centre(everything)
    setup_scene(centre, size / 2, res=(1400, 1100))
    render(os.path.join(OUT_DIR, '00_exploded_robot.png'))


if __name__ == '__main__':
    main()
