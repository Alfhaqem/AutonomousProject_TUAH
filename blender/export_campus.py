import os

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'tuah_gazebo', 'models', 'umpsa_pekan', 'meshes')

VISUAL = {'ground': ['Ground'], 'roads': ['Roads', 'Markings'], 'buildings': ['Buildings', 'Placeholders', 'Fence', 'Gates', 'Landmarks', 'Dividers'], 'water': ['Water']}
COLLISION = {'ground': ['Ground'], 'buildings': ['Buildings', 'Placeholders', 'Fence', 'Gates', 'Landmarks', 'Dividers']}


def select(colls):
    bpy.ops.object.select_all(action='DESELECT')
    for c in colls:
        for ob in bpy.data.collections[c].all_objects:
            if ob.type == 'MESH':
                ob.select_set(True)


def export():
    os.makedirs(OUT, exist_ok=True)
    if bpy.context.view_layer.objects.active is None:
        bpy.context.view_layer.objects.active = bpy.data.collections['Ground'].objects[0]
    for name, colls in VISUAL.items():
        select(colls)
        bpy.ops.wm.obj_export(filepath=os.path.join(OUT, name + '.obj'), export_selected_objects=True,
                              forward_axis='Y', up_axis='Z', export_materials=True, export_uv=False,
                              export_normals=True, apply_modifiers=True)
    for name, colls in COLLISION.items():
        select(colls)
        bpy.ops.wm.stl_export(filepath=os.path.join(OUT, name + '.stl'), export_selected_objects=True,
                              forward_axis='Y', up_axis='Z', apply_modifiers=True)
    print('exported to', os.path.normpath(OUT))


if __name__ == '__main__':
    export()
