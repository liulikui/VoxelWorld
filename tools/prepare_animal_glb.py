r"""
Blender 5.x headless asset preparation script for VoxelWorld wildlife (.glb).

Usage:
  1) Convert any artist-made .blend / .fbx / .glb wolf or lion to VoxelWorld format:
     "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python tools/prepare_animal_glb.py -- --input path/to/lion.fbx --output assets/lion.glb --height 1.15

  2) Self-test mode (generates a verified rigged+animated test GLB for voxel_animation_test):
     "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python tools/prepare_animal_glb.py -- --self-test path/to/test_rig.glb
"""
import math
import os
import sys
import bpy
from mathutils import Vector


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opts = {"input": None, "output": "assets/wolf.glb", "height": 0.95, "yaw_deg": 0.0, "self_test": None}
    i = 0
    while i < len(argv):
        k = argv[i]
        if k == "--input" and i + 1 < len(argv):
            opts["input"] = argv[i + 1]; i += 2
        elif k == "--output" and i + 1 < len(argv):
            opts["output"] = argv[i + 1]; i += 2
        elif k == "--height" and i + 1 < len(argv):
            opts["height"] = float(argv[i + 1]); i += 2
        elif k == "--yaw-deg" and i + 1 < len(argv):
            opts["yaw_deg"] = float(argv[i + 1]); i += 2
        elif k == "--self-test" and i + 1 < len(argv):
            opts["self_test"] = argv[i + 1]; i += 2
        else:
            i += 1
    return opts


def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def run_self_test(out_path):
    clear_scene()
    # Create a simple 3-bone rigged mesh with an Idle/Walk keyframe animation to verify the GLB pipeline.
    arm_data = bpy.data.armatures.new("TestRig")
    arm_obj = bpy.data.objects.new("TestRig", arm_data)
    bpy.context.collection.objects.link(arm_obj)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="EDIT")
    b0 = arm_data.edit_bones.new("Pelvis"); b0.head = (0, 0, 0.5); b0.tail = (0, 0.4, 0.5)
    b1 = arm_data.edit_bones.new("Spine");  b1.head = (0, 0.4, 0.5); b1.tail = (0, 0.8, 0.6); b1.parent = b0
    b2 = arm_data.edit_bones.new("Head");   b2.head = (0, 0.8, 0.6); b2.tail = (0, 1.1, 0.7); b2.parent = b1
    bpy.ops.object.mode_set(mode="OBJECT")

    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.45, location=(0, 0.4, 0.5))
    mesh_obj = bpy.context.active_object
    mesh_obj.name = "TestBody"
    mesh_obj.parent = arm_obj
    mod = mesh_obj.modifiers.new("Armature", "ARMATURE")
    mod.object = arm_obj
    for name in ("Pelvis", "Spine", "Head"):
        mesh_obj.vertex_groups.new(name=name)
    for v in mesh_obj.data.vertices:
        y = v.co.y
        if y < 0.2:
            mesh_obj.vertex_groups["Pelvis"].add([v.index], 1.0, "REPLACE")
        elif y < 0.6:
            mesh_obj.vertex_groups["Spine"].add([v.index], 1.0, "REPLACE")
        else:
            mesh_obj.vertex_groups["Head"].add([v.index], 1.0, "REPLACE")

    # Add a 24-frame Walk action
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="POSE")
    action = bpy.data.actions.new("Walk")
    arm_obj.animation_data_create()
    arm_obj.animation_data.action = action
    pb = arm_obj.pose.bones["Spine"]
    pb.rotation_mode = "XYZ"
    for frame, ang in ((1, 0.0), (12, 0.35), (24, 0.0)):
        pb.rotation_euler = (ang, 0.0, 0.0)
        pb.keyframe_insert(data_path="rotation_euler", frame=frame)
    bpy.ops.object.mode_set(mode="OBJECT")

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=out_path,
        export_format="GLB",
        export_yup=True,
        export_animations=True,
        export_skins=True,
        export_apply=False,
    )
    print(f"Exported self-test rigged GLB to {out_path}")


def convert_asset(in_path, out_path, target_height, yaw_deg):
    ext = os.path.splitext(in_path)[1].lower()
    if ext == ".blend":
        bpy.ops.wm.open_mainfile(filepath=in_path)
    else:
        clear_scene()
        if ext in (".glb", ".gltf"):
            bpy.ops.import_scene.gltf(filepath=in_path)
        elif ext == ".fbx":
            bpy.ops.import_scene.fbx(filepath=in_path)
        else:
            raise RuntimeError(f"Unsupported input format: {ext}")

    # Compute world-space bounding box of all mesh objects to normalize height and ground paws at Z=0.
    meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    roots = [o for o in bpy.context.scene.objects if o.parent is None and o.type in ("ARMATURE", "MESH", "EMPTY")]
    if not meshes:
        raise RuntimeError("No meshes found in input asset")

    min_z, max_z = 1e9, -1e9
    for m in meshes:
        for corner in m.bound_box:
            wc = m.matrix_world @ Vector(corner)
            min_z = min(min_z, wc.z)
            max_z = max(max_z, wc.z)

    cur_h = max(1e-4, max_z - min_z)
    scale_factor = target_height / cur_h
    for r in roots:
        r.scale *= scale_factor
        r.location.z -= min_z * scale_factor
        if abs(yaw_deg) > 1e-4:
            r.rotation_euler.z += math.radians(yaw_deg)

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=out_path,
        export_format="GLB",
        export_yup=True,
        export_animations=True,
        export_skins=True,
        export_texcoords=True,
        export_normals=True,
        export_materials="EXPORT",
    )
    print(f"Prepared VoxelWorld wildlife GLB: {out_path} (scale={scale_factor:.4f}, height={target_height:.2f}m)")


def main():
    opts = parse_args()
    if opts["self_test"]:
        run_self_test(opts["self_test"])
    elif opts["input"]:
        convert_asset(opts["input"], opts["output"], opts["height"], opts["yaw_deg"])
    else:
        print("Specify --input <file> --output <out.glb> or --self-test <out.glb>")


if __name__ == "__main__":
    main()
