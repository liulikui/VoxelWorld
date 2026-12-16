r"""
Blender 5.3 conversion script for the SIGGRAPH 2018 AI4Animation Wolf.fbx + textures.
Applies Wolf_Body.jpg & Wolf_Eyes_1.jpg, normalizes orientation (+Y forward, +Z up,
paws grounded at Z=0, realistic wolf shoulder height ~0.78m), renders a preview,
and exports 3 game-ready LODs: assets/wolf_mann.glb, wolf_mann_lod1.glb, wolf_mann_lod2.glb.
"""
import math
import os
import sys
import bpy
from mathutils import Euler, Vector


def main():
    src_dir = r"C:\Users\liulk\.gemini\antigravity\brain\3420b05c-9370-4690-ba88-9e43e6b8641c\scratch\mann_assets"
    preview_path = r"C:\Users\liulk\.gemini\antigravity\brain\3420b05c-9370-4690-ba88-9e43e6b8641c\scratch\mann_wolf_preview.png"
    out_dir = r"f:\VoxelWorld\assets"
    os.makedirs(out_dir, exist_ok=True)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=os.path.join(src_dir, "Wolf.fbx"))

    arm = [o for o in bpy.context.scene.objects if o.type == "ARMATURE"][0]
    meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]

    # Remove alpha-card fur shell (Wolf_obj_fur) if alpha blending isn't used in opaque GBuffer,
    # keep solid body + eyes + claws + teeth!
    keep_meshes = []
    for m in meshes:
        if "fur" in m.name.lower():
            bpy.data.objects.remove(m, do_unlink=True)
        else:
            keep_meshes.append(m)

    # Wire real high-res Wolf_Body.jpg and Wolf_Eyes_1.jpg textures into Principled BSDF materials
    body_img = bpy.data.images.load(os.path.join(src_dir, "Wolf_Body.jpg"))
    body_img.pack()
    eye_img = bpy.data.images.load(os.path.join(src_dir, "Wolf_Eyes_1.jpg"))
    eye_img.pack()

    def make_tex_mat(name, img, rough):
        mat = bpy.data.materials.new(name)
        nt = mat.node_tree
        bsdf = nt.nodes.get("Principled BSDF")
        bsdf.inputs["Roughness"].default_value = rough
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = img
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
        return mat

    mat_body = make_tex_mat("WolfBodyMat", body_img, 0.80)
    mat_eye = make_tex_mat("WolfEyeMat", eye_img, 0.15)
    for m in keep_meshes:
        m.data.materials.clear()
        if m.name == "Wolf_obj_body.001":
            m.data.materials.append(mat_eye)
        else:
            m.data.materials.append(mat_body)
        for poly in m.data.polygons:
            poly.use_smooth = True

    # Inspect world-space bounds & orient Wolf so nose faces +Y, up is +Z, paws at Z=0, scale ~1.45x (realistic wild wolf ~0.78m shoulder height!)
    bpy.context.view_layer.update()
    # Check where Kopf (head) and Becken (pelvis) are in world space
    head_w = arm.matrix_world @ arm.data.bones["Kopf"].head_local
    pelv_w = arm.matrix_world @ arm.data.bones["Becken"].head_local
    fwd = head_w - pelv_w
    print("Initial world head:", tuple(round(x, 3) for x in head_w),
          "pelvis:", tuple(round(x, 3) for x in pelv_w),
          "fwd:", tuple(round(x, 3) for x in fwd))

    # Rotate armature around Z if nose currently points -Y instead of +Y
    if fwd.y < 0.0:
        arm.rotation_euler.z += math.pi
        bpy.context.view_layer.update()

    # Keep native Wolf.fbx scale (1.0) so MANN Xmean/Ymean bone positions match 1:1!
    # Ground paws cleanly at Z=0; WildlifeManager applies worldScale=1.55 on GPU for realistic timber wolf size.
    min_z = 1e9
    for m in keep_meshes:
        for c in m.bound_box:
            wc = m.matrix_world @ Vector(c)
            min_z = min(min_z, wc.z)
    arm.location.z -= min_z
    bpy.context.view_layer.update()
    print(f"Normalized Wolf at native MANN scale=1.0 (min_z shifted by {-min_z:.4f})")

    # Render quick Cycles studio preview
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.render.resolution_x = 960
    scene.render.resolution_y = 640
    scene.render.filepath = preview_path
    world = bpy.data.worlds.new("Studio")
    scene.world = world
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.78, 0.78, 0.76, 1.0)
        bg.inputs["Strength"].default_value = 0.9
    cam_data = bpy.data.cameras.new("Cam")
    cam_data.lens = 55
    cam = bpy.data.objects.new("Cam", cam_data)
    bpy.context.collection.objects.link(cam)
    cam.location = Vector((1.65, 1.15, 0.65))
    cam.rotation_euler = (Vector((0.0, 0.05, 0.42)) - cam.location).to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam
    sun_data = bpy.data.lights.new("Sun", type="SUN")
    sun_data.energy = 3.0
    sun = bpy.data.objects.new("Sun", sun_data)
    bpy.context.collection.objects.link(sun)
    sun.rotation_euler = Euler((math.radians(48), math.radians(15), math.radians(35)), "XYZ")
    bpy.ops.render.render(write_still=True)
    bpy.data.objects.remove(cam, do_unlink=True)
    bpy.data.objects.remove(sun, do_unlink=True)

    # Export 3 LODs:
    # LOD0: 1x Subsurf on Wolf_obj_body (~14k tris, crisp Wolf_Body.jpg vertex-baked detail!)
    # LOD1: Original clean artist mesh (~7.3k tris)
    # LOD2: Decimated 0.25x (~2.0k tris)
    lods = [
        (os.path.join(out_dir, "wolf_mann.glb"),      1, 1.0),
        (os.path.join(out_dir, "wolf_mann_lod1.glb"), 0, 1.0),
        (os.path.join(out_dir, "wolf_mann_lod2.glb"), 0, 0.25),
    ]
    for lod_path, subsurf_lvl, dec_ratio in lods:
        dups = []
        for m in keep_meshes:
            d = m.copy()
            d.data = m.data.copy()
            bpy.context.collection.objects.link(d)
            d.parent = arm
            if subsurf_lvl > 0 and m.name == "Wolf_obj_body":
                mod = d.modifiers.new("Subsurf", "SUBSURF")
                mod.levels = subsurf_lvl
                mod.render_levels = subsurf_lvl
                bpy.context.view_layer.objects.active = d
                bpy.ops.object.modifier_apply(modifier=mod.name)
            elif dec_ratio < 0.99 and m.name == "Wolf_obj_body":
                mod = d.modifiers.new("Decimate", "DECIMATE")
                mod.ratio = dec_ratio
                bpy.context.view_layer.objects.active = d
                bpy.ops.object.modifier_apply(modifier=mod.name)
            dups.append(d)

        bpy.ops.object.select_all(action="DESELECT")
        arm.select_set(True)
        for d in dups:
            d.select_set(True)
        bpy.ops.export_scene.gltf(
            filepath=lod_path,
            use_selection=True,
            export_format="GLB",
            export_yup=True,
            export_animations=False,
            export_skins=True,
            export_texcoords=True,
            export_normals=True,
            export_materials="EXPORT",
            export_image_format="JPEG",
        )
        tri_count = sum(len(d.data.polygons) for d in dups)
        print(f"Exported {os.path.basename(lod_path)} ({tri_count} polys)")
        for d in dups:
            md = d.data
            bpy.data.objects.remove(d, do_unlink=True)
            bpy.data.meshes.remove(md, do_unlink=True)


if __name__ == "__main__":
    main()
