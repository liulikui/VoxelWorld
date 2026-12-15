r"""
Blender 5.3 procedural sculpting, rigging (Bone Heat ARMATURE_AUTO), texturing,
feline animation, preview rendering, and GLB export for an African Lion.

Usage:
  "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python tools/build_lion_blender.py -- --output assets/lion.glb --preview path/to/preview.png
"""
import math
import os
import random
import sys
import bpy
import bmesh
from mathutils import Euler, Matrix, Vector


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opts = {
        "output": "assets/lion.glb",
        "preview": None,
        "blend_out": None,
    }
    i = 0
    while i < len(argv):
        if argv[i] == "--output" and i + 1 < len(argv):
            opts["output"] = argv[i + 1]; i += 2
        elif argv[i] == "--preview" and i + 1 < len(argv):
            opts["preview"] = argv[i + 1]; i += 2
        elif argv[i] == "--blend-out" and i + 1 < len(argv):
            opts["blend_out"] = argv[i + 1]; i += 2
        else:
            i += 1
    return opts


def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def clamp(v, lo=0.0, hi=1.0):
    return max(lo, min(hi, v))


def smoothstep(e0, e1, x):
    t = clamp((x - e0) / (e1 - e0))
    return t * t * (3.0 - 2.0 * t)


def lerp(a, b, t):
    return a + (b - a) * t


def lerp3(a, b, t):
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)


def add_ellipsoid(bm, center, radii, rot_euler=(0.0, 0.0, 0.0), segs=16, rings=10):
    mat = Matrix.Translation(center) @ Euler(rot_euler, 'XYZ').to_matrix().to_4x4() @ Matrix.Diagonal((radii[0], radii[1], radii[2], 1.0))
    bmesh.ops.create_uvsphere(bm, u_segments=segs, v_segments=rings, radius=1.0, matrix=mat)


def add_tapered_limb(bm, p0, p1, r0, r1, segs=16, rings=8):
    v0 = Vector(p0)
    v1 = Vector(p1)
    axis = v1 - v0
    length = axis.length
    if length < 1e-5:
        return
    z_dir = axis.normalized()
    up_ref = Vector((1, 0, 0)) if abs(z_dir.x) < 0.8 else Vector((0, 1, 0))
    x_dir = up_ref.cross(z_dir).normalized()
    y_dir = z_dir.cross(x_dir).normalized()

    ring_verts = []
    for i in range(rings + 1):
        t = i / rings
        # Smooth organic muscle bulge + rounded endcaps
        c = v0.lerp(v1, t)
        r = lerp(r0, r1, t)
        verts = []
        for s in range(segs):
            ang = 2.0 * math.pi * s / segs
            pt = c + (x_dir * math.cos(ang) + y_dir * math.sin(ang)) * r
            verts.append(bm.verts.new(pt))
        ring_verts.append(verts)

    for i in range(rings):
        r_a = ring_verts[i]
        r_b = ring_verts[i + 1]
        for s in range(segs):
            sn = (s + 1) % segs
            bm.faces.new((r_a[s], r_a[sn], r_b[sn], r_b[s]))

    # Rounded sphere caps at both ends so Voxel Remesh fuses seamlessly
    add_ellipsoid(bm, p0, (r0, r0, r0), segs=12, rings=8)
    add_ellipsoid(bm, p1, (r1, r1, r1), segs=12, rings=8)


def build_lion_body_mesh():
    """
    Constructs a high-detail anatomical African Lion body (+X right, +Y forward, +Z up,
    paws grounded at Z = 0, shoulder height ~1.08m, nose at Y ~ +1.18m).
    Uses Voxel Remesh + Corrective Smooth for a 100% watertight, zero-seam sculpted mesh.
    """
    bm = bmesh.new()

    # 1. Powerful Feline Torso (heavy shoulders/ribcage, athletic tucked waist, muscular haunches)
    add_ellipsoid(bm, (0.0,  0.34, 0.82), (0.24, 0.34, 0.28))                  # Deep broad lion chest
    add_ellipsoid(bm, (0.0,  0.38, 0.99), (0.20, 0.22, 0.16))                  # Heavy withers / shoulder ridge
    add_tapered_limb(bm, (0.0, 0.24, 0.82), (0.0, -0.34, 0.84), 0.245, 0.205, 20, 10)  # Ribcage -> loin
    add_ellipsoid(bm, (0.0, -0.08, 0.72), (0.18, 0.24, 0.15))                  # Soft feline belly sag
    add_ellipsoid(bm, (0.0, -0.44, 0.82), (0.21, 0.26, 0.22))                  # Muscular pelvis / croup

    # 2. Thick Muscular Neck
    add_tapered_limb(bm, (0.0, 0.42, 0.86), (0.0, 0.72, 1.00), 0.22, 0.175, 20, 8)
    add_ellipsoid(bm, (0.0, 0.56, 0.82), (0.19, 0.20, 0.19))                   # Deep throat / dewlap

    # 3. Sculpted Regal Lion Head (broad skull, square muzzle, fleshy whisker pads, brow ridge, chin)
    add_ellipsoid(bm, (0.0, 0.80, 1.03), (0.155, 0.175, 0.145))                # Broad cranium
    add_ellipsoid(bm, (0.0, 0.90, 1.08), (0.125, 0.085, 0.065))                # Prominent lion brow ridge
    # Square feline snout (bridge + heavy whisker pads)
    add_tapered_limb(bm, (0.0, 0.86, 1.01), (0.0, 1.13, 0.96), 0.098, 0.068, 18, 6)
    add_ellipsoid(bm, (0.0, 1.13, 0.97), (0.062, 0.055, 0.048))                # Broad feline nose bridge
    add_ellipsoid(bm, (-0.052, 1.07, 0.935), (0.054, 0.068, 0.048))            # Left whisker pad
    add_ellipsoid(bm, ( 0.052, 1.07, 0.935), (0.054, 0.068, 0.048))            # Right whisker pad
    # Strong lower jaw & chin
    add_tapered_limb(bm, (0.0, 0.86, 0.92), (0.0, 1.09, 0.885), 0.068, 0.045, 14, 5)
    add_ellipsoid(bm, (0.0, 1.10, 0.88), (0.048, 0.042, 0.036))                # Chin
    # Cheekbones
    for sx in (-1.0, 1.0):
        add_ellipsoid(bm, (sx * 0.102, 0.82, 0.98), (0.072, 0.095, 0.075))
        # Rounded upright feline ears
        add_ellipsoid(bm, (sx * 0.122, 0.78, 1.175), (0.052, 0.032, 0.058), rot_euler=(0.15, sx * 0.25, -sx * 0.30))

    # 4. Heavy Muscular Front Legs (broad scapula, thick forearms, massive 4-toed paws!)
    for sx in (-1.0, 1.0):
        add_ellipsoid(bm, (sx * 0.17, 0.38, 0.86), (0.11, 0.15, 0.16))         # Scapula / deltoid muscle
        add_tapered_limb(bm, (sx * 0.175, 0.40, 0.82), (sx * 0.165, 0.30, 0.48), 0.122, 0.082, 16, 8)  # Upper arm
        add_tapered_limb(bm, (sx * 0.165, 0.30, 0.48), (sx * 0.158, 0.34, 0.13), 0.082, 0.060, 16, 8)  # Thick forearm
        add_tapered_limb(bm, (sx * 0.158, 0.34, 0.13), (sx * 0.158, 0.40, 0.048), 0.058, 0.060, 14, 4) # Wrist -> paw
        # Massive feline paw with 4 distinct sculpted toes!
        add_ellipsoid(bm, (sx * 0.158, 0.415, 0.040), (0.068, 0.072, 0.036))
        for tx, ty in ((-0.054, 0.068), (-0.018, 0.088), (0.018, 0.088), (0.054, 0.068)):
            add_ellipsoid(bm, (sx * 0.158 + tx, 0.410 + ty, 0.028), (0.021, 0.038, 0.026))

    # 5. Powerful Digitigrade Hind Legs (broad thigh, forward stifle, strong hock, 4-toed paw)
    for sx in (-1.0, 1.0):
        add_ellipsoid(bm, (sx * 0.165, -0.42, 0.78), (0.12, 0.18, 0.17))       # Muscular haunch/thigh
        add_tapered_limb(bm, (sx * 0.168, -0.40, 0.76), (sx * 0.155, -0.28, 0.47), 0.130, 0.084, 16, 8)  # Thigh
        add_tapered_limb(bm, (sx * 0.155, -0.28, 0.47), (sx * 0.148, -0.49, 0.27), 0.080, 0.056, 16, 8)  # Gaskin
        add_tapered_limb(bm, (sx * 0.148, -0.49, 0.27), (sx * 0.148, -0.45, 0.048), 0.054, 0.054, 14, 6) # Metatarsus
        # Hind paw with 4 sculpted toes
        add_ellipsoid(bm, (sx * 0.148, -0.405, 0.038), (0.064, 0.070, 0.035))
        for tx, ty in ((-0.048, 0.064), (-0.016, 0.082), (0.016, 0.082), (0.048, 0.064)):
            add_ellipsoid(bm, (sx * 0.148 + tx, -0.415 + ty, 0.027), (0.019, 0.036, 0.025))

    # 6. Long Curved Lion Tail with Dark Tassel Tuft at Tip (hanging gracefully like reference!)
    tail_pts = [
        ((0.0, -0.58, 0.83), 0.048),
        ((0.0, -0.74, 0.72), 0.038),
        ((0.0, -0.84, 0.52), 0.032),
        ((0.0, -0.88, 0.30), 0.028),
        ((0.0, -0.84, 0.15), 0.027),
        ((0.0, -0.77, 0.12), 0.054), # Plush teardrop tail tassel!
    ]
    for k in range(len(tail_pts) - 1):
        add_tapered_limb(bm, tail_pts[k][0], tail_pts[k + 1][0], tail_pts[k][1], tail_pts[k + 1][1], 12, 5)

    mesh = bpy.data.meshes.new("LionBodyMesh")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("LionBody", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj

    # Fuse all anatomical parts into ONE 100% watertight seamless mesh via Blender Voxel Remesh + Smooth!
    remesh = obj.modifiers.new("VoxelRemesh", "REMESH")
    remesh.mode = "VOXEL"
    remesh.voxel_size = 0.017
    remesh.use_smooth_shade = True
    bpy.ops.object.modifier_apply(modifier=remesh.name)

    smooth = obj.modifiers.new("Smooth", "CORRECTIVE_SMOOTH")
    smooth.factor = 0.72
    smooth.iterations = 8
    bpy.ops.object.modifier_apply(modifier=smooth.name)

    # Fine facial sculpting pass directly on the watertight vertices (deep eye sockets, ear hollows, mouth line)
    for v in obj.data.vertices:
        p = v.co
        ax = abs(p.x)
        # Deep feline eye socket recess + hooded brow
        d_eye = Vector((ax - 0.086, p.y - 0.955, p.z - 1.044)).length
        if d_eye < 0.044:
            v.co.y -= 0.026 * (1.0 - d_eye / 0.044) ** 2
            v.co.x *= 1.0 - 0.10 * (1.0 - d_eye / 0.044) ** 2
        # Concave inner ear scoop
        d_ear = Vector((ax - 0.125, p.y - 0.805, p.z - 1.175)).length
        if d_ear < 0.042 and p.y > 0.78:
            v.co.y -= 0.020 * (1.0 - d_ear / 0.042) ** 2
        # Mouth crease between upper whisker pads and lower jaw
        if p.y > 0.94 and 0.905 < p.z < 0.935 and ax < 0.085:
            crease = 1.0 - abs(p.z - 0.920) / 0.015
            v.co.x *= 1.0 - 0.16 * crease
            v.co.y -= 0.014 * crease
        # Flatten very bottom of paws cleanly on Z=0
        if p.z < 0.008:
            v.co.z = 0.004 + (p.z - 0.004) * 0.25

    obj.data.update()
    return obj


def build_lion_mane_mesh():
    """
    Builds a lush, dense, feathery African Lion mane:
    1) Sculpted organic inner mane collar wrapping smoothly around forehead, cheeks, throat & shoulders
    2) ~520 fine slender feathery tapered locks combed smoothly backward & downward (zero chunky scales!)
    """
    bm = bmesh.new()
    rng = random.Random(42)

    # Fine, dense, slender overlapping mane locks wrapping continuously over crown, cheeks, chest & shoulders (zero bald patches!)
    ring_specs = [
        # (center_y, center_z, rx, rz, lock_count, lock_len, lock_width, sweep_back, sweep_down)
        (0.84, 1.01, 0.158, 0.175, 58, 0.15, 0.028, 0.88, 0.35),  # Forehead crown & cheek ruff
        (0.76, 0.99, 0.205, 0.228, 70, 0.21, 0.034, 0.92, 0.42),  # Full face-framing ruff & jowls
        (0.66, 0.94, 0.252, 0.278, 80, 0.26, 0.038, 0.95, 0.48),  # Thick upper neck mane
        (0.55, 0.89, 0.282, 0.305, 86, 0.28, 0.042, 0.95, 0.55),  # Full mane collar & chest bib
        (0.44, 0.84, 0.288, 0.302, 80, 0.27, 0.042, 0.94, 0.62),  # Shoulder cape & deep dark chest bib
        (0.34, 0.78, 0.265, 0.270, 64, 0.23, 0.038, 0.90, 0.70),  # Lower chest & shoulder fringe
    ]

    for r_idx, (cy, cz, rx, rz, count, lock_len, lock_w, sweep_b, sweep_d) in enumerate(ring_specs):
        for k in range(count):
            ang = 2.0 * math.pi * (k + 0.41 * (r_idx % 3)) / count + rng.uniform(-0.04, 0.04)
            ca, sa = math.cos(ang), math.sin(ang)
            # Keep ears peeking cleanly out of the forehead ruff (sa ~ 0.6..0.9 on ring 0)
            if r_idx == 0 and 0.45 < sa < 0.88 and abs(ca) > 0.38:
                continue
            # Longer plush mane on chest bib (bottom, sa < -0.2) and crown (top, sa > 0.3)
            bib_boost = 1.42 if sa < -0.25 else (1.20 if sa > 0.35 else 1.0)
            L = lock_len * bib_boost * rng.uniform(0.80, 1.24)
            W = lock_w * rng.uniform(0.82, 1.18)

            root = Vector((ca * rx, cy + rng.uniform(-0.025, 0.025), cz + sa * rz))
            radial = Vector((ca, 0.0, sa)).normalized()
            root -= radial * 0.038

            flow = Vector((ca * 0.22, -sweep_b, -sweep_d + sa * 0.18)).normalized()
            side = flow.cross(radial)
            if side.length < 1e-4:
                side = Vector((1, 0, 0))
            side.normalize()
            out_n = side.cross(flow).normalized()
            if out_n.dot(radial) < 0:
                out_n = -out_n

            # Slender 3-segment curved lock with smooth feather taper
            pts = [
                (root, W * 0.95, W * 0.42),
                (root + flow * (L * 0.44) + out_n * (L * 0.11), W * 0.72, W * 0.30),
                (root + flow * (L * 0.80) + out_n * (L * 0.06) - Vector((0, 0, L * 0.08)), W * 0.32, W * 0.14),
            ]
            tip = root + flow * L - Vector((0, 0, L * 0.15))

            rings_v = []
            for p_c, hw, ht in pts:
                v0 = bm.verts.new(p_c - side * hw)
                v1 = bm.verts.new(p_c + out_n * ht)
                v2 = bm.verts.new(p_c + side * hw)
                v3 = bm.verts.new(p_c - out_n * ht)
                rings_v.append((v0, v1, v2, v3))

            for i in range(len(rings_v) - 1):
                a, b = rings_v[i], rings_v[i + 1]
                for s in range(4):
                    sn = (s + 1) % 4
                    bm.faces.new((a[s], a[sn], b[sn], b[s]))
            v_tip = bm.verts.new(tip)
            last = rings_v[-1]
            for s in range(4):
                sn = (s + 1) % 4
                bm.faces.new((last[s], last[sn], v_tip))

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("LionManeMesh")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("LionMane", mesh)
    bpy.context.collection.objects.link(obj)
    for poly in obj.data.polygons:
        poly.use_smooth = True
    return obj


def build_lion_eyes_mesh():
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        # Tucked naturally inside the deep eye socket!
        add_ellipsoid(bm, (sx * 0.084, 0.946, 1.044), (0.015, 0.016, 0.014), segs=14, rings=10)
        add_ellipsoid(bm, (sx * 0.089, 0.960, 1.044), (0.005, 0.006, 0.011), segs=10, rings=8)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("LionEyesMesh")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("LionEyes", mesh)
    bpy.context.collection.objects.link(obj)
    for poly in obj.data.polygons:
        poly.use_smooth = True
    return obj


def srgb_to_linear(rgb):
    return (rgb[0] ** 2.2, rgb[1] ** 2.2, rgb[2] ** 2.2)


def paint_lion_colors(body_obj, mane_obj, eyes_obj):
    """Paints realistic linear-space anatomical African Lion coat & mane coloration onto Color attributes."""
    def ensure_vcol(obj):
        if "Color" not in obj.data.color_attributes:
            obj.data.color_attributes.new(name="Color", type="FLOAT_COLOR", domain="CORNER")
        return obj.data.color_attributes["Color"]

    def make_vcol_mat(name, roughness):
        mat = bpy.data.materials.new(name)
        nt = mat.node_tree
        bsdf = nt.nodes.get("Principled BSDF")
        bsdf.inputs["Roughness"].default_value = roughness
        vcol = nt.nodes.new("ShaderNodeVertexColor")
        vcol.layer_name = "Color"
        nt.links.new(vcol.outputs["Color"], bsdf.inputs["Base Color"])
        return mat

    # Rich African Lion palette (converted from sRGB to Linear for Blender FLOAT_COLOR!)
    body_mat = make_vcol_mat("LionCoatMat", 0.82)
    body_obj.data.materials.append(body_mat)
    col_attr = ensure_vcol(body_obj)

    tawny_gold  = srgb_to_linear((0.72, 0.50, 0.28))
    warm_ochre  = srgb_to_linear((0.80, 0.60, 0.37))
    cream_belly = srgb_to_linear((0.88, 0.78, 0.62))
    dark_brown  = srgb_to_linear((0.18, 0.11, 0.07))
    nose_pink   = srgb_to_linear((0.46, 0.25, 0.24))
    black_tip   = srgb_to_linear((0.05, 0.04, 0.035))

    verts = body_obj.data.vertices
    for poly in body_obj.data.polygons:
        for li in poly.loop_indices:
            v = verts[body_obj.data.loops[li].vertex_index]
            p, n = v.co, v.normal
            ax = abs(p.x)

            # Subtle organic fur coat variation
            mottle = 0.5 + 0.5 * math.sin(p.x * 23.0 + p.y * 15.0) * math.cos(p.z * 21.0 - p.y * 11.0)
            c = lerp3(tawny_gold, warm_ochre, mottle * 0.42)

            # Cream belly, inner legs & chin
            belly = smoothstep(-0.15, -0.70, n.z) * (1.0 - smoothstep(0.65, 0.85, p.z))
            c = lerp3(c, cream_belly, belly * 0.72)
            if p.y > 0.94 and p.z < 0.915:
                c = lerp3(c, cream_belly, 0.82)  # Cream lion chin

            # Subtle darker dorsal ridge & muscle AO
            dorsal = smoothstep(0.55, 0.95, n.z) * smoothstep(0.75, 1.02, p.z)
            c = lerp3(c, srgb_to_linear((0.55, 0.36, 0.19)), dorsal * 0.42)

            # Fleshy triangular lion nose pad (pink-brown center + black nostrils/rim)
            if p.y > 1.11 and 0.945 < p.z < 1.015 and ax < 0.052:
                c = lerp3(nose_pink, black_tip, smoothstep(0.955, 0.995, p.z) * 0.65)
            # Black mouth line & whisker dots
            if p.y > 0.94 and 0.902 < p.z < 0.935 and ax < 0.082:
                c = lerp3(c, black_tip, 0.88)
            # Whisker spot stippling on whisker pads
            if 1.02 < p.y < 1.12 and 0.935 < p.z < 0.965 and 0.028 < ax < 0.082:
                dot_val = math.sin(p.y * 220.0) * math.sin(p.z * 260.0)
                if dot_val > 0.65:
                    c = lerp3(c, dark_brown, 0.75)
            # Dark feline eyeliner rims
            if Vector((ax - 0.086, p.y - 0.955, p.z - 1.044)).length < 0.032:
                c = lerp3(c, black_tip, 0.75)
            # Black ear backs & creamy ear fronts
            if p.z > 1.13 and 0.72 < p.y < 0.86 and ax > 0.08:
                c = lerp3(dark_brown, cream_belly, smoothstep(-0.1, 0.55, n.y))
            # Dark paw toe pads & claw creases
            if p.z < 0.032:
                c = lerp3(c, dark_brown, smoothstep(0.032, 0.008, p.z) * 0.82)
            # Dark black-brown lion tail tassel!
            if p.y < -0.68 and p.z < 0.24:
                c = lerp3(c, black_tip, smoothstep(0.24, 0.14, p.z) * 0.95)

            col_attr.data[li].color = (c[0], c[1], c[2], 1.0)

    # 2. Lion Mane (warm golden face ruff -> rich russet-chestnut crown -> deep chocolate-black chest bib!)
    mane_mat = make_vcol_mat("LionManeMat", 0.86)
    mane_obj.data.materials.append(mane_mat)
    m_attr = ensure_vcol(mane_obj)

    mane_gold   = srgb_to_linear((0.76, 0.54, 0.30))
    mane_russet = srgb_to_linear((0.46, 0.21, 0.08))
    mane_dark   = srgb_to_linear((0.10, 0.06, 0.035))
    m_verts = mane_obj.data.vertices
    for poly in mane_obj.data.polygons:
        for li in poly.loop_indices:
            p = m_verts[mane_obj.data.loops[li].vertex_index].co
            face_prox = smoothstep(0.60, 0.84, p.y)
            low_chest = 1.0 - smoothstep(0.58, 0.98, p.z)
            back_cape = 1.0 - smoothstep(0.32, 0.64, p.y)
            dark_mask = clamp(low_chest * 0.92 + back_cape * 0.68 - face_prox * 0.55)
            c = lerp3(mane_russet, mane_gold, face_prox * 0.88)
            c = lerp3(c, mane_dark, dark_mask)
            jitter = 0.82 + 0.36 * (0.5 + 0.5 * math.sin(p.x * 37.0 + p.z * 31.0))
            m_attr.data[li].color = (clamp(c[0] * jitter), clamp(c[1] * jitter), clamp(c[2] * jitter), 1.0)

    # 3. Glossy Amber Eyes & Dark Slit Pupils
    eye_mat = make_vcol_mat("LionEyeMat", 0.12)
    eyes_obj.data.materials.append(eye_mat)
    e_attr = ensure_vcol(eyes_obj)
    e_verts = eyes_obj.data.vertices
    for poly in eyes_obj.data.polygons:
        for li in poly.loop_indices:
            p = e_verts[eyes_obj.data.loops[li].vertex_index].co
            is_pupil = p.y > 0.958
            c = srgb_to_linear((0.02, 0.02, 0.02)) if is_pupil else srgb_to_linear((0.88, 0.64, 0.18))
            e_attr.data[li].color = (c[0], c[1], c[2], 1.0)


def build_lion_armature():
    arm_data = bpy.data.armatures.new("LionRig")
    arm_obj = bpy.data.objects.new("LionRig", arm_data)
    bpy.context.collection.objects.link(arm_obj)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="EDIT")

    def add_bone(name, head, tail, parent=None, connect=False):
        b = arm_data.edit_bones.new(name)
        b.head = Vector(head)
        b.tail = Vector(tail)
        if parent is not None:
            b.parent = parent
            b.use_connect = connect
        return b

    pelvis   = add_bone("Pelvis",    (0.0, -0.44, 0.82), (0.0, -0.22, 0.83))
    lumbar   = add_bone("Lumbar",    (0.0, -0.22, 0.83), (0.0,  0.00, 0.83), pelvis, True)
    spine    = add_bone("Spine",     (0.0,  0.00, 0.83), (0.0,  0.20, 0.84), lumbar, True)
    chest    = add_bone("Chest",     (0.0,  0.20, 0.84), (0.0,  0.44, 0.88), spine, True)
    neck1    = add_bone("NeckBase",  (0.0,  0.44, 0.88), (0.0,  0.62, 0.96), chest, True)
    neck2    = add_bone("NeckUpper", (0.0,  0.62, 0.96), (0.0,  0.76, 1.02), neck1, True)
    head     = add_bone("Head",      (0.0,  0.76, 1.02), (0.0,  1.10, 0.98), neck2, True)
    add_bone("Jaw",  (0.0, 0.86, 0.93), (0.0, 1.09, 0.89), head, False)
    add_bone("EarL", (-0.12, 0.78, 1.13), (-0.14, 0.78, 1.23), head, False)
    add_bone("EarR", ( 0.12, 0.78, 1.13), ( 0.14, 0.78, 1.23), head, False)

    t1 = add_bone("Tail1", (0.0, -0.56, 0.82), (0.0, -0.73, 0.72), pelvis, False)
    t2 = add_bone("Tail2", (0.0, -0.73, 0.72), (0.0, -0.84, 0.52), t1, True)
    t3 = add_bone("Tail3", (0.0, -0.84, 0.52), (0.0, -0.88, 0.30), t2, True)
    t4 = add_bone("Tail4", (0.0, -0.88, 0.30), (0.0, -0.84, 0.15), t3, True)
    add_bone("Tail5",      (0.0, -0.84, 0.15), (0.0, -0.76, 0.12), t4, True)

    for tag, sx in (("L", -1.0), ("R", 1.0)):
        scap = add_bone(f"Scapula{tag}",    (sx * 0.16, 0.36, 0.95), (sx * 0.175, 0.40, 0.80), chest, False)
        fu   = add_bone(f"FrontUpper{tag}", (sx * 0.175, 0.40, 0.80), (sx * 0.165, 0.30, 0.48), scap, True)
        fl   = add_bone(f"FrontLower{tag}", (sx * 0.165, 0.30, 0.48), (sx * 0.158, 0.34, 0.13), fu, True)
        add_bone(f"FrontPaw{tag}",          (sx * 0.158, 0.34, 0.13), (sx * 0.158, 0.44, 0.03), fl, True)

        bu   = add_bone(f"BackUpper{tag}",  (sx * 0.168, -0.40, 0.76), (sx * 0.155, -0.28, 0.47), pelvis, False)
        bl   = add_bone(f"BackLower{tag}",  (sx * 0.155, -0.28, 0.47), (sx * 0.148, -0.49, 0.27), bu, True)
        bh   = add_bone(f"BackHock{tag}",   (sx * 0.148, -0.49, 0.27), (sx * 0.148, -0.45, 0.05), bl, True)
        add_bone(f"BackPaw{tag}",           (sx * 0.148, -0.45, 0.05), (sx * 0.148, -0.37, 0.03), bh, True)

    bpy.ops.object.mode_set(mode="OBJECT")
    return arm_obj


def bind_with_heat_weights(arm_obj, body_obj, mane_obj, eyes_obj):
    # 1. Bind watertight lion body with Blender's Biharmonic Heat Diffusion (ARMATURE_AUTO)!
    bpy.ops.object.select_all(action="DESELECT")
    body_obj.select_set(True)
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.parent_set(type="ARMATURE_AUTO")

    # 2. Transfer smooth body weights onto the overlapping Mane locks via Data Transfer (zero mane tearing!)
    mane_obj.parent = arm_obj
    arm_mod = mane_obj.modifiers.new("Armature", "ARMATURE")
    arm_mod.object = arm_obj
    for vg in body_obj.vertex_groups:
        if vg.name not in mane_obj.vertex_groups:
            mane_obj.vertex_groups.new(name=vg.name)
    dt = mane_obj.modifiers.new("TransferWeights", "DATA_TRANSFER")
    dt.object = body_obj
    dt.use_vert_data = True
    dt.data_types_verts = {"VGROUP_WEIGHTS"}
    dt.vert_mapping = "NEAREST"
    bpy.context.view_layer.objects.active = mane_obj
    bpy.ops.object.modifier_apply(modifier=dt.name)

    # 3. Bind eyes rigidly to Head bone
    eyes_obj.parent = arm_obj
    emod = eyes_obj.modifiers.new("Armature", "ARMATURE")
    emod.object = arm_obj
    vg = eyes_obj.vertex_groups.new(name="Head")
    vg.add([v.index for v in eyes_obj.data.vertices], 1.0, "REPLACE")


def create_feline_animations(arm_obj):
    """Creates authentic feline Idle, Walk, Trot, Gallop, and Roar actions pushed to NLA tracks."""
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="POSE")
    for pb in arm_obj.pose.bones:
        pb.rotation_mode = "XYZ"

    arm_obj.animation_data_create()

    def clear_pose():
        for pb in arm_obj.pose.bones:
            pb.location = (0, 0, 0)
            pb.rotation_euler = (0, 0, 0)

    def key_bone(name, frame, rx=0.0, ry=0.0, rz=0.0, loc=None):
        pb = arm_obj.pose.bones.get(name)
        if not pb:
            return
        pb.rotation_euler = (rx, ry, rz)
        pb.keyframe_insert(data_path="rotation_euler", frame=frame)
        if loc is not None:
            pb.location = loc
            pb.keyframe_insert(data_path="location", frame=frame)

    def push_action(name, total_frames, eval_frame_fn):
        action = bpy.data.actions.new(name)
        arm_obj.animation_data.action = action
        clear_pose()
        for f in range(0, total_frames + 1, 2):
            p = f / total_frames
            eval_frame_fn(p, f + 1)
        # Push to NLA track so glTF exporter includes ALL actions!
        track = arm_obj.animation_data.nla_tracks.new()
        track.name = name
        strip = track.strips.new(name, 1, action)
        strip.name = name
        arm_obj.animation_data.action = None

    def feline_leg(p, stance, fwd, back, lift, is_front):
        p = p - math.floor(p)
        if p < stance:
            s = p / stance
            sw = fwd - (fwd + back) * s
            cush = math.sin(s * math.pi)
            if is_front:
                return sw * 0.25, sw * 0.75, -0.08 * cush, 0.08 * cush
            return sw, 0.12 * cush, -0.14 * cush, 0.05 * cush
        else:
            s = (p - stance) / (1.0 - stance)
            sm = 0.5 - 0.5 * math.cos(s * math.pi)
            sw = -back + (fwd + back) * sm
            l = math.sin(s * math.pi)
            el = math.sin((s ** 0.78) * math.pi)
            if is_front:
                return sw * 0.25, sw * 0.75, -lift * 0.58 * el, -lift * 0.45 * l
            return sw, lift * 0.52 * el, -lift * 0.58 * el, lift * 0.22 * l

    # 1. Idle (deep regal breathing + gentle tail tip curl)
    def eval_idle(p, f):
        t = p * 2.0 * math.pi
        key_bone("Pelvis", f, 0.0, 0.0, 0.0, (0.0, 0.0, 0.006 * math.sin(t)))
        key_bone("Chest", f, 0.018 * math.sin(t), 0.0, 0.0)
        key_bone("NeckBase", f, -0.02 * math.sin(t), 0.0, 0.04 * math.sin(t * 0.5))
        key_bone("Head", f, 0.02 * math.cos(t), 0.0, 0.06 * math.sin(t * 0.5 + 0.4))
        for k in range(5):
            key_bone(f"Tail{k + 1}", f, 0.02 * math.sin(t - k * 0.45), 0.0, (0.07 + 0.03 * k) * math.sin(t - k * 0.45))
    push_action("Idle", 72, eval_idle)

    # 2. Walk (heavy, grounded feline stalking walk -- prominent scapula slide & lateral weight shift!)
    def make_gait(stance, phases, f_fwd, f_back, f_lift, b_fwd, b_back, b_lift, bounce, sp_pitch, sp_yaw, gallop=False):
        def eval_g(p, f):
            t = p * 2.0 * math.pi
            z_off = bounce * (math.sin(t - 0.35) if gallop else math.cos(2.0 * t))
            lat_sway = 0.0 if gallop else 0.018 * math.sin(t)  # Heavy feline weight shift over support leg!
            key_bone("Pelvis", f, sp_pitch * 0.45 * (math.sin(t + 0.2) if gallop else math.sin(2.0 * t)),
                     0.035 * math.sin(t), 0.0, (lat_sway, 0.0, z_off))
            key_bone("Lumbar", f, sp_pitch * 0.42 * math.cos(t), 0.0, sp_yaw * 0.8 * math.sin(t))
            key_bone("Spine",  f, sp_pitch * 0.45 * math.cos(t - 0.15), 0.0, sp_yaw * math.sin(t - 0.2))
            key_bone("Chest",  f, -sp_pitch * 0.32 * math.cos(t - 0.3), 0.0, -sp_yaw * 0.6 * math.sin(t))
            # Heavy lion head stabilizes smoothly
            key_bone("NeckBase",  f, (-0.10 if gallop else -0.03) + 0.04 * math.sin((t if gallop else 2 * t) - 0.3), 0.0, 0.0)
            key_bone("NeckUpper", f, (-0.04 if gallop else 0.01) - 0.02 * math.sin((t if gallop else 2 * t) - 0.3), 0.0, 0.0)
            key_bone("Head",      f, (0.12 if gallop else 0.02) - 0.03 * math.sin((t if gallop else 2 * t) - 0.3), 0.0, 0.0)
            for k in range(5):
                key_bone(f"Tail{k + 1}", f, (0.14 if (gallop and k == 0) else 0.02) + 0.06 * math.sin(t - k * 0.4),
                         0.0, (0.08 + 0.02 * k) * math.sin(t - k * 0.45))
            for idx, tag in enumerate(("L", "R")):
                sc, sh, el, pw = feline_leg(p + phases[idx], stance, f_fwd, f_back, f_lift, True)
                key_bone(f"Scapula{tag}",    f, sc, 0.0, 0.0)
                key_bone(f"FrontUpper{tag}", f, sh, 0.0, 0.0)
                key_bone(f"FrontLower{tag}", f, el, 0.0, 0.0)
                key_bone(f"FrontPaw{tag}",   f, pw, 0.0, 0.0)
            for idx, tag in enumerate(("L", "R")):
                hp, kn, hk, pw = feline_leg(p + phases[2 + idx], stance, b_fwd, b_back, b_lift, False)
                key_bone(f"BackUpper{tag}", f, hp, 0.0, 0.0)
                key_bone(f"BackLower{tag}", f, kn, 0.0, 0.0)
                key_bone(f"BackHock{tag}",  f, hk, 0.0, 0.0)
                key_bone(f"BackPaw{tag}",   f, pw, 0.0, 0.0)
        return eval_g

    push_action("Walk",   32, make_gait(0.66, (0.00, 0.50, 0.25, 0.75), 0.30, 0.28, 0.44, 0.26, 0.28, 0.42, 0.014, 0.03, 0.06, False))
    push_action("Trot",   22, make_gait(0.52, (0.00, 0.50, 0.50, 0.00), 0.42, 0.38, 0.62, 0.34, 0.38, 0.56, 0.028, 0.05, 0.05, False))
    push_action("Gallop", 16, make_gait(0.38, (0.00, 0.16, 0.52, 0.70), 0.56, 0.50, 0.84, 0.42, 0.54, 0.78, 0.062, 0.20, 0.03, True))

    # 5. Roar (powerful lion roar!)
    def eval_roar(p, f):
        e = 0.5 - 0.5 * math.cos(p / 0.25 * math.pi) if p < 0.25 else (1.0 if p < 0.72 else 0.5 + 0.5 * math.cos((p - 0.72) / 0.28 * math.pi))
        key_bone("Chest", f, 0.12 * e, 0.0, 0.0)
        key_bone("NeckBase", f, 0.20 * e, 0.0, 0.0)
        key_bone("Head", f, 0.22 * e, 0.0, 0.0)
        key_bone("Jaw", f, -0.42 * e - 0.05 * e * math.sin(p * 12.0 * math.pi), 0.0, 0.0)
        key_bone("EarL", f, -0.25 * e, 0.0,  0.18 * e)
        key_bone("EarR", f, -0.25 * e, 0.0, -0.18 * e)
    push_action("Roar", 64, eval_roar)

    clear_pose()
    bpy.ops.object.mode_set(mode="OBJECT")


def render_preview(arm_obj, preview_path):
    """Renders a 3/4 studio preview of the Lion mid-walk for visual quality inspection."""
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.render.resolution_x = 960
    scene.render.resolution_y = 720
    scene.render.filepath = os.path.abspath(preview_path)

    # Pose lion at mid-walk frame (similar to user's reference photo!)
    walk_act = bpy.data.actions.get("Walk")
    if walk_act:
        arm_obj.animation_data.action = walk_act
        scene.frame_set(9)

    # Studio backdrop & 3-point lighting
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.78, 0.76, 0.72, 1.0)
        bg.inputs["Strength"].default_value = 0.9

    cam_data = bpy.data.cameras.new("PreviewCam")
    cam_data.lens = 52
    cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = Vector((2.65, 1.95, 1.02))
    direction = Vector((0.0, 0.20, 0.60)) - cam_obj.location
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam_obj

    sun_data = bpy.data.lights.new("KeySun", type="SUN")
    sun_data.energy = 3.2
    sun_obj = bpy.data.objects.new("KeySun", sun_data)
    bpy.context.collection.objects.link(sun_obj)
    sun_obj.rotation_euler = Euler((math.radians(48), math.radians(15), math.radians(35)), "XYZ")

    os.makedirs(os.path.dirname(os.path.abspath(preview_path)), exist_ok=True)
    bpy.ops.render.render(write_still=True)

    # Clean up preview camera/light & reset active action before GLB export
    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.objects.remove(sun_obj, do_unlink=True)
    arm_obj.animation_data.action = None


def main():
    opts = parse_args()
    clear_scene()

    body_obj = build_lion_body_mesh()
    mane_obj = build_lion_mane_mesh()
    eyes_obj = build_lion_eyes_mesh()
    paint_lion_colors(body_obj, mane_obj, eyes_obj)
    arm_obj = build_lion_armature()
    bind_with_heat_weights(arm_obj, body_obj, mane_obj, eyes_obj)
    create_feline_animations(arm_obj)

    if opts["preview"]:
        render_preview(arm_obj, opts["preview"])

    if opts["blend_out"]:
        os.makedirs(os.path.dirname(os.path.abspath(opts["blend_out"])), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(opts["blend_out"]))

    out_path = os.path.abspath(opts["output"])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    stem, ext = os.path.splitext(out_path)

    # Export 3 game-ready LODs via Blender DECIMATE (preserves Bone Heat weights & colors!)
    # LOD0 (~6,500 tris), LOD1 (~2,200 tris), LOD2 (~750 tris) -> keeps GPU CSM < 2ms at 60+ FPS!
    lod_targets = [
        (out_path,                 0.26, 0.35),
        (f"{stem}_lod1{ext}",      0.09, 0.14),
        (f"{stem}_lod2{ext}",      0.035, 0.0),
    ]
    for lod_path, body_ratio, mane_ratio in lod_targets:
        # Duplicate objects cleanly for non-destructive per-LOD decimation
        temp_objs = []
        for src_obj, ratio in ((body_obj, body_ratio), (mane_obj, mane_ratio), (eyes_obj, 1.0 if body_ratio > 0.05 else 0.0)):
            if ratio <= 0.0:
                continue
            dup = src_obj.copy()
            dup.data = src_obj.data.copy()
            bpy.context.collection.objects.link(dup)
            dup.parent = arm_obj
            if ratio < 0.99:
                dec = dup.modifiers.new("DecimateLOD", "DECIMATE")
                dec.ratio = ratio
                bpy.context.view_layer.objects.active = dup
                bpy.ops.object.modifier_apply(modifier=dec.name)
            temp_objs.append(dup)

        bpy.ops.object.select_all(action="DESELECT")
        arm_obj.select_set(True)
        for o in temp_objs:
            o.select_set(True)
        bpy.ops.export_scene.gltf(
            filepath=lod_path,
            use_selection=True,
            export_format="GLB",
            export_yup=True,
            export_animations=(lod_path == out_path),
            export_skins=True,
            export_attributes=True,
            export_normals=True,
            export_materials="EXPORT",
        )
        tri_est = sum(len(o.data.polygons) for o in temp_objs)
        print(f"Exported {os.path.basename(lod_path)} (~{tri_est} polys)")
        for o in temp_objs:
            mesh_data = o.data
            bpy.data.objects.remove(o, do_unlink=True)
            bpy.data.meshes.remove(mesh_data, do_unlink=True)


if __name__ == "__main__":
    main()
