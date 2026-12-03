#!/usr/bin/env python3
"""Generates NEXUS ENGINE model test fixtures (tests/data/models) and the sample model (assets/models/showcase.glb).

Requires Python 3 + numpy + Pillow. Run from the repo root:  python3 tools/gen_models.py
Files are written directly from the glTF 2.0 / Wavefront OBJ specifications (no exporter in between), so every feature
the importer claims is exercised on purpose: hierarchies, matrix + TRS nodes, submeshes, strips, missing normals /
indices, normalized integer attributes, interleaved buffer views, sparse accessors, two UV sets, every material input,
embedded (bufferView and data: URI) and external images, skins, inverse bind matrices and all interpolation modes.
Independent reference files from Khronos live in tests/data/khronos (see LICENSES.md there).
"""
import base64, io, json, os, struct
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "tests", "data", "models")
MODELS = os.path.join(ROOT, "assets", "models")
FLOAT, UBYTE, USHORT, UINT, SHORT = 5126, 5121, 5123, 5125, 5122


class Builder:
    """Minimal glTF writer: one binary buffer, accessors with min/max, optional byteStride / sparse."""

    def __init__(self):
        self.j = {"asset": {"version": "2.0", "generator": "NEXUS tools/gen_models.py"},
                  "buffers": [], "bufferViews": [], "accessors": []}
        self.bin = bytearray()

    def _align(self):
        while len(self.bin) % 4:
            self.bin.append(0)

    def view(self, data, target=None, stride=None):
        self._align()
        v = {"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data)}
        if target: v["target"] = target
        if stride: v["byteStride"] = stride
        self.bin += data
        self.j["bufferViews"].append(v)
        return len(self.j["bufferViews"]) - 1

    def accessor(self, arr, ctype, typ, target=None, normalized=False, minmax=False, view=None, offset=0, count=None):
        arr = np.asarray(arr)
        dt = {FLOAT: "<f4", UBYTE: "u1", USHORT: "<u2", UINT: "<u4", SHORT: "<i2"}[ctype]
        if view is None:
            view = self.view(arr.astype(dt).tobytes(), target)
        a = {"bufferView": view, "componentType": ctype, "count": int(count if count is not None else len(arr)), "type": typ}
        if offset: a["byteOffset"] = offset
        if normalized: a["normalized"] = True
        if minmax:
            flat = arr.reshape(len(arr), -1)
            a["min"] = [float(x) for x in flat.min(0)]
            a["max"] = [float(x) for x in flat.max(0)]
        self.j["accessors"].append(a)
        return len(self.j["accessors"]) - 1

    def add(self, key, obj):
        self.j.setdefault(key, []).append(obj)
        return len(self.j[key]) - 1

    def gltf(self, path, bin_name):
        self._align()
        self.j["buffers"] = [{"uri": bin_name, "byteLength": len(self.bin)}]
        open(os.path.join(os.path.dirname(path), bin_name), "wb").write(self.bin)
        open(path, "w").write(json.dumps(self.j, indent=1))

    def glb(self, path):
        self._align()
        self.j["buffers"] = [{"byteLength": len(self.bin)}]
        js = json.dumps(self.j, separators=(",", ":")).encode()
        js += b" " * ((4 - len(js) % 4) % 4)
        total = 12 + 8 + len(js) + 8 + len(self.bin)
        data = struct.pack("<III", 0x46546C67, 2, total) + struct.pack("<II", len(js), 0x4E4F534A) + js
        data += struct.pack("<II", len(self.bin), 0x004E4942) + bytes(self.bin)
        open(path, "wb").write(data)
        return data


def png_bytes(arr, mode):
    b = io.BytesIO(); Image.fromarray(arr.astype(np.uint8), mode).save(b, "PNG"); return b.getvalue()


def checker(n, a, b):
    y, x = np.mgrid[0:n, 0:n]
    m = ((x // (n // 4)) + (y // (n // 4))) % 2
    return np.where(m[..., None] == 1, np.array(a), np.array(b))


def quat_axis(axis, deg):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis); h = np.radians(deg) / 2
    return [*(axis * np.sin(h)), np.cos(h)]


# ----------------------------------------------------------------------------- hierarchy.gltf
def gen_hierarchy():
    os.makedirs(os.path.join(OUT, "textures"), exist_ok=True)
    Image.fromarray(checker(64, [230, 230, 230], [40, 40, 40]).astype(np.uint8), "RGB").save(os.path.join(OUT, "textures", "checker.png"))
    mr = np.zeros((32, 32, 3), np.uint8); mr[..., 1] = 128; mr[..., 2] = 255          # G = roughness 0.5, B = metallic 1
    Image.fromarray(mr, "RGB").save(os.path.join(OUT, "textures", "mr.png"))
    Image.fromarray(np.full((16, 16), 200, np.uint8), "L").save(os.path.join(OUT, "textures", "occlusion.png"))
    orm = np.zeros((16, 16, 3), np.uint8); orm[..., 0] = 255; orm[..., 1] = 64; orm[..., 2] = 0
    Image.fromarray(orm, "RGB").save(os.path.join(OUT, "textures", "orm.png"))
    Image.fromarray(np.full((8, 8, 3), [255, 128, 0], np.uint8), "RGB").save(os.path.join(OUT, "textures", "tex space.png"))
    alpha = np.zeros((8, 8, 4), np.uint8); alpha[..., :3] = 255; alpha[:, :4, 3] = 255  # left half opaque
    data_uri = "data:image/png;base64," + base64.b64encode(png_bytes(alpha, "RGBA")).decode()

    b = Builder()
    # mesh 0, primitive 0: quad (indexed uint16, POSITION/NORMAL/TEXCOORD_0)
    qp = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], np.float32)
    qn = np.tile([0, 0, 1], (4, 1)).astype(np.float32)
    quv = np.array([[0, 1], [1, 1], [1, 0], [0, 0]], np.float32)
    p0 = {"attributes": {"POSITION": b.accessor(qp, FLOAT, "VEC3", 34962, minmax=True),
                         "NORMAL": b.accessor(qn, FLOAT, "VEC3", 34962),
                         "TEXCOORD_0": b.accessor(quv, FLOAT, "VEC2", 34962)},
          "indices": b.accessor(np.array([0, 1, 2, 0, 2, 3]), USHORT, "SCALAR", 34963), "material": 0}
    # mesh 0, primitive 1: triangle (uint32 indices), MASK material
    tp = np.array([[0, 0, 0.5], [1, 0, 0.5], [0, 1, 0.5]], np.float32)
    p1 = {"attributes": {"POSITION": b.accessor(tp, FLOAT, "VEC3", 34962, minmax=True),
                         "NORMAL": b.accessor(np.tile([0, 0, 1], (3, 1)), FLOAT, "VEC3", 34962),
                         "TEXCOORD_0": b.accessor(np.array([[0, 0], [1, 0], [0, 1]]), FLOAT, "VEC2", 34962)},
          "indices": b.accessor(np.array([0, 1, 2]), UINT, "SCALAR", 34963), "material": 1}
    # mesh 1: triangle strip, uint8 indices, no NORMAL (importer must generate flat normals)
    sp = np.array([[0, 0, 0], [0, 1, 0], [1, 0, 0], [1, 1, 0]], np.float32)
    p2 = {"attributes": {"POSITION": b.accessor(sp, FLOAT, "VEC3", 34962, minmax=True),
                         "TEXCOORD_0": b.accessor(np.array([[0, 1], [0, 0], [1, 1], [1, 0]]), FLOAT, "VEC2", 34962)},
          "indices": b.accessor(np.array([0, 1, 2, 3]), UBYTE, "SCALAR", 34963), "mode": 5, "material": 2}
    # mesh 2: no indices; POSITION+NORMAL interleaved (stride 24); TEXCOORD_0 normalized uint16; TEXCOORD_1 float
    lp = np.array([[0, 0, 0], [2, 0, 0], [0, 0, -2]], np.float32)
    ln = np.tile([0, 1, 0], (3, 1)).astype(np.float32)
    inter = np.hstack([lp, ln]).astype("<f4").tobytes()
    iv = b.view(inter, 34962, stride=24)
    uv0 = np.array([[0, 0], [65535, 0], [0, 32768]])
    uv1 = np.array([[0.25, 0.25], [0.75, 0.25], [0.25, 0.75]], np.float32)
    p3 = {"attributes": {"POSITION": b.accessor(lp, FLOAT, "VEC3", view=iv, minmax=True),
                         "NORMAL": b.accessor(ln, FLOAT, "VEC3", view=iv, offset=12),
                         "TEXCOORD_0": b.accessor(uv0, USHORT, "VEC2", 34962, normalized=True),
                         "TEXCOORD_1": b.accessor(uv1, FLOAT, "VEC2", 34962)}, "material": 3}
    b.j["meshes"] = [{"name": "TwoMaterials", "primitives": [p0, p1]}, {"name": "StripMesh", "primitives": [p2]},
                     {"name": "LeafMesh", "primitives": [p3]}]
    b.j["images"] = [{"uri": "textures/checker.png"}, {"uri": "textures/mr.png"}, {"uri": "textures/occlusion.png"},
                     {"uri": data_uri}, {"uri": "textures/orm.png"}, {"uri": "textures/tex%20space.png"}]
    b.j["samplers"] = [{"wrapS": 10497, "wrapT": 10497}]
    b.j["textures"] = [{"source": i, "sampler": 0} for i in range(6)]
    b.j["materials"] = [
        {"name": "Textured", "pbrMetallicRoughness": {
            "baseColorFactor": [1, 0.5, 0.25, 1], "metallicFactor": 0.7, "roughnessFactor": 0.6,
            "baseColorTexture": {"index": 0, "extensions": {"KHR_texture_transform": {"offset": [0.5, 0.25], "scale": [2, 2]}}},
            "metallicRoughnessTexture": {"index": 1}},
         "occlusionTexture": {"index": 2, "strength": 0.8},
         "emissiveFactor": [1, 0.5, 0], "extensions": {"KHR_materials_emissive_strength": {"emissiveStrength": 4.0}}},
        {"name": "Cutout", "alphaMode": "MASK", "alphaCutoff": 0.4, "doubleSided": True,
         "pbrMetallicRoughness": {"baseColorTexture": {"index": 3}, "metallicFactor": 0.0}},
        {"name": "Glass", "alphaMode": "BLEND", "pbrMetallicRoughness": {
            "baseColorFactor": [0.2, 0.4, 0.9, 0.5], "metallicRoughnessTexture": {"index": 4}},
         "occlusionTexture": {"index": 4}, "extensions": {"KHR_materials_ior": {"ior": 1.0}}},
        {"name": "Glow", "emissiveFactor": [1, 1, 1], "emissiveTexture": {"index": 5, "texCoord": 1},
         "normalTexture": {"index": 0, "scale": 0.5}, "extensions": {"KHR_materials_unlit": {}}},
    ]
    b.j["extensionsUsed"] = ["KHR_texture_transform", "KHR_materials_emissive_strength", "KHR_materials_unlit", "KHR_materials_ior"]
    s2 = np.sqrt(0.5)
    b.j["nodes"] = [
        {"name": "Root", "translation": [1, 2, 3], "rotation": quat_axis([0, 1, 0], 90), "scale": [2, 2, 2], "children": [1, 2]},
        # translate(0,1,0) * rotateX(90deg), column-major
        {"name": "MatrixNode", "mesh": 0, "children": [3], "matrix": [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 1, 0, 1]},
        {"name": "Strip", "mesh": 1, "translation": [-2, 0, 0]},
        {"name": "Leaf", "mesh": 2, "scale": [1, 1, 1]},
        {"name": "NotInScene", "mesh": 2, "translation": [100, 0, 0]},
    ]
    b.j["scenes"] = [{"name": "Main", "nodes": [0]}]
    b.j["scene"] = 0
    b.gltf(os.path.join(OUT, "hierarchy.gltf"), "hierarchy.bin")
    # Second model sharing hierarchy.bin and the external textures: exercises cross-model texture sharing.
    j = json.load(open(os.path.join(OUT, "hierarchy.gltf")))
    j["nodes"][0]["name"] = "RootCopy"
    open(os.path.join(OUT, "hierarchy_copy.gltf"), "w").write(json.dumps(j, indent=1))
    del s2


# ----------------------------------------------------------------------------- skinned.glb
def gen_skinned():
    b = Builder()
    # 6 vertices: two columns (x=-0.5/+0.5) at y = 0,1,2. The base POSITION data has the top row at y=1.5;
    # a sparse accessor moves vertices 4 and 5 to y=2.
    base = np.array([[-.5, 0, 0], [.5, 0, 0], [-.5, 1, 0], [.5, 1, 0], [-.5, 1.5, 0], [.5, 1.5, 0]], np.float32)
    final = base.copy(); final[4:, 1] = 2
    pv = b.view(base.astype("<f4").tobytes(), 34962)
    si = b.view(np.array([4, 5], "<u2").tobytes()); sv = b.view(final[4:].astype("<f4").tobytes())
    pos = b.accessor(final, FLOAT, "VEC3", view=pv, minmax=True)
    b.j["accessors"][pos]["sparse"] = {"count": 2, "indices": {"bufferView": si, "componentType": USHORT},
                                       "values": {"bufferView": sv}}
    nrm = b.accessor(np.tile([0, 0, 1], (6, 1)), FLOAT, "VEC3", 34962)
    uv = b.accessor(np.array([[0, 1], [1, 1], [0, .5], [1, .5], [0, 0], [1, 0]]), FLOAT, "VEC2", 34962)
    joints = b.accessor(np.array([[0, 1, 0, 0], [0, 1, 0, 0], [1, 2, 0, 0], [1, 2, 0, 0], [2, 0, 0, 0], [2, 0, 0, 0]]), UBYTE, "VEC4", 34962)
    weights = b.accessor(np.array([[.75, .25, 0, 0]] * 2 + [[.5, .5, 0, 0]] * 2 + [[1, 0, 0, 0]] * 2), FLOAT, "VEC4", 34962)
    idx = b.accessor(np.array([0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4]), USHORT, "SCALAR", 34963)
    b.j["meshes"] = [{"name": "Ribbon", "primitives": [{"attributes": {"POSITION": pos, "NORMAL": nrm, "TEXCOORD_0": uv,
                                                                       "JOINTS_0": joints, "WEIGHTS_0": weights},
                                                        "indices": idx, "material": 0}]}]
    ibm = []
    for y in (0, 1, 2):
        m = np.eye(4, dtype=np.float32); m[1, 3] = -y; ibm.append(m.T.reshape(-1))      # column-major
    ibm_acc = b.accessor(np.array(ibm), FLOAT, "MAT4")
    b.j["skins"] = [{"name": "Rig", "joints": [1, 2, 3], "inverseBindMatrices": ibm_acc, "skeleton": 1}]
    b.j["nodes"] = [
        {"name": "Armature", "children": [1, 4]},
        {"name": "Hip", "children": [2]},
        {"name": "Spine", "translation": [0, 1, 0], "children": [3]},
        {"name": "Head", "translation": [0, 1, 0]},
        {"name": "Body", "mesh": 0, "skin": 0, "translation": [5, 0, 0]},     # ignored for skinned meshes (spec)
    ]
    b.j["scenes"] = [{"nodes": [0]}]; b.j["scene"] = 0
    # animation 0: CUBICSPLINE rotation (in-tangent, value, out-tangent per key), LINEAR translation, STEP scale
    t3 = b.accessor(np.array([0, 0.5, 1.0]), FLOAT, "SCALAR", minmax=True)
    q0, q1, q2 = [0, 0, 0, 1], quat_axis([0, 0, 1], 45), quat_axis([0, 0, 1], 90)
    z = [0, 0, 0, 0]
    rot_cubic = b.accessor(np.array([z, q0, z, z, q1, z, z, q2, z]), FLOAT, "VEC4")
    t2 = b.accessor(np.array([0, 2.0]), FLOAT, "SCALAR", minmax=True)
    tr = b.accessor(np.array([[0, 0, 0], [0, 0.5, 0]]), FLOAT, "VEC3")
    sc = b.accessor(np.array([[1, 1, 1], [2, 2, 2]]), FLOAT, "VEC3")
    # animation 1: LINEAR rotation stored as normalized int16 (allowed by core glTF for rotation outputs)
    qi = np.round(np.array([q0, q2]) * 32767).astype(int)
    rot_short = b.accessor(qi, SHORT, "VEC4", normalized=True)
    t1 = b.accessor(np.array([0, 1.5]), FLOAT, "SCALAR", minmax=True)
    b.j["animations"] = [
        {"name": "Wave", "samplers": [{"input": t3, "output": rot_cubic, "interpolation": "CUBICSPLINE"},
                                      {"input": t2, "output": tr, "interpolation": "LINEAR"},
                                      {"input": t2, "output": sc, "interpolation": "STEP"}],
         "channels": [{"sampler": 0, "target": {"node": 2, "path": "rotation"}},
                      {"sampler": 1, "target": {"node": 1, "path": "translation"}},
                      {"sampler": 2, "target": {"node": 3, "path": "scale"}}]},
        {"name": "Nod", "samplers": [{"input": t1, "output": rot_short}],
         "channels": [{"sampler": 0, "target": {"node": 3, "path": "rotation"}}]},
    ]
    tex = checker(16, [255, 0, 0], [255, 255, 255]).astype(np.uint8)
    img_view = b.view(png_bytes(tex, "RGB"))
    b.j["images"] = [{"bufferView": img_view, "mimeType": "image/png", "name": "embedded_checker"}]
    b.j["textures"] = [{"source": 0}]
    b.j["materials"] = [{"name": "Skin", "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicFactor": 0, "roughnessFactor": 0.8}}]
    return b.glb(os.path.join(OUT, "skinned.glb"))


# ----------------------------------------------------------------------------- OBJ + MTL
def gen_obj():
    os.makedirs(os.path.join(OUT, "tex"), exist_ok=True)
    Image.fromarray(checker(32, [150, 100, 50], [90, 60, 30]).astype(np.uint8), "RGB").save(os.path.join(OUT, "tex", "wood.png"))
    Image.fromarray(np.full((8, 8), 51, np.uint8), "L").save(os.path.join(OUT, "tex", "rough.png"))
    Image.fromarray(np.full((8, 8, 3), [128, 128, 255], np.uint8), "RGB").save(os.path.join(OUT, "tex", "flat normal.png"))
    Image.fromarray(np.full((8, 8, 3), [255, 200, 0], np.uint8), "RGB").save(os.path.join(OUT, "tex", "emit.png"))
    open(os.path.join(OUT, "groups.mtl"), "w").write("""# NEXUS test materials
newmtl Wood
Kd 0.8 0.6 0.4
Ns 98
map_Kd tex/wood.png

newmtl Metal
Kd 0.9 0.9 0.9
Pm 1.0
Pr 0.2
map_Pr tex/rough.png
map_Bump -bm 0.5 tex/flat normal.png

newmtl Glass
Kd 0.7 0.8 1.0
d 0.3

newmtl Lamp
Kd 0.1 0.1 0.1
Ke 1 0.5 0
map_Ke -o 0.5 0.5 -s 2 2 tex\\emit.png
""")
    open(os.path.join(OUT, "groups.obj"), "w").write("""# NEXUS test OBJ: groups, submeshes, negative indices, n-gons
mtllib groups.mtl
v -1 0 -1
v  1 0 -1
v  1 0  1
v -1 0  1
v -1 1 -1
v  1 1 -1
vt 0 0
vt 1 0
vt 1 1
vt 0 1
vn 0 1 0
vn 0 0 -1
o Crate
usemtl Wood
f 1/1/1 2/2/1 3/3/1 4/4/1
usemtl Metal
f 1/1/2 2/2/2 6/3/2 5/4/2
g Panel
usemtl Glass
v 3 0 0
v 4 0 0
v 4.5 1 0
v 3.5 2 0
v 2.5 1 0
f -5 -4 -3 -2 -1
usemtl Unknown
f -5 -3 -1
g Crate
usemtl Wood
f 4/4/1 3/3/1 6/2/1
o Light
usemtl Lamp
f 1 2 3
""")
    open(os.path.join(OUT, "missing_mtl.obj"), "w").write("mtllib does_not_exist.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl Nothing\nf 1 2 3\n")
    open(os.path.join(OUT, "bad_index.obj"), "w").write("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n")


# ----------------------------------------------------------------------------- invalid / edge-case files
def tri_builder():
    b = Builder()
    p = b.accessor(np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], np.float32), FLOAT, "VEC3", 34962, minmax=True)
    b.j["meshes"] = [{"primitives": [{"attributes": {"POSITION": p}}]}]
    b.j["nodes"] = [{"mesh": 0}]; b.j["scenes"] = [{"nodes": [0]}]; b.j["scene"] = 0
    return b


def gen_invalid(skinned_glb):
    open(os.path.join(OUT, "truncated.glb"), "wb").write(skinned_glb[: len(skinned_glb) // 2])
    open(os.path.join(OUT, "bad_magic.glb"), "wb").write(b"gLTF" + skinned_glb[4:])
    open(os.path.join(OUT, "bad_json.gltf"), "w").write('{ "asset": { "version": "2.0" }, "nodes": [ { "mesh": 0 ')
    b = tri_builder(); b.gltf(os.path.join(OUT, "missing_bin.gltf"), "missing_bin.bin"); os.remove(os.path.join(OUT, "missing_bin.bin"))
    b = tri_builder(); b.j["accessors"][0]["count"] = 4000; b.gltf(os.path.join(OUT, "oob_accessor.gltf"), "oob_accessor.bin")
    b = tri_builder(); b.j["meshes"][0]["primitives"][0]["indices"] = b.accessor(np.array([0, 1, 7]), USHORT, "SCALAR", 34963)
    b.gltf(os.path.join(OUT, "bad_index.gltf"), "bad_index.bin")
    b = tri_builder(); b.j["extensionsUsed"] = b.j["extensionsRequired"] = ["KHR_draco_mesh_compression"]
    b.gltf(os.path.join(OUT, "required_ext.gltf"), "required_ext.bin")
    b = tri_builder(); b.j["asset"]["version"] = "1.0"; b.gltf(os.path.join(OUT, "version1.gltf"), "version1.bin")
    b = tri_builder(); b.j["images"] = [{"uri": "textures/missing.png"}]; b.j["textures"] = [{"source": 0}]
    b.j["meshes"][0]["primitives"][0]["attributes"]["TEXCOORD_0"] = b.accessor(np.array([[0, 0], [1, 0], [0, 1]]), FLOAT, "VEC2", 34962)
    b.j["materials"] = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}]
    b.j["meshes"][0]["primitives"][0]["material"] = 0
    b.gltf(os.path.join(OUT, "missing_texture.gltf"), "missing_texture.bin")
    b = tri_builder(); t = b.accessor(np.array([0, 1, 1]), FLOAT, "SCALAR"); o = b.accessor(np.zeros((3, 3)), FLOAT, "VEC3")
    b.j["animations"] = [{"samplers": [{"input": t, "output": o}], "channels": [{"sampler": 0, "target": {"node": 0, "path": "translation"}}]}]
    b.gltf(os.path.join(OUT, "bad_anim.gltf"), "bad_anim.bin")
    b = tri_builder(); b.j["nodes"] = [{"mesh": 0, "children": [1]}, {"children": [0]}]
    b.gltf(os.path.join(OUT, "cycle.gltf"), "cycle.bin")


# ----------------------------------------------------------------------------- assets/models/showcase.glb
def gen_showcase():
    """Pedestal (3 stacked boxes) + floating ring of 6 cubes, embedded textures, all alpha modes. Used by SampleScene."""
    b = Builder()

    def box(sx, sy, sz):
        f = []  # (normal, u axis, v axis)
        for n, u, v in [((1, 0, 0), (0, 0, -1), (0, 1, 0)), ((-1, 0, 0), (0, 0, 1), (0, 1, 0)), ((0, 1, 0), (1, 0, 0), (0, 0, -1)),
                        ((0, -1, 0), (1, 0, 0), (0, 0, 1)), ((0, 0, 1), (1, 0, 0), (0, 1, 0)), ((0, 0, -1), (-1, 0, 0), (0, 1, 0))]:
            f.append((np.array(n, float), np.array(u, float), np.array(v, float)))
        P, N, UV, I = [], [], [], []
        h = np.array([sx, sy, sz]) / 2
        for n, u, v in f:
            base = len(P)
            for i in range(4):
                su, sv = (1 if i & 1 else -1), (1 if i & 2 else -1)
                P.append((n + u * su + v * sv) * h); N.append(n); UV.append([(su + 1) / 2, (1 - sv) / 2])
            I += [base, base + 1, base + 3, base, base + 3, base + 2]
        return np.array(P, np.float32), np.array(N, np.float32), np.array(UV, np.float32), np.array(I)

    def mesh(sx, sy, sz, mat, name):
        P, N, UV, I = box(sx, sy, sz)
        return {"name": name, "primitives": [{"attributes": {"POSITION": b.accessor(P, FLOAT, "VEC3", 34962, minmax=True),
                                                             "NORMAL": b.accessor(N, FLOAT, "VEC3", 34962),
                                                             "TEXCOORD_0": b.accessor(UV, FLOAT, "VEC2", 34962)},
                                              "indices": b.accessor(I, USHORT, "SCALAR", 34963), "material": mat}]}

    tex_dir = os.path.join(ROOT, "assets", "textures")
    imgs = []
    for name in ("tiles_albedo.jpg", "tiles_normal.png", "tiles_ao.png"):
        data = open(os.path.join(tex_dir, name), "rb").read()
        imgs.append({"bufferView": b.view(data), "mimeType": "image/jpeg" if name.endswith("jpg") else "image/png", "name": name})
    y, x = np.mgrid[0:64, 0:64]
    orm = np.stack([np.full((64, 64), 255), 60 + ((x // 8 + y // 8) % 2) * 120, np.full((64, 64), 255)], -1)
    imgs.append({"bufferView": b.view(png_bytes(orm, "RGB")), "mimeType": "image/png", "name": "orm_checker"})
    b.j["images"] = imgs
    b.j["textures"] = [{"source": i} for i in range(len(imgs))]
    b.j["materials"] = [
        {"name": "Stone", "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicFactor": 0, "roughnessFactor": 0.9},
         "normalTexture": {"index": 1}, "occlusionTexture": {"index": 2}},
        {"name": "BrushedGold", "pbrMetallicRoughness": {"baseColorFactor": [1, 0.766, 0.336, 1], "metallicRoughnessTexture": {"index": 3}},
         "occlusionTexture": {"index": 3}},
        {"name": "Ember", "pbrMetallicRoughness": {"baseColorFactor": [0.05, 0.02, 0.01, 1], "roughnessFactor": 0.5, "metallicFactor": 0},
         "emissiveFactor": [1, 0.35, 0.08], "extensions": {"KHR_materials_emissive_strength": {"emissiveStrength": 3}}},
        {"name": "Smoke", "alphaMode": "BLEND", "pbrMetallicRoughness": {"baseColorFactor": [0.6, 0.7, 0.8, 0.35], "roughnessFactor": 0.1, "metallicFactor": 0}},
    ]
    b.j["extensionsUsed"] = ["KHR_materials_emissive_strength"]
    b.j["meshes"] = [mesh(2.4, 0.3, 2.4, 0, "Base"), mesh(1.2, 1.4, 1.2, 0, "Column"), mesh(1.8, 0.2, 1.8, 0, "Top"),
                     mesh(0.35, 0.35, 0.35, 1, "GoldCube"), mesh(0.35, 0.35, 0.35, 2, "EmberCube"), mesh(0.6, 0.6, 0.6, 3, "SmokeCube")]
    nodes = [{"name": "Pedestal", "children": [1, 2, 3, 4]},
             {"name": "Base", "mesh": 0, "translation": [0, 0.15, 0]},
             {"name": "Column", "mesh": 1, "translation": [0, 1.0, 0]},
             {"name": "Top", "mesh": 2, "translation": [0, 1.8, 0]},
             {"name": "Orbit", "translation": [0, 2.6, 0], "children": []}]
    for i in range(6):
        a = i * np.pi / 3
        nodes[4]["children"].append(len(nodes))
        nodes.append({"name": "Satellite%d" % i, "mesh": 3 if i % 2 == 0 else 4, "translation": [float(np.cos(a)), 0.0, float(np.sin(a))],
                      "rotation": quat_axis([1, 1, 0], 30 * i)})
    nodes[4]["children"].append(len(nodes)); nodes.append({"name": "Cloud", "mesh": 5})
    b.j["nodes"] = nodes; b.j["scenes"] = [{"nodes": [0]}]; b.j["scene"] = 0
    os.makedirs(MODELS, exist_ok=True)
    b.glb(os.path.join(MODELS, "showcase.glb"))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    gen_hierarchy(); glb = gen_skinned(); gen_obj(); gen_invalid(glb); gen_showcase()
    for d in (OUT, MODELS):
        print(d, sorted(f for f in os.listdir(d)))
