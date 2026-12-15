"""Export a simulated flip as an animated glTF binary (.glb): the robot's meshes, one animated node per body.

    from backflip import Preset, ENSEMBLE, ENSEMBLE_FLOORS, simulate, Robot
    from backflip.gltf import export_glb
    rb = Robot()
    r = simulate(Preset.load("k7_405_l2"), ENSEMBLE[2].at(12.5), ENSEMBLE_FLOORS[2], rb)
    export_glb(rb, r, "k7_405_l2.glb", name="Backflip K7 405 L2")

No dependencies beyond NumPy and MuJoCo. Opens in Blender, Windows 3D Viewer, https://gltf-viewer.donmccurdy.com,
three.js, Unity, Unreal. Units are metres; MuJoCo's z-up is turned into glTF's y-up at the root node.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Optional

import mujoco
import numpy as np

TEXTURE_DIR = Path(__file__).resolve().parent.parent / "model" / "meshes"


class _Buf:
    """one binary buffer + its bufferViews / accessors"""

    def __init__(self):
        self.data = bytearray()
        self.views, self.accessors = [], []

    def view(self, raw: bytes, target: Optional[int] = None) -> int:
        while len(self.data) % 4:
            self.data += b"\0"
        v = {"buffer": 0, "byteOffset": len(self.data), "byteLength": len(raw)}
        if target:
            v["target"] = target
        self.data += raw
        self.views.append(v)
        return len(self.views) - 1

    def accessor(self, arr: np.ndarray, kind: str, target: Optional[int] = None, minmax: bool = False) -> int:
        ctype = {np.dtype(np.float32): 5126, np.dtype(np.uint16): 5123, np.dtype(np.uint32): 5125}[arr.dtype]
        a = {"bufferView": self.view(np.ascontiguousarray(arr).tobytes(), target), "componentType": ctype,
             "count": int(arr.shape[0]), "type": kind}
        if minmax:
            a["min"] = arr.min(axis=0).tolist() if arr.ndim > 1 else [float(arr.min())]
            a["max"] = arr.max(axis=0).tolist() if arr.ndim > 1 else [float(arr.max())]
        self.accessors.append(a)
        return len(self.accessors) - 1


def _xyzw(wxyz):
    q = np.asarray(wxyz, float)
    return [float(q[1]), float(q[2]), float(q[3]), float(q[0])]


def export_glb(robot, result, path, name: str = "flip", ground: bool = True, every: int = 1,
               slow: float = 1.0) -> Path:
    """Write `result` (a FlipResult from simulate(..., robot=robot)) as an animated .glb.
    every: keep every n-th 5 ms sample (1 = 200 Hz). slow: play the animation this many times slower."""
    m = robot.m
    d = mujoco.MjData(m)
    B = _Buf()
    gl = {"asset": {"version": "2.0", "generator": "minipupper-backflip backflip/gltf.py"},
          "scene": 0, "scenes": [{"name": name, "nodes": [0]}], "nodes": [], "meshes": [], "materials": [],
          "extras": {"title": name, "units": "metres", "time_scale": slow}}
    nodes = gl["nodes"]
    nodes.append({"name": "minipupper4", "rotation": [-0.70710678, 0.0, 0.0, 0.70710678], "children": []})
    root = nodes[0]

    # ---- materials ------------------------------------------------------------------------------------------
    mat_index, tex_mat = {}, None

    def material(g):
        nonlocal tex_mat
        mid = int(m.geom_matid[g])
        if mid in mat_index:
            return mat_index[mid]
        rgba = (m.mat_rgba[mid] if mid >= 0 else m.geom_rgba[g]).astype(float).tolist()
        mname = m.material(mid).name if mid >= 0 else "default"
        mt = {"name": mname, "pbrMetallicRoughness": {"baseColorFactor": rgba, "metallicFactor":
              0.6 if mname in ("metal", "motor_flange") else 0.0, "roughnessFactor": 0.55}}
        texid = int(np.atleast_1d(m.mat_texid[mid])[1 if np.ndim(m.mat_texid[mid]) else 0]) if mid >= 0 else -1
        if texid >= 0:
            png = (TEXTURE_DIR / "screen_face.png").read_bytes()
            gl.setdefault("images", []).append({"bufferView": B.view(png), "mimeType": "image/png"})
            gl.setdefault("samplers", []).append({"magFilter": 9729, "minFilter": 9729})
            gl.setdefault("textures", []).append({"source": len(gl["images"]) - 1, "sampler": 0})
            mt["pbrMetallicRoughness"]["baseColorTexture"] = {"index": len(gl["textures"]) - 1}
            mt["pbrMetallicRoughness"]["baseColorFactor"] = [1, 1, 1, 1]
            mt["emissiveTexture"] = {"index": len(gl["textures"]) - 1}
            mt["emissiveFactor"] = [0.6, 0.6, 0.6]
            tex_mat = len(gl["materials"])
        gl["materials"].append(mt)
        mat_index[mid] = len(gl["materials"]) - 1
        return mat_index[mid]

    # ---- meshes: one glTF mesh per MuJoCo mesh --------------------------------------------------------------
    def mesh(k):
        va, nv = m.mesh_vertadr[k], m.mesh_vertnum[k]
        fa, nf = m.mesh_faceadr[k], m.mesh_facenum[k]
        V = m.mesh_vert[va:va + nv].astype(np.float32)
        F = m.mesh_face[fa:fa + nf]
        Nn = m.mesh_normal[m.mesh_normaladr[k]:m.mesh_normaladr[k] + m.mesh_normalnum[k]]
        FN = m.mesh_facenormal[fa:fa + nf]
        ta, nt = m.mesh_texcoordadr[k], m.mesh_texcoordnum[k]
        if nt > 0:                                           # textured: one vertex per face corner
            FT = m.mesh_facetexcoord[fa:fa + nf]
            P = V[F.ravel()]
            N = Nn[FN.ravel()].astype(np.float32)
            T = m.mesh_texcoord[ta:ta + nt][FT.ravel()].astype(np.float32)   # MuJoCo already flipped v on load
            I = np.arange(len(P))
        else:
            # one normal per vertex here (MuJoCo's own smooth normals): map each vertex to its normal
            N = np.zeros_like(V)
            N[F.ravel()] = Nn[FN.ravel()]
            P, T, I = V, None, F.ravel()
        N = (N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)).astype(np.float32)
        attrs = {"POSITION": B.accessor(P.astype(np.float32), "VEC3", 34962, minmax=True),
                 "NORMAL": B.accessor(N, "VEC3", 34962)}
        if T is not None:
            attrs["TEXCOORD_0"] = B.accessor(T, "VEC2", 34962)
        I = I.astype(np.uint16 if len(P) < 65536 else np.uint32)
        return {"POSITION": attrs, "indices": B.accessor(I, "SCALAR", 34963)}

    mesh_cache = {}
    vis = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[g] in (1, 2)
           and m.geom_rgba[g, 3] > 0]
    bodies = sorted({int(m.geom_bodyid[g]) for g in vis})
    body_node = {}
    for b in bodies:
        nodes.append({"name": m.body(b).name, "children": []})
        body_node[b] = len(nodes) - 1
        root["children"].append(body_node[b])
    for g in vis:
        k = int(m.geom_dataid[g])
        mi = material(g)
        if (k, mi) not in mesh_cache:
            prim = mesh(k)
            gl["meshes"].append({"name": m.mesh(k).name, "primitives": [
                {"attributes": prim["POSITION"], "indices": prim["indices"], "material": mi}]})
            mesh_cache[(k, mi)] = len(gl["meshes"]) - 1
        nodes.append({"name": m.mesh(k).name, "mesh": mesh_cache[(k, mi)],
                      "translation": m.geom_pos[g].astype(float).tolist(), "rotation": _xyzw(m.geom_quat[g])})
        nodes[body_node[int(m.geom_bodyid[g])]]["children"].append(len(nodes) - 1)

    if ground:                                               # a 0.8 x 0.5 m floor under the flip
        x0 = float(result.qpos[0, 0])
        P = np.array([[x0 - 0.45, -0.25, 0], [x0 + 0.35, -0.25, 0], [x0 + 0.35, 0.25, 0], [x0 - 0.45, 0.25, 0]],
                     np.float32)
        N = np.tile(np.array([0, 0, 1], np.float32), (4, 1))
        gl["materials"].append({"name": "floor", "doubleSided": True, "pbrMetallicRoughness": {
            "baseColorFactor": [0.82, 0.83, 0.85, 1], "metallicFactor": 0.0, "roughnessFactor": 0.9}})
        gl["meshes"].append({"name": "floor", "primitives": [{"attributes": {
            "POSITION": B.accessor(P, "VEC3", 34962, minmax=True), "NORMAL": B.accessor(N, "VEC3", 34962)},
            "indices": B.accessor(np.array([0, 1, 2, 0, 2, 3], np.uint16), "SCALAR", 34963),
            "material": len(gl["materials"]) - 1}]})
        nodes.append({"name": "floor", "mesh": len(gl["meshes"]) - 1})
        root["children"].append(len(nodes) - 1)

    # ---- the animation: every body's world pose, every `every` x 5 ms --------------------------------------
    Q = result.qpos[::every]
    t = (np.arange(len(Q)) * 0.005 * every * slow).astype(np.float32)
    tin = B.accessor(t, "SCALAR", minmax=True)
    pos = {b: np.zeros((len(Q), 3), np.float32) for b in bodies}
    rot = {b: np.zeros((len(Q), 4), np.float32) for b in bodies}
    for i, q in enumerate(Q):
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        for b in bodies:
            pos[b][i] = d.xpos[b]
            w = d.xquat[b]
            rot[b][i] = [w[1], w[2], w[3], w[0]] if w[0] >= 0 else [-w[1], -w[2], -w[3], -w[0]]
    samplers, channels = [], []
    for b in bodies:
        r = rot[b]
        for i in range(1, len(r)):                           # keep consecutive quaternions on the same side
            if np.dot(r[i], r[i - 1]) < 0:
                r[i] = -r[i]
        for path_, arr, kind in (("translation", pos[b], "VEC3"), ("rotation", r, "VEC4")):
            samplers.append({"input": tin, "output": B.accessor(arr, kind), "interpolation": "LINEAR"})
            channels.append({"sampler": len(samplers) - 1, "target": {"node": body_node[b], "path": path_}})
        nodes[body_node[b]]["translation"] = pos[b][0].tolist()
        nodes[body_node[b]]["rotation"] = r[0].tolist()
    gl["animations"] = [{"name": name, "samplers": samplers, "channels": channels}]

    # ---- pack ----------------------------------------------------------------------------------------------
    while len(B.data) % 4:
        B.data += b"\0"
    gl["buffers"] = [{"byteLength": len(B.data)}]
    gl["bufferViews"], gl["accessors"] = B.views, B.accessors
    js = json.dumps(gl, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    out = Path(path)
    with open(out, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(B.data)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(B.data), 0x004E4942) + bytes(B.data))
    return out
