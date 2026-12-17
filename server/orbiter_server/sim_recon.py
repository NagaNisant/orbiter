"""Simulated scan, part 2: turn the rendered views into a mesh.

This stands in for the dense half of the photogrammetry chain (COLMAP's
`patch_match_stereo` → `stereo_fusion` → `poisson_mesher`, or orbiter-recon's
`merge` → `poisson_mesher`). It does not estimate depth from the photographs:
it takes the depth the renderer drew, degrades it the way a stereo matcher's
depth maps are degraded, and fuses those maps. That is why every file it writes
says SIMULATED.

What it keeps from the real thing, on purpose:

* **Only what a camera saw.** Depth comes from the planned views only, so the
  underside resting on the platform, deep pockets and anything the arm's
  elevation range cannot see stay open or rough, as they would in a real scan.
  Turn the plan down to two rings and the mesh gets worse, as it should.
* **MVS-like noise.** Each depth sample gets Gaussian noise proportional to
  its depth, and grazing samples (a surface seen nearly edge-on, where real
  matching fails) are dropped.
* **Colour from the photographs.** The mesh is coloured from the rendered
  frames, not from the CAD file.

Fusion is a truncated signed distance field (TSDF) over the model's box,
meshed with marching cubes (scikit-image). Free space is carved from the
background pixels, so the silhouettes trim the surface as a real visual hull
would.
"""

from __future__ import annotations

import math
from pathlib import Path
from dataclasses import dataclass

import numpy as np

from sim_render import Intrinsics

#: Voxels along the model's longest side (before the margin).
DEFAULT_RESOLUTION = 160
#: Hard cap on voxels in the grid (memory: ~20 bytes per voxel).
MAX_VOXELS = 7_000_000
#: Depth noise, as a fraction of the depth (≈0.2 mm at 225 mm).
DEPTH_NOISE_FRAC = 0.001
#: Samples seen at more than this angle from the surface normal are dropped.
MAX_GRAZING_DEG = 78.0
#: Components smaller than this fraction of the mesh's faces are removed.
MIN_COMPONENT_FRAC = 0.01


class ReconError(RuntimeError):
    """The fusion produced nothing usable. The message is for the operator."""


@dataclass
class FusionStats:
    views: int = 0
    samples: int = 0
    dropped_grazing: int = 0


class TsdfVolume:
    """A dense TSDF + colour grid over an axis-aligned box (mm, world frame)."""

    def __init__(self, lo: np.ndarray, hi: np.ndarray, resolution: int = DEFAULT_RESOLUTION):
        lo = np.asarray(lo, dtype=np.float64)
        hi = np.asarray(hi, dtype=np.float64)
        extent = hi - lo
        voxel = float(extent.max()) / resolution
        margin = 4 * voxel
        lo, hi = lo - margin, hi + margin
        dims = np.ceil((hi - lo) / voxel).astype(int) + 1
        while int(np.prod(dims)) > MAX_VOXELS:
            voxel *= 1.1
            dims = np.ceil((hi - lo) / voxel).astype(int) + 1
        self.lo = lo
        self.voxel = voxel
        self.dims = tuple(int(d) for d in dims)
        self.trunc = 3.0 * voxel
        n = int(np.prod(dims))
        self.tsdf = np.ones(n, dtype=np.float32)
        self.weight = np.zeros(n, dtype=np.float32)
        self.colour = np.zeros((n, 3), dtype=np.float32)
        self.colour_w = np.zeros(n, dtype=np.float32)
        ii, jj, kk = np.meshgrid(*(np.arange(d, dtype=np.float32) for d in self.dims),
                                 indexing="ij")
        self.centres = np.column_stack([ii.ravel(), jj.ravel(), kk.ravel()]) * np.float32(voxel) \
            + lo.astype(np.float32)
        self.stats = FusionStats()

    def integrate(self, depth_object: np.ndarray, depth_any: np.ndarray, rgb: np.ndarray,
                  R_w2c: np.ndarray, t_w2c: np.ndarray, k: Intrinsics) -> None:
        """Fuse one view. `depth_object` is the (degraded) object depth, 0 where
        there is none; `depth_any` also holds the platform, so free space in
        front of the platform is carved and space behind it is left alone."""
        R = np.asarray(R_w2c, dtype=np.float32)
        t = np.asarray(t_w2c, dtype=np.float32).reshape(3)
        pc = self.centres @ R.T + t
        z = pc[:, 2]
        in_front = z > 1.0
        zs = np.where(in_front, z, 1.0)
        # COLMAP pixel convention: pixel (i, j) covers [i, i+1) x [j, j+1).
        u = np.floor(k.fx * pc[:, 0] / zs + k.cx).astype(np.int64)
        v = np.floor(k.fy * pc[:, 1] / zs + k.cy).astype(np.int64)
        vis = in_front & (u >= 0) & (u < k.width) & (v >= 0) & (v < k.height)
        idx = np.nonzero(vis)[0]
        u, v, z = u[idx], v[idx], z[idx]
        d_obj = depth_object[v, u]
        d_any = depth_any[v, u]

        on_obj = d_obj > 0
        sdf = np.where(on_obj, d_obj - z, 0.0)
        # Object pixel: the usual TSDF band, nothing past -trunc (unseen inside).
        upd_obj = on_obj & (sdf > -self.trunc)
        # Background pixel: the ray hit nothing — the voxel is empty.
        upd_bg = (~on_obj) & (d_any <= 0)
        # Platform pixel: empty only in front of the platform.
        upd_pf = (~on_obj) & (d_any > 0) & (z < d_any - self.trunc)

        val = np.ones(len(idx), dtype=np.float32)
        val[upd_obj] = np.minimum(1.0, sdf[upd_obj] / self.trunc)
        upd = upd_obj | upd_bg | upd_pf
        sel = idx[upd]
        w_old = self.weight[sel]
        self.tsdf[sel] = (self.tsdf[sel] * w_old + val[upd]) / (w_old + 1.0)
        self.weight[sel] = w_old + 1.0

        near = upd_obj & (np.abs(sdf) < self.trunc)
        csel = idx[near]
        cw = self.colour_w[csel]
        col = rgb[v[near], u[near]].astype(np.float32) / 255.0
        self.colour[csel] = (self.colour[csel] * cw[:, None] + col) / (cw[:, None] + 1.0)
        self.colour_w[csel] = cw + 1.0
        self.stats.views += 1
        self.stats.samples += int(np.count_nonzero(depth_object))

    def mesh(self):
        """Marching cubes over the observed voxels → a coloured trimesh."""
        import trimesh
        from skimage import measure

        vol = self.tsdf.reshape(self.dims)
        seen = (self.weight > 0).reshape(self.dims)
        if not np.any(vol[seen] < 0):
            raise ReconError("no view saw the model's surface — it may be outside "
                             "every frame; check its size and the scan plan")
        verts, faces, _normals, _ = measure.marching_cubes(
            vol, level=0.0, spacing=(self.voxel,) * 3, mask=seen,
            gradient_direction="ascent",   # inside is negative: normals point out
            allow_degenerate=False)
        if len(faces) == 0:
            raise ReconError("marching cubes found no surface")
        verts = verts + self.lo
        # Colour: the nearest voxel that was coloured.
        ijk = np.clip(np.rint((verts - self.lo) / self.voxel).astype(int), 0,
                      np.array(self.dims) - 1)
        flat = np.ravel_multi_index(ijk.T, self.dims)
        col = self.colour[flat]
        missing = self.colour_w[flat] <= 0
        col[missing] = 0.5
        rgba = np.column_stack([np.clip(col * 255.0 + 0.5, 0, 255),
                                np.full(len(col), 255)]).astype(np.uint8)
        mesh = trimesh.Trimesh(verts, faces, vertex_colors=rgba, process=True)
        return _drop_crumbs(mesh)


def _drop_crumbs(mesh):
    """Remove floating fragments (fusion noise), keep everything sizeable.

    Components by shared vertices through a sparse graph: trimesh's own
    `split` builds a submesh per fragment and takes minutes on a noisy fusion
    with tens of thousands of them."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    faces = np.asarray(mesh.faces)
    n_v = len(mesh.vertices)
    if len(faces) == 0:
        return mesh
    rows = np.concatenate([faces[:, 0], faces[:, 1], faces[:, 2]])
    cols = np.concatenate([faces[:, 1], faces[:, 2], faces[:, 0]])
    graph = coo_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_v, n_v))
    n_comp, label = connected_components(graph, directed=False)
    if n_comp <= 1:
        return mesh
    face_label = label[faces[:, 0]]
    sizes = np.bincount(face_label, minlength=n_comp)
    keep_label = sizes >= MIN_COMPONENT_FRAC * len(faces)
    if not keep_label.any():
        keep_label[np.argmax(sizes)] = True
    mesh.update_faces(keep_label[face_label])
    mesh.remove_unreferenced_vertices()
    return mesh


def degrade_depth(depth_object: np.ndarray, grazing: np.ndarray,
                  rng: np.random.Generator, stats: FusionStats | None = None) -> np.ndarray:
    """What an MVS depth map looks like next to the truth: noisy, and empty
    where the surface is seen nearly edge-on."""
    d = depth_object.copy()
    has = d > 0
    edge_on = has & (grazing < math.cos(math.radians(MAX_GRAZING_DEG)))
    d[edge_on] = 0.0
    if stats is not None:
        stats.dropped_grazing += int(np.count_nonzero(edge_on))
    keep = d > 0
    d[keep] += (rng.normal(0.0, DEPTH_NOISE_FRAC, int(keep.sum())) * d[keep]).astype(np.float32)
    return d


def clip_below(mesh, z_max: float):
    """The part of the mesh below height ``z_max`` (mm): faces whose lowest
    corner is under it. None when nothing is."""
    faces = np.asarray(mesh.faces)
    if len(faces) == 0:
        return None
    zmin = np.asarray(mesh.vertices)[faces][:, :, 2].min(axis=1)
    keep = zmin <= z_max
    if not keep.any():
        return None
    out = mesh.copy()
    out.update_faces(keep)
    out.remove_unreferenced_vertices()
    return out


def export_mesh(mesh, ply_path, glb_path) -> None:
    """Write the mesh as PLY (mm, +Z up — the scan's world frame, as COLMAP's
    meshes come out) and as GLB (metres, +Y up — glTF's own convention, which
    the web viewer loads like the rig's CAD)."""
    import trimesh

    mesh.export(str(ply_path), file_type="ply")
    export_glb(mesh, glb_path)


def export_glb(mesh, glb_path) -> None:
    """The GLB half of `export_mesh`. Written to a temporary name and moved
    into place, so a viewer polling the file never reads half of it."""
    import trimesh

    gl = mesh.copy()
    v = np.asarray(gl.vertices)
    gl.vertices = np.column_stack([v[:, 0], v[:, 2], -v[:, 1]]) / 1000.0
    scene = trimesh.Scene()
    scene.add_geometry(gl, node_name="VIRTUAL_scan_mesh", geom_name="VIRTUAL_scan_mesh")
    scene.metadata["extras"] = {"orbiter": "VIRTUAL scan mesh - rendered from a CAD model, not from a real capture"}
    glb = trimesh.exchange.gltf.export_glb(scene, include_normals=True)
    tmp = Path(str(glb_path) + ".part")
    tmp.write_bytes(_with_matte_material(glb))
    tmp.replace(glb_path)


def _with_matte_material(glb: bytes) -> bytes:
    """Give the GLB's primitives a non-metallic material.

    trimesh writes vertex colours with no material, and glTF's default
    material is fully metallic: with no environment map three.js draws that
    nearly black. A matte white base lets COLOR_0 show as it was fused."""
    import json
    import struct

    magic, version, _total = struct.unpack_from("<4sII", glb, 0)
    json_len, json_type = struct.unpack_from("<I4s", glb, 12)
    if magic != b"glTF" or json_type != b"JSON":
        return glb
    doc = json.loads(glb[20:20 + json_len])
    rest = glb[20 + json_len:]
    doc["materials"] = [{
        "name": "VIRTUAL_scan",
        "pbrMetallicRoughness": {"baseColorFactor": [1, 1, 1, 1],
                                 "metallicFactor": 0.0, "roughnessFactor": 0.85},
        "doubleSided": True,
    }]
    for mesh in doc.get("meshes", []):
        for prim in mesh.get("primitives", []):
            prim["material"] = 0
    body = json.dumps(doc, separators=(",", ":")).encode()
    body += b" " * (-len(body) % 4)
    out = struct.pack("<I4s", len(body), b"JSON") + body + rest
    return struct.pack("<4sII", magic, version, 12 + len(out)) + out
