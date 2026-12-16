"""Simulated scan, part 1: load a CAD model and render it as the rig's phone would.

Everything here is pure numpy (plus trimesh to read the file): no OpenGL, no
GPU, so it runs wherever the server runs, headless included.

The renderer is a small z-buffer rasteriser. It is not trying to be pretty; it
is trying to produce frames that behave like the real ones downstream:

* **Same camera.** Each frame is drawn through a PINHOLE camera at exactly the
  pose the server would record for a real shot at that (az, el) — the caller
  passes the world→camera rotation and translation that `sfm_export` derives
  from the capture record, so the photos, the manifest and `sfm_priors.json`
  can never disagree.
* **Same scene.** The model stands on the 120 mm platform disc, centred on the
  azimuth axis. The pose frame co-rotates with the platform, so the object and
  the disc are static in it while the camera walks around them — and the room
  light, which is fixed to the room, turns the other way (`light_dir_for`).
* **Something to match.** Plain CAD surfaces are featureless, and neither
  COLMAP nor any other matcher finds anything on them. The surface is given a
  fixed 3D speckle (as if sprayed with scanning spray) so the frames are usable
  by the real COLMAP chain too, not only by the simulated reconstruction.

Each render also returns the depth it drew, split into "object" and "anything"
(object or platform). The simulated reconstruction (`sim_recon`) fuses the
object depth the way an MVS step would fuse its depth maps.
"""

from __future__ import annotations

import io
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

#: File types `load_model` accepts — the ones trimesh reads without plugins.
MODEL_EXTENSIONS = (".stl", ".obj", ".glb", ".gltf", ".ply", ".off")

#: Unit → millimetres. glTF is metres by its spec; STL/OBJ/PLY carry no unit,
#: and CAD tools nearly always export them in mm.
UNIT_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "in": 25.4}

#: In "auto" units, a model whose largest side lands outside this range (mm)
#: is assumed to be in some other unit and is fitted to `AUTO_FIT_MM` instead.
AUTO_RANGE_MM = (5.0, 400.0)
AUTO_FIT_MM = 100.0

#: Refuse models larger than this; the rasteriser is numpy, not a GPU.
MAX_FACES = 2_000_000

#: Albedo for a model without colours (a light grey-blue "primer").
DEFAULT_ALBEDO = np.array([0.74, 0.76, 0.80], dtype=np.float32)
#: Albedo of the platform disc.
PLATFORM_ALBEDO = np.array([0.30, 0.31, 0.33], dtype=np.float32)
#: The platform insert, as the v2 CAD draws it (`BasePlatformInsert Taper`).
PLATFORM_RADIUS_MM = 60.0
PLATFORM_THICKNESS_MM = 12.0

#: Candidate pixels rasterised per numpy batch (memory bound, ~200 MB peak).
_RASTER_BATCH = 3_000_000


class ModelError(ValueError):
    """The uploaded file is not a model this module can use. The message is
    shown to the operator as is."""


@dataclass
class SimModel:
    """The uploaded model, placed in the scan's world frame (mm, +Z up),
    standing on the platform and centred on the azimuth axis."""

    vertices: np.ndarray            # (n, 3) float64, mm, world frame
    faces: np.ndarray               # (m, 3) int64
    corner_normals: np.ndarray      # (m, 3, 3) float32, crease-aware
    corner_albedo: np.ndarray       # (m, 3, 3) float32, 0..1
    had_colours: bool
    scale_to_mm: float              # file units → mm, as applied
    units: str                      # what `scale_to_mm` was chosen from
    up_axis: str                    # "z" or "y" (the file's up axis)
    size_mm: tuple[float, float, float]
    notes: list[str] = field(default_factory=list)

    @property
    def bounds(self) -> np.ndarray:
        return np.array([self.vertices.min(axis=0), self.vertices.max(axis=0)])


# ── loading ──────────────────────────────────────────────────────────────


def _colours_of(mesh) -> np.ndarray | None:
    """Per-vertex RGB (0..1) of a trimesh mesh, or None when it has none worth
    keeping (trimesh hands every uncoloured mesh the same default grey)."""
    try:
        visual = mesh.visual
        if getattr(visual, "kind", None) is None:
            return None
        colour = visual.to_color() if visual.kind == "texture" else visual
        vc = np.asarray(colour.vertex_colors, dtype=np.float32)[:, :3] / 255.0
    except Exception:  # noqa: BLE001 — a model without usable colours is fine
        return None
    if len(vc) != len(mesh.vertices) or vc.size == 0:
        return None
    if float(np.ptp(vc, axis=0).max()) < 1e-3:
        # One flat colour. Keep it unless it is trimesh's own default grey.
        if np.allclose(vc[0], 102 / 255.0, atol=2 / 255.0):
            return None
    return vc


def _read_file(path: Path, ext: str):
    import trimesh

    try:
        loaded = trimesh.load(str(path), file_type=ext.lstrip("."), force="scene",
                              process=False)
    except Exception as exc:  # noqa: BLE001 — every parser failure looks different
        raise ModelError(f"could not read the {ext} file: {exc}") from exc

    parts: list[tuple[np.ndarray, np.ndarray, np.ndarray | None]] = []
    for node in loaded.graph.nodes_geometry:
        transform, geom_name = loaded.graph[node]
        geom = loaded.geometry.get(geom_name)
        if not isinstance(geom, trimesh.Trimesh) or len(geom.faces) == 0:
            continue
        verts = np.asarray(geom.vertices, dtype=np.float64)
        verts = verts @ np.asarray(transform)[:3, :3].T + np.asarray(transform)[:3, 3]
        parts.append((verts, np.asarray(geom.faces, dtype=np.int64), _colours_of(geom)))
    if not parts:
        raise ModelError("the file holds no triangle mesh (a point cloud or an "
                         "empty scene cannot be rendered)")

    any_colour = any(c is not None for _, _, c in parts)
    verts_all, faces_all, cols_all = [], [], []
    offset = 0
    for verts, faces, cols in parts:
        verts_all.append(verts)
        faces_all.append(faces + offset)
        if any_colour:
            cols_all.append(cols if cols is not None
                            else np.tile(DEFAULT_ALBEDO, (len(verts), 1)))
        offset += len(verts)
    return (np.concatenate(verts_all), np.concatenate(faces_all),
            np.concatenate(cols_all) if any_colour else None)


def _corner_normals(verts: np.ndarray, faces: np.ndarray,
                    crease_deg: float = 35.0) -> np.ndarray:
    """Per-corner normals that are smooth across a tessellated curve and sharp
    across a CAD edge: each corner averages the normals of the faces around its
    vertex that bend less than `crease_deg` from its own face."""
    import trimesh

    mesh = trimesh.Trimesh(verts, faces, process=False)
    face_n = np.asarray(mesh.face_normals, dtype=np.float64)
    smooth = trimesh.graph.smooth_shade(mesh, angle=math.radians(crease_deg))
    sv = np.asarray(smooth.vertices)[np.asarray(smooth.faces)]
    if smooth.faces.shape == faces.shape and np.allclose(sv, verts[faces], atol=1e-6):
        normals = np.asarray(smooth.vertex_normals)[np.asarray(smooth.faces)]
    else:   # face order changed under us: fall back to flat shading
        normals = np.repeat(face_n[:, None, :], 3, axis=1)
    return normals.astype(np.float32)


def load_model(path: str | Path, *, units: str = "auto", fit_mm: float | None = None,
               up_axis: str = "auto", platform_top_z: float = 0.0) -> SimModel:
    """Read a model file and place it on the platform.

    * ``units`` — ``auto``, ``mm``, ``cm``, ``m`` or ``in``. ``auto`` takes
      metres for glTF/GLB (the format's own unit) and mm for everything else,
      then fits the model to `AUTO_FIT_MM` if the result is implausibly small
      or large for a 120 mm platform.
    * ``fit_mm`` — scale so the largest side is this long (overrides units).
    * ``up_axis`` — ``auto`` (Y for glTF/GLB/OBJ, Z for STL/PLY/OFF), ``y`` or ``z``.
    """
    path = Path(path)
    ext = path.suffix.lower()
    if ext not in MODEL_EXTENSIONS:
        raise ModelError(f"{ext or 'no extension'} is not a model type this accepts "
                         f"({', '.join(MODEL_EXTENSIONS)})")
    verts, faces, colours = _read_file(path, ext)
    if len(faces) > MAX_FACES:
        raise ModelError(f"the model has {len(faces):,} triangles; the simulated scan "
                         f"takes at most {MAX_FACES:,}. Decimate it first.")
    if not np.all(np.isfinite(verts)):
        raise ModelError("the model has vertices that are not finite numbers")

    notes: list[str] = []
    if up_axis == "auto":
        up_axis = "y" if ext in (".glb", ".gltf", ".obj") else "z"
    if up_axis not in ("y", "z"):
        raise ModelError(f"up axis must be y or z, not {up_axis!r}")
    if up_axis == "y":      # Y-up → the scan's Z-up: (x, y, z) → (x, -z, y)
        verts = np.column_stack([verts[:, 0], -verts[:, 2], verts[:, 1]])

    size = np.ptp(verts, axis=0)
    largest = float(size.max())
    if largest <= 0:
        raise ModelError("the model is flat or a single point")
    if fit_mm is not None:
        if not (fit_mm > 0 and math.isfinite(fit_mm)):
            raise ModelError("fit size must be a positive number of mm")
        scale, units_used = fit_mm / largest, f"fitted to {fit_mm:g} mm"
    elif units == "auto":
        scale = UNIT_MM["m" if ext in (".glb", ".gltf") else "mm"]
        units_used = "m (glTF)" if scale == 1000.0 else "mm"
        lo, hi = AUTO_RANGE_MM
        if not (lo <= largest * scale <= hi):
            notes.append(f"read as {units_used} the model would be {largest * scale:.3g} mm "
                         f"across; fitted to {AUTO_FIT_MM:g} mm instead — set the units "
                         "if that is wrong")
            scale, units_used = AUTO_FIT_MM / largest, f"fitted to {AUTO_FIT_MM:g} mm (auto)"
    elif units in UNIT_MM:
        scale, units_used = UNIT_MM[units], units
    else:
        raise ModelError(f"unknown units {units!r} (auto, {', '.join(UNIT_MM)})")
    verts = verts * scale

    # Stand it on the platform, centred on the azimuth axis.
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    verts = verts - np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2] - platform_top_z])
    size_mm = tuple(float(v) for v in np.ptp(verts, axis=0))
    footprint = math.hypot(size_mm[0], size_mm[1]) / 2
    if footprint > PLATFORM_RADIUS_MM * 1.5:
        notes.append(f"the model is {max(size_mm[:2]):.0f} mm wide, much wider than the "
                     f"{2 * PLATFORM_RADIUS_MM:.0f} mm platform; parts may leave the frame")

    albedo = (np.tile(DEFAULT_ALBEDO, (len(verts), 1)) if colours is None
              else np.clip(colours, 0.0, 1.0).astype(np.float32))
    return SimModel(
        vertices=verts,
        faces=faces,
        corner_normals=_corner_normals(verts, faces),
        corner_albedo=albedo[faces],
        had_colours=colours is not None,
        scale_to_mm=float(scale),
        units=units_used,
        up_axis=up_axis,
        size_mm=size_mm,
        notes=notes,
    )


# ── the scene: model + platform ──────────────────────────────────────────


def _platform_mesh(top_z: float, segments: int = 96) -> tuple[np.ndarray, np.ndarray]:
    """A closed cylinder (the platform insert): top cap, side, bottom cap."""
    ang = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    ring = np.column_stack([np.cos(ang), np.sin(ang)]) * PLATFORM_RADIUS_MM
    bot_z = top_z - PLATFORM_THICKNESS_MM
    top = np.column_stack([ring, np.full(segments, top_z)])
    bot = np.column_stack([ring, np.full(segments, bot_z)])
    verts = np.vstack([top, bot, [[0, 0, top_z]], [[0, 0, bot_z]]])
    ct, cb = 2 * segments, 2 * segments + 1
    i = np.arange(segments)
    j = (i + 1) % segments
    faces = np.vstack([
        np.column_stack([np.full(segments, ct), i, j]),                    # top
        np.column_stack([i, i + segments, j]),                             # side
        np.column_stack([j, i + segments, j + segments]),
        np.column_stack([np.full(segments, cb), j + segments, i + segments]),  # bottom
    ])
    return verts, faces


@dataclass
class BoardTexture:
    """A printed board lying flat in the scene (the ChArUco board the model
    stands on), drawn from its own image instead of a per-vertex albedo.

    ``image`` is the board image as OpenCV generates it: row 0 is the board's
    far (+Y) edge and column 0 its −X edge, so the board looks the right way
    round from above. ``x0``/``y1`` are the world position of that top-left
    corner, ``px_per_mm`` the print resolution, ``z`` the board's top."""

    image: np.ndarray          # (H, W) float32, 0..1
    x0: float
    y1: float
    px_per_mm: float
    z: float

    @property
    def size_mm(self) -> tuple[float, float]:
        h, w = self.image.shape
        return w / self.px_per_mm, h / self.px_per_mm

    def mesh(self) -> tuple[np.ndarray, np.ndarray]:
        sx, sy = self.size_mm
        x1, y0 = self.x0 + sx, self.y1 - sy
        verts = np.array([[self.x0, y0, self.z], [x1, y0, self.z],
                          [x1, self.y1, self.z], [self.x0, self.y1, self.z]])
        return verts, np.array([[0, 1, 2], [0, 2, 3]])

    def sample(self, xy: np.ndarray) -> np.ndarray:
        h, w = self.image.shape
        col = np.clip(((xy[:, 0] - self.x0) * self.px_per_mm).astype(np.int64), 0, w - 1)
        row = np.clip(((self.y1 - xy[:, 1]) * self.px_per_mm).astype(np.int64), 0, h - 1)
        return self.image[row, col]


def _flat_normals(corners: np.ndarray) -> np.ndarray:
    n = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return np.repeat(n[:, None, :], 3, axis=1).astype(np.float32)


@dataclass
class Scene:
    """Triangle soup for the rasteriser: object faces first, then the platform,
    then (optionally) the board."""

    corners: np.ndarray        # (m, 3, 3) world positions of each face's corners
    normals: np.ndarray        # (m, 3, 3)
    albedo: np.ndarray         # (m, 3, 3)
    n_object: int              # faces [0, n_object) belong to the model
    board: BoardTexture | None = None
    board_face0: int = -1      # faces [board_face0, m) are the board

    @classmethod
    def build(cls, model: SimModel, platform_top_z: float,
              board: BoardTexture | None = None) -> "Scene":
        pv, pf = _platform_mesh(platform_top_z)
        p_corners = pv[pf]
        corners = [model.vertices[model.faces], p_corners]
        normals = [model.corner_normals, _flat_normals(p_corners)]
        albedo = [model.corner_albedo, np.tile(PLATFORM_ALBEDO, (len(pf), 3, 1))]
        board_face0 = -1
        if board is not None:
            bv, bf = board.mesh()
            b_corners = bv[bf]
            board_face0 = sum(len(c) for c in corners)
            corners.append(b_corners)
            normals.append(_flat_normals(b_corners))
            albedo.append(np.ones((len(bf), 3, 3), dtype=np.float32))
        return cls(
            corners=np.concatenate(corners),
            normals=np.concatenate(normals),
            albedo=np.concatenate(albedo),
            n_object=len(model.faces),
            board=board,
            board_face0=board_face0,
        )


# ── camera ───────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def as_dict(self) -> dict:
        return {"model": "PINHOLE", "width": self.width, "height": self.height,
                "fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy}


def light_dir_for(az_deg: float) -> np.ndarray:
    """The room's key light, expressed in the platform frame at this azimuth.

    The light hangs in the room, up and to one side of the camera; the poses
    live in the platform frame, which turns with the object, so seen from
    there the light turns with the camera."""
    a = math.radians(az_deg)
    room = np.array([0.55, 0.45, 0.70])
    c, s = math.cos(a), math.sin(a)
    d = np.array([c * room[0] - s * room[1], s * room[0] + c * room[1], room[2]])
    return d / np.linalg.norm(d)


# ── rasteriser ───────────────────────────────────────────────────────────


@dataclass
class Frame:
    """One rendered view."""

    rgb: np.ndarray            # (h, w, 3) uint8
    depth_object: np.ndarray   # (h, w) float32, camera-z mm; 0 where no object
    depth_any: np.ndarray      # (h, w) float32, object or platform; 0 = background
    grazing: np.ndarray        # (h, w) float32, |cos| between normal and view ray


def _rasterise(corners_cam: np.ndarray, k: Intrinsics, near: float = 1.0):
    """Z-buffer the triangles. Returns (face index map, perspective-correct
    barycentrics, depth), each per pixel; face -1 where nothing was drawn."""
    w, h = k.width, k.height
    zbuf = np.full(w * h, np.inf, dtype=np.float32)
    fbuf = np.full(w * h, -1, dtype=np.int64)
    bbuf = np.zeros((w * h, 3), dtype=np.float32)

    z = corners_cam[:, :, 2]
    ok = np.all(z > near, axis=1)
    idx_faces = np.nonzero(ok)[0]
    if idx_faces.size == 0:
        return fbuf.reshape(h, w), bbuf.reshape(h, w, 3), zbuf.reshape(h, w)
    cc = corners_cam[idx_faces]
    zc = cc[:, :, 2]
    u = k.fx * cc[:, :, 0] / zc + k.cx
    v = k.fy * cc[:, :, 1] / zc + k.cy

    area = (u[:, 1] - u[:, 0]) * (v[:, 2] - v[:, 0]) - (u[:, 2] - u[:, 0]) * (v[:, 1] - v[:, 0])
    # COLMAP's pixel convention (the one `sfm_priors.json` is read in): pixel
    # (i, j) covers [i, i+1) x [j, j+1) and is sampled at its centre (i+.5, j+.5).
    x0 = np.clip(np.ceil(u.min(axis=1) - 0.5), 0, w).astype(np.int64)
    x1 = np.clip(np.floor(u.max(axis=1) - 0.5), -1, w - 1).astype(np.int64)
    y0 = np.clip(np.ceil(v.min(axis=1) - 0.5), 0, h).astype(np.int64)
    y1 = np.clip(np.floor(v.max(axis=1) - 0.5), -1, h - 1).astype(np.int64)
    nx = np.maximum(x1 - x0 + 1, 0)
    ny = np.maximum(y1 - y0 + 1, 0)
    count = nx * ny
    keep = (count > 0) & (np.abs(area) > 1e-12)
    if not np.any(keep):
        return fbuf.reshape(h, w), bbuf.reshape(h, w, 3), zbuf.reshape(h, w)
    sel = np.nonzero(keep)[0]
    idx_faces, u, v, zc, area = idx_faces[sel], u[sel], v[sel], zc[sel], area[sel]
    y0, ny = y0[sel], ny[sel]

    # Scanline spans, not bounding boxes: CAD exports are full of long thin
    # triangles whose boxes are mostly empty (7.5 M candidates for 46 k
    # covered pixels on a printed part). Per (triangle, row) the row's centre
    # line is cut with the three edges; only that x-span is tested.
    row_tri = np.repeat(np.arange(len(ny)), ny)
    row_y = y0[row_tri] + (np.arange(int(ny.sum())) - np.repeat(np.cumsum(ny) - ny, ny))
    yc = row_y + 0.5
    ur, vr = u[row_tri], v[row_tri]
    xl = np.full(len(row_tri), np.inf)
    xr = np.full(len(row_tri), -np.inf)
    for a, b in ((0, 1), (1, 2), (2, 0)):
        va, vb, ua, ub = vr[:, a], vr[:, b], ur[:, a], ur[:, b]
        lo, hi = np.minimum(va, vb), np.maximum(va, vb)
        crosses = (yc >= lo) & (yc <= hi) & (hi > lo)
        tt = np.where(crosses, (yc - va) / np.where(hi > lo, vb - va, 1.0), 0.0)
        xx = ua + tt * (ub - ua)
        xl = np.where(crosses, np.minimum(xl, xx), xl)
        xr = np.where(crosses, np.maximum(xr, xx), xr)
    # One pixel of slack each side; the barycentric test below is exact.
    sx0 = np.clip(np.ceil(np.where(np.isfinite(xl), xl, 0) - 1.5), 0, w).astype(np.int64)
    sx1 = np.clip(np.floor(np.where(np.isfinite(xr), xr, -2) + 0.5), -1, w - 1).astype(np.int64)
    nx = np.maximum(sx1 - sx0 + 1, 0)
    live = nx > 0
    row_tri, row_y, sx0, nx = row_tri[live], row_y[live], sx0[live], nx[live]
    count = nx

    ends = np.cumsum(count)
    start = 0
    while start < len(count):
        base = ends[start - 1] if start else 0
        stop = int(np.searchsorted(ends, base + _RASTER_BATCH, side="right"))
        stop = max(stop, start + 1)
        t = slice(start, stop)
        cnt = count[t]
        span = np.repeat(np.arange(start, stop), cnt)
        first = np.repeat(np.cumsum(cnt) - cnt, cnt)
        off = np.arange(int(cnt.sum())) - first
        tri = row_tri[span]
        px = sx0[span] + off
        py = row_y[span]
        uu, vv = u[tri], v[tri]
        pxf, pyf = px + 0.5, py + 0.5
        w0 = ((uu[:, 1] - pxf) * (vv[:, 2] - pyf) - (uu[:, 2] - pxf) * (vv[:, 1] - pyf)) / area[tri]
        w1 = ((uu[:, 2] - pxf) * (vv[:, 0] - pyf) - (uu[:, 0] - pxf) * (vv[:, 2] - pyf)) / area[tri]
        w2 = 1.0 - w0 - w1
        eps = -1e-7
        inside = (w0 >= eps) & (w1 >= eps) & (w2 >= eps)
        if np.any(inside):
            tri, px, py = tri[inside], px[inside], py[inside]
            w0, w1, w2 = w0[inside], w1[inside], w2[inside]
            zz = zc[tri]
            inv = w0 / zz[:, 0] + w1 / zz[:, 1] + w2 / zz[:, 2]
            depth = (1.0 / inv).astype(np.float32)
            pix = py * w + px
            order = np.lexsort((depth, pix))
            ps = pix[order]
            head = np.ones(len(ps), dtype=bool)
            head[1:] = ps[1:] != ps[:-1]
            win = order[head]
            pix_w, d_w = pix[win], depth[win]
            better = d_w < zbuf[pix_w]
            win, pix_w, d_w = win[better], pix_w[better], d_w[better]
            zbuf[pix_w] = d_w
            fbuf[pix_w] = idx_faces[tri[win]]
            bary = np.column_stack([w0[win] / zz[win, 0], w1[win] / zz[win, 1],
                                    w2[win] / zz[win, 2]]) / inv[win, None]
            bbuf[pix_w] = bary.astype(np.float32)
        start = stop
    return fbuf.reshape(h, w), bbuf.reshape(h, w, 3), zbuf.reshape(h, w)


def _hash3(ix: np.ndarray, iy: np.ndarray, iz: np.ndarray, seed: int) -> np.ndarray:
    """A deterministic 0..1 value per integer lattice point."""
    hsh = (ix.astype(np.int64) * 73856093) ^ (iy.astype(np.int64) * 19349663) \
        ^ (iz.astype(np.int64) * 83492791) ^ (seed * 2654435761)
    hsh = (hsh ^ (hsh >> 13)) * 1274126177
    hsh = hsh ^ (hsh >> 16)
    return (hsh & 0xFFFF).astype(np.float32) / 65535.0


def _value_noise(p: np.ndarray, cell: float, seed: int) -> np.ndarray:
    """Trilinear value noise of 3D points `p` (mm) on a lattice of `cell` mm."""
    q = p / cell
    i = np.floor(q)
    f = (q - i).astype(np.float32)
    f = f * f * (3 - 2 * f)
    ix, iy, iz = (i[:, a].astype(np.int64) for a in range(3))
    out = np.zeros(len(p), dtype=np.float32)
    for dx in (0, 1):
        wx = f[:, 0] if dx else 1 - f[:, 0]
        for dy in (0, 1):
            wy = f[:, 1] if dy else 1 - f[:, 1]
            for dz in (0, 1):
                wz = f[:, 2] if dz else 1 - f[:, 2]
                out += wx * wy * wz * _hash3(ix + dx, iy + dy, iz + dz, seed)
    return out


def speckle(points_mm: np.ndarray) -> np.ndarray:
    """The fixed surface pattern: 0.55..1 multiplier on the albedo."""
    n = 0.6 * _value_noise(points_mm, 0.9, 1) + 0.4 * _value_noise(points_mm, 3.1, 2)
    n = np.clip((n - 0.5) * 2.2 + 0.5, 0.0, 1.0)
    return 0.55 + 0.45 * n


def _background(k: Intrinsics) -> np.ndarray:
    """A plain studio backdrop: a soft vertical gradient, no features."""
    rows = np.linspace(0.0, 1.0, k.height, dtype=np.float32)[:, None]
    top, bottom = np.array([0.20, 0.21, 0.23]), np.array([0.11, 0.115, 0.125])
    grad = top + (bottom - top) * rows[..., None]
    return np.broadcast_to(grad, (k.height, k.width, 3)).astype(np.float32)


def render(scene: Scene, R_w2c: np.ndarray, t_w2c: np.ndarray, k: Intrinsics,
           light_dir: np.ndarray, *, rng: np.random.Generator | None = None) -> Frame:
    """Draw one view through an OpenCV camera (+Z forward, +Y down)."""
    R = np.asarray(R_w2c, dtype=np.float64)
    t = np.asarray(t_w2c, dtype=np.float64).reshape(3)
    corners_cam = scene.corners @ R.T + t
    face, bary, zbuf = _rasterise(corners_cam, k)

    img = _background(k).copy()
    hit = face >= 0
    f = face[hit]
    b = bary[hit]
    pos = np.einsum("nk,nkd->nd", b, scene.corners[f])
    nrm = np.einsum("nk,nkd->nd", b, scene.normals[f].astype(np.float64))
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    alb = np.einsum("nk,nkd->nd", b, scene.albedo[f].astype(np.float64))

    cam_centre = -R.T @ t
    view = cam_centre - pos
    view /= np.maximum(np.linalg.norm(view, axis=1, keepdims=True), 1e-12)
    facing = np.sum(nrm * view, axis=1)
    nrm[facing < 0] *= -1.0          # two-sided: CAD winding is not to be trusted
    cos_view = np.abs(facing)

    diffuse = np.clip(nrm @ light_dir, 0.0, 1.0)
    fill = np.clip(np.sum(nrm * view, axis=1), 0.0, 1.0)   # a soft light at the lens
    half = light_dir[None, :] + view
    half /= np.maximum(np.linalg.norm(half, axis=1, keepdims=True), 1e-12)
    spec = np.clip(np.sum(nrm * half, axis=1), 0.0, 1.0) ** 32
    shade = 0.18 + 0.62 * diffuse + 0.30 * fill
    texture = speckle(pos)
    if scene.board is not None:
        # Printed paper: the board's own image, no spray speckle (it would
        # smear the markers), a little off pure black and white.
        on_board = f >= scene.board_face0
        texture[on_board] = 1.0
        alb[on_board] = (0.06 + 0.86 * scene.board.sample(pos[on_board]))[:, None]
    colour = alb * texture[:, None] * shade[:, None] + 0.12 * spec[:, None]
    img[hit] = colour.astype(np.float32)

    if rng is not None:   # sensor noise, so no two frames are bit-identical
        img += rng.normal(0.0, 0.006, img.shape).astype(np.float32)
    rgb = (np.clip(img, 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8)

    depth_any = np.where(hit, zbuf, 0.0).astype(np.float32)
    is_obj = hit & (face < scene.n_object)
    depth_obj = np.where(is_obj, zbuf, 0.0).astype(np.float32)
    grazing = np.zeros(face.shape, dtype=np.float32)
    grazing[hit] = cos_view.astype(np.float32)
    return Frame(rgb=rgb, depth_object=depth_obj, depth_any=depth_any, grazing=grazing)


#: EXIF ImageDescription stamped into every simulated photo, so a frame that
#: leaves its scan folder still says what it is.
SIMULATED_EXIF_TEXT = "ORBITER SIMULATED SCAN - rendered from a CAD model, not a photograph"


def encode_jpeg(rgb: np.ndarray, quality: int = 92) -> bytes:
    """JPEG bytes with the simulated-scan marker in EXIF (ImageDescription,
    Software). `camera_adapter.process_capture` keeps EXIF on the native preset."""
    from PIL import Image

    im = Image.fromarray(rgb, "RGB")
    exif = Image.Exif()
    exif[0x010E] = SIMULATED_EXIF_TEXT       # ImageDescription
    exif[0x0131] = "orbiter-server sim_scan"  # Software
    exif[0x010F] = "SIMULATED"                # Make
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=quality, exif=exif.tobytes())
    return buf.getvalue()
