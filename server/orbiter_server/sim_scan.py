"""Simulated scan: an uploaded CAD model, scanned without the rig.

For demos and for working on the pipeline while the motors and encoders are not
there. The upload goes through the steps a real machine scan does, with the
rig and the phone swapped for a renderer:

1. **Plan.** The scan path comes from the current Motion planner
   (`geom.scan_path.plan_scan_path`), the same rings and azimuth steps
   `scan_task.start_scan` would drive.
2. **Pose.** Every point's camera pose comes from `geom.pose.camera_pose_at`
   with the rig's current geometry (`scan_task._geom_params`: the calibrated
   mount when there is one, the tape-measure model otherwise). With ``aim``
   on (the default) the camera stays where the rig puts it but turns to face
   the model, as an operator would aim the phone; the pose recorded is the one
   the frame was rendered from either way.
3. **Shoot.** The model is rendered from that pose (`sim_render`) and stored
   through `storage.save_capture_with_thumb`, the same call a real shot goes
   through: captures pool, thumbnails, `meta.json`, manifest.
4. **Export.** `sfm_priors.json` and `photos/` are written as Library →
   Export SfM priors would, so the session can also be fed to the real COLMAP
   chain (`colmap/run_colmap_session.sh`).
5. **Reconstruct.** The rendered depth, degraded like MVS depth maps, is fused
   into a mesh (`sim_recon`).

**Nothing produced here can pass for a real scan.** The manifest carries a
``simulation`` block (``"virtual": true``) and the ``virtual`` tag, every
capture is ``simulated: true``, every JPEG says VIRTUAL SCAN in its EXIF,
`sfm_priors.json` says ``"virtual": true``, the files are named
``VIRTUAL_*`` next to a ``README_VIRTUAL.txt``, and the Library shows a
VIRTUAL badge. (The UI calls these scans *virtual*; the code and the JSON
keys still say ``simulation``/``simulated`` so scans saved before the rename
keep loading.)
"""

from __future__ import annotations

import asyncio
import json
import logging
import re
import secrets
import shutil
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

import numpy as np
from scipy.spatial.transform import Rotation

import sim_recon
import sim_render
import storage
from config import settings
from geom.pose import _level_camera_quat, camera_pose_at
from geom.scan_path import plan_scan_path
from models import (
    Capture,
    CaptureMeta,
    CreateScanReq,
    EncoderZero,
    Geometry,
    MotionPlan,
    ScanParams,
    ScanPathPoint,
    Vec3,
)

log = logging.getLogger("orbiter.sim")

#: The simulated phone: the uncalibrated IP Webcam guess `sfm_export` uses
#: (fx 1500 at 1920 px wide), at 1280×720 so a sweep renders in about a minute.
SIM_INTRINSICS = sim_render.Intrinsics(width=1280, height=720, fx=1000.0, fy=1000.0,
                                       cx=640.0, cy=360.0)
#: Stored with the native preset: no rotation, so the rendered pixels and the
#: stored pixels are the same frame (`quat_frame = "stored"`).
SIM_PRESET = "native"
#: Upload cap — a model this large would not render in any sensible time anyway.
MAX_UPLOAD_BYTES = 200 * 1024 * 1024

#: The guided demo's default pace: about 4.5 minutes from start to 100 %.
GUIDED_PACE_S = 270.0
MAX_PACE_S = 900.0
#: The ChArUco board the model stands on (printed paper on card, mm).
BOARD_THICKNESS_MM = 0.8
BOARD_MARGIN_MM = 12.0
BOARD_PX_PER_MM = 4.0
#: Views of the model on the board taken before the scan proper.
BOARD_VIEWS = 12
#: Share of the progress bar each phase takes in a guided run.
_W_BOARD, _W_SCAN = 0.20, 0.75

SIM_DIR = "virtual"
#: Where scans made before the rename to "virtual" keep their outputs.
LEGACY_SIM_DIR = "simulated"
BOARD_DIR = "board"
MESH_PLY = "VIRTUAL_mesh.ply"
MESH_GLB = "VIRTUAL_mesh.glb"
REPORT = "VIRTUAL_report.json"
#: The mesh so far, rewritten every few shots of a guided run.
PROGRESS_GLB = "VIRTUAL_progress.glb"
#: Seconds between progress meshes shown in a guided run.
PROGRESS_EVERY_S = 2.0
#: Seconds between re-meshing the fused volume (a marching-cubes pass); the
#: progress meshes in between re-cut the last one.
REMESH_EVERY_S = 6.0
README = "README_VIRTUAL.txt"
#: The same files in scans made before the rename.
LEGACY_NAMES = {MESH_PLY: "SIMULATED_mesh.ply", MESH_GLB: "SIMULATED_mesh.glb",
                REPORT: "SIMULATED_report.json", README: "README_SIMULATED.txt"}
WARNING = "VIRTUAL SCAN - rendered from a CAD model; not a real capture"

_README_TEXT = """\
VIRTUAL SCAN - NOT A REAL CAPTURE
=================================

Everything in this scan was produced by Orbiter's virtual scan from an
uploaded CAD model ({source}). No motor moved, no encoder was read and no
photograph was taken:

* the photos are renders of the model, from the camera poses the rig would
  use for the scan plan (EXIF ImageDescription says VIRTUAL SCAN);
* the poses are exact by construction, so they say nothing about the rig's
  real accuracy;
* in a guided demo the ChArUco board, and the views of the model on it,
  are renders too; the measured size comes from the renderer's depth;
* {mesh_ply} / {mesh_glb} were fused from the renderer's own depth (with
  added noise), not reconstructed from the photographs by COLMAP.

Use it for demos and for testing the software. Do not use it to judge the
scanner, and do not mix it with real scans.
"""


class SimRefused(ValueError):
    """A request the operator can fix (bad file, bad option, busy)."""


@dataclass
class SimOptions:
    units: str = "auto"
    fit_mm: float | None = None
    up_axis: str = "auto"
    aim: bool = True
    #: Stand the model on a rendered ChArUco board and start with board views
    #: (located by real ChArUco detection, used to measure the model).
    board: bool = False
    #: Spread the run over about this many seconds (the guided demo), so each
    #: frame has a slot long enough to move the rig by hand. None: flat out.
    pace_s: float | None = None


@dataclass
class SimJob:
    job_id: str
    source_name: str
    options: dict[str, Any]
    status: str = "queued"          # queued | running | done | failed
    stage: str = "queued"
    done: int = 0
    total: int = 0
    scan_id: str | None = None
    error: str | None = None
    warnings: list[str] = field(default_factory=list)
    started: str = ""
    finished: str | None = None
    #: 0..100, from the frames actually processed (and the pace, if any).
    progress: float = 0.0
    #: "board" | "scan" | "finish" while running.
    phase: str = "queued"
    #: The rig position the current frame is for: kind, index, count, az_deg,
    #: el_deg, ring, rings. The guided UI turns it into "rotate to …" prompts.
    current: dict[str, Any] | None = None
    #: URL (under the API) of the newest rendered frame.
    latest_frame: str | None = None
    #: URL (under the API) of the mesh built so far, guided runs only; it
    #: changes (``?v=N``) each time a newer one is written.
    preview_mesh: str | None = None
    #: Seconds left on the pace (guided runs only).
    eta_s: float | None = None
    pace_s: float | None = None
    #: Board phase results: detections, pose error, measured dimensions.
    board: dict[str, Any] | None = None
    cancel_requested: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


_jobs: dict[str, SimJob] = {}
_jobs_lock = threading.Lock()


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def scan_output_dir(scan_id: str) -> Path:
    """A virtual scan's output folder (the pre-rename one if that is what it has)."""
    base = settings.scans_dir / scan_id
    legacy = base / LEGACY_SIM_DIR
    return legacy if legacy.is_dir() and not (base / SIM_DIR).is_dir() else base / SIM_DIR


def output_file(scan_id: str, name: str) -> Path:
    """One of a virtual scan's files, under its current or pre-rename name."""
    d = scan_output_dir(scan_id)
    p = d / name
    if not p.is_file() and name in LEGACY_NAMES:
        p = d / LEGACY_NAMES[name]
    return p


def get_job(job_id: str) -> SimJob | None:
    with _jobs_lock:
        return _jobs.get(job_id)


def list_jobs() -> list[SimJob]:
    with _jobs_lock:
        return sorted(_jobs.values(), key=lambda j: j.started, reverse=True)


def busy() -> SimJob | None:
    with _jobs_lock:
        return next((j for j in _jobs.values() if j.status in ("queued", "running")), None)


def safe_name(filename: str) -> str:
    """The upload's name, reduced to something safe to put on disk."""
    base = Path(filename or "model").name
    stem, ext = Path(base).stem, Path(base).suffix.lower()
    stem = re.sub(r"[^A-Za-z0-9._-]+", "_", stem).strip("._") or "model"
    return f"{stem[:80]}{ext}"


# ── geometry helpers ─────────────────────────────────────────────────────


def platform_top_z() -> float:
    """Top of the platform insert in the pose frame (mm). The pose frame's
    origin is the AZ/EL axis crossing; the CAD says where the insert's top is."""
    try:
        import scene_graph
        from geom.rig_model import load_rig

        rig = load_rig()
        top = rig.part_top_centre(scene_graph._PLATFORM_PART)
        el = rig.node_origin(scene_graph._EL_ROTOR)
        if top is not None and el is not None:
            return float(top[2] - el[2])
    except Exception:  # noqa: BLE001 — no GLB: fall back to the v2 numbers
        log.warning("rig CAD unavailable; using the v2 platform height", exc_info=True)
    return 118.64 - 127.18


def _w2c(camera_xyz: tuple[float, float, float], quat_xyzw) -> tuple[np.ndarray, np.ndarray]:
    """World→OpenCV-camera rotation and translation from a capture record —
    the conversion `sfm_export` applies, so render and priors agree."""
    from sfm_export import _three_object_quat_to_world_R

    R_c2w = _three_object_quat_to_world_R(list(quat_xyzw))
    R = R_c2w.T
    return R, -R @ np.asarray(camera_xyz, dtype=float)


class _Pacer:
    """Spreads a run over ``total_s`` seconds. Each unit of work owns a slot
    on the progress bar; `finish(frac)` waits until that slot's time is up.
    Progress only moves when a frame has really been processed, so slow
    hardware simply runs late instead of showing a number that is not true."""

    def __init__(self, job: SimJob, total_s: float | None):
        self.job = job
        self.total = total_s
        self.t0 = time.monotonic()
        #: Called about every 0.25 s while waiting out a slot.
        self.on_tick: Callable[[], None] | None = None

    def _check(self) -> None:
        if self.job.cancel_requested:
            raise SimRefused("stopped by the operator")

    def _eta(self) -> None:
        if self.total:
            self.job.eta_s = round(max(0.0, self.t0 + self.total - time.monotonic()), 1)

    def finish(self, frac: float) -> None:
        """The unit of work ending at ``frac`` is processed: wait out its slot.
        While waiting the bar creeps from the last slot's end towards this
        one's, which it reaches when the slot is up (never before the frame
        was processed, since this is only called after it)."""
        self._check()
        start = self.job.progress / 100.0
        if self.total:
            begin = self.t0 + start * self.total
            due = self.t0 + frac * self.total
            while (left := due - (now := time.monotonic())) > 0:
                self._check()
                self._eta()
                part = (now - begin) / max(due - begin, 1e-6)
                self.job.progress = round(100.0 * (start + (frac - start)
                                                   * min(max(part, 0.0), 1.0)), 1)
                if self.on_tick is not None:
                    self.on_tick()
                time.sleep(min(0.25, left))
        self.job.progress = round(100.0 * frac, 1)
        self._eta()


def _rings(path: list[ScanPathPoint]) -> list[float]:
    return sorted({round(p.el_deg, 3) for p in path})


def board_spec(model_state):
    """The ChArUco board configured for calibration (8×8, 36 mm by default)."""
    from calibration import BoardSpec

    return BoardSpec(
        squares_x=int(getattr(model_state, "charuco_squares_x", 8)),
        squares_y=int(getattr(model_state, "charuco_squares_y", 8)),
        square_length_mm=float(getattr(model_state, "charuco_square_length_mm", 36.0)),
        marker_length_mm=float(getattr(model_state, "charuco_marker_length_mm", 26.64)),
        aruco_dict_id=int(getattr(model_state, "aruco_dict_id", 5)),
    )


def make_board(spec, top_z: float):
    """The board as a texture lying centred on the platform, the OpenCV board
    to detect it with, and the board→world transform (OpenCV board frame:
    origin at the top-left square corner, X right, Y down the image)."""
    import cv2

    from calibration import _build_board

    cv_board = _build_board(spec)
    sx = spec.squares_x * spec.square_length_mm
    sy = spec.squares_y * spec.square_length_mm
    m = BOARD_MARGIN_MM
    w = int(round((sx + 2 * m) * BOARD_PX_PER_MM))
    h = int(round((sy + 2 * m) * BOARD_PX_PER_MM))
    img = cv_board.generateImage((w, h), marginSize=int(round(m * BOARD_PX_PER_MM)))
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    z = top_z + BOARD_THICKNESS_MM
    tex = sim_render.BoardTexture(image=img.astype(np.float32) / 255.0,
                                  x0=-sx / 2 - m, y1=sy / 2 + m,
                                  px_per_mm=BOARD_PX_PER_MM, z=z)
    R_bw = np.diag([1.0, -1.0, -1.0])
    t_bw = np.array([-sx / 2, sy / 2, z])
    return tex, cv_board, R_bw, t_bw


def board_points(plan: MotionPlan, n: int = BOARD_VIEWS) -> list[ScanPathPoint]:
    """Where the board views are taken: once round at two heights, inside
    the planner's elevation range, where the whole board is in view."""
    d = plan.discrete
    lo, hi = sorted((d.el_start_deg, d.el_max_deg))
    els = [min(max(e, lo), hi) for e in (25.0, 45.0)]
    step = 360.0 / n
    return [ScanPathPoint(index=i, az_deg=round(i * step, 3), el_deg=els[i % 2])
            for i in range(n)]


class _BoardMeasure:
    """The board phase's processing: find the board in each frame (OpenCV
    ChArUco detection), solve the camera pose from it, and measure the model
    by back-projecting its depth through that *estimated* pose."""

    def __init__(self, cv_board, R_bw: np.ndarray, t_bw: np.ndarray, cad_mm):
        self.cv_board = cv_board
        self.R_bw, self.t_bw = R_bw, t_bw
        k = SIM_INTRINSICS
        self.K = np.array([[k.fx, 0, k.cx], [0, k.fy, k.cy], [0, 0, 1.0]])
        self.points: list[np.ndarray] = []
        self.t_err: list[float] = []
        self.r_err: list[float] = []
        self.corners: list[int] = []
        self.cad_mm = [round(float(v), 1) for v in cad_mm]

    def add(self, frame: sim_render.Frame, R_w2c: np.ndarray, t_w2c: np.ndarray) -> int:
        import cv2

        from calibration import detect_board

        corners, ids = detect_board(cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY),
                                    self.cv_board)
        n = 0 if corners is None else len(corners)
        self.corners.append(n)
        if n < 6:
            return n
        obj, img = self.cv_board.matchImagePoints(corners, ids)
        ok, rvec, tvec = cv2.solvePnP(obj * 1000.0, img, self.K, None)  # board in m
        if not ok:
            return n
        R_bc, _ = cv2.Rodrigues(rvec)
        t_bc = tvec.reshape(3)
        # Against the pose the frame was really rendered from.
        R_true = R_w2c @ self.R_bw
        t_true = R_w2c @ self.t_bw + t_w2c
        self.t_err.append(float(np.linalg.norm(t_bc - t_true)))
        cos = np.clip((np.trace(R_bc.T @ R_true) - 1) / 2, -1.0, 1.0)
        self.r_err.append(float(np.degrees(np.arccos(cos))))
        # Back-project the model's pixels through the board-estimated pose.
        d = frame.depth_object[::4, ::4]
        v, u = np.nonzero(d > 0)
        if len(u):
            z = d[v, u].astype(np.float64)
            px = np.column_stack([(u * 4 + 0.5 - self.K[0, 2]) / self.K[0, 0] * z,
                                  (v * 4 + 0.5 - self.K[1, 2]) / self.K[1, 1] * z, z])
            board_pts = (px - t_bc) @ R_bc          # R_bc^T (p - t)
            self.points.append(board_pts @ self.R_bw.T + self.t_bw)
        return n

    def summary(self, done: int, total: int) -> dict[str, Any]:
        out: dict[str, Any] = {
            "views_done": done,
            "views": total,
            "located": len(self.t_err),
            "corners_last": self.corners[-1] if self.corners else 0,
            "corners_mean": round(float(np.mean(self.corners)), 1) if self.corners else 0,
            "pose_error_mm": round(float(np.mean(self.t_err)), 2) if self.t_err else None,
            "pose_error_deg": round(float(np.mean(self.r_err)), 3) if self.r_err else None,
            "cad_size_mm": self.cad_mm,
            "measured_size_mm": None,
        }
        if self.points:
            pts = np.concatenate(self.points)
            lo, hi = np.percentile(pts, [0.5, 99.5], axis=0)
            out["measured_size_mm"] = [round(float(v), 1) for v in hi - lo]
            out["measured_points"] = int(len(pts))
        return out


def _plan(model_state) -> tuple[MotionPlan, list[ScanPathPoint]]:
    try:
        plan = MotionPlan.model_validate(model_state.motion_plan)
    except Exception:  # noqa: BLE001 — a bad persisted plan falls back to the default
        plan = MotionPlan()
    d = plan.discrete
    raw = plan_scan_path(d.el_start_deg, d.el_max_deg, d.el_steps, d.az_step_deg)
    return plan, [ScanPathPoint(index=p.index, az_deg=p.az_deg, el_deg=p.el_deg) for p in raw]


# ── the run (worker thread) ──────────────────────────────────────────────


def run_simulation(job: SimJob, upload: Path, opts: SimOptions,
                   on_scan_created: Callable[[str], None] | None = None) -> str:
    """Run one simulated scan end to end; returns the scan id. Blocking —
    call it from a worker thread. Progress is written onto ``job``."""
    from orbiter_model import model
    from scan_task import _geom_params, _vec3

    t_start = time.monotonic()
    job.status, job.stage = "running", "loading model"
    top_z = platform_top_z()
    # On the board the model stands on the paper, not on the platform.
    stand_z = top_z + (BOARD_THICKNESS_MM if opts.board else 0.0)
    try:
        sim_model = sim_render.load_model(upload, units=opts.units, fit_mm=opts.fit_mm,
                                          up_axis=opts.up_axis, platform_top_z=stand_z)
    except sim_render.ModelError as exc:
        raise SimRefused(str(exc)) from exc
    job.warnings.extend(sim_model.notes)

    plan, path = _plan(model)
    if not path:
        raise SimRefused("the Motion planner's plan has no points")
    geom = _geom_params()
    calibrated = geom.extrinsic is not None
    bounds = sim_model.bounds
    target = tuple(float(v) for v in (bounds[0] + bounds[1]) / 2)
    reach = max(float(np.ptp(bounds, axis=0).max()), 40.0)

    # ── a scan document, like any other ──
    d = plan.discrete
    enc = model.encoder_zero or {}
    created = storage.create_scan(CreateScanReq(
        geometry=Geometry(arm_radius_mm=model.arm_radius_mm,
                          camera_offset_mm=model.camera_offset_mm,
                          base_height_mm=model.base_height_mm),
        encoder_zero=EncoderZero(az_zero_raw_deg=float(enc.get("az_zero_raw_deg", 0.0)),
                                 el_zero_raw_deg=float(enc.get("el_zero_raw_deg", 0.0))),
        params=ScanParams(el_start_deg=d.el_start_deg, el_max_deg=d.el_max_deg,
                          el_steps=d.el_steps, az_step_deg=d.az_step_deg),
        machine_captured=False,
        path=path,
        motion_plan=plan.model_dump(mode="json"),
    ))
    scan_id = created.scan_id
    job.scan_id = scan_id
    sim_dir = settings.scans_dir / scan_id / SIM_DIR
    (sim_dir / "source").mkdir(parents=True, exist_ok=True)
    shutil.copy2(upload, sim_dir / "source" / job.source_name)

    simulation: dict[str, Any] = {
        "virtual": True,
        "status": "running",
        "warning": WARNING,
        "source_file": f"{SIM_DIR}/source/{job.source_name}",
        "source_name": job.source_name,
        "job_id": job.job_id,
        "model": {
            "units": sim_model.units,
            "scale_to_mm": sim_model.scale_to_mm,
            "up_axis": sim_model.up_axis,
            "size_mm": list(sim_model.size_mm),
            "triangles": int(len(sim_model.faces)),
            "had_colours": sim_model.had_colours,
            "platform_top_z_mm": top_z,
        },
        "aim": "model centre" if opts.aim else "rig optical axis",
        # Where the Library's mesh preview looks from (the UI does no geometry).
        "preview": {
            "target": [round(v, 2) for v in target],
            "camera": [round(target[0] + 1.6 * reach, 2), round(target[1] - 1.6 * reach, 2),
                       round(target[2] + 1.2 * reach, 2)],
        },
        "pose_model": "calibrated mount" if calibrated else "manual (tape-measure) model",
        "intrinsics": SIM_INTRINSICS.as_dict(),
        "renderer": "orbiter sim_render (numpy z-buffer, speckled albedo, sensor noise)",
        "reconstruction": None,
        "warnings": job.warnings,
        "guided": opts.board,
        "pace_s": opts.pace_s,
        "board": None,
    }
    manifest = created.model_copy(update={
        "simulation": simulation,
        "tags": ["virtual"],
        "notes": (f"VIRTUAL SCAN from {job.source_name} - rendered from a CAD model, "
                  "not photographed. Not a real capture."),
    })
    storage.write_manifest(manifest)
    if on_scan_created is not None:
        on_scan_created(scan_id)

    board_tex = None
    if opts.board:
        spec = board_spec(model)
        board_tex, cv_board, R_bw, t_bw = make_board(spec, top_z)
    scene = sim_render.Scene.build(sim_model, top_z, board_tex)
    k = SIM_INTRINSICS
    volume = sim_recon.TsdfVolume(bounds[0], bounds[1])
    rng = np.random.default_rng(int.from_bytes(job.job_id.encode()[:8], "little"))
    captures: list[Capture] = []
    empty_frames = 0
    pacer = _Pacer(job, opts.pace_s)
    rings = _rings(path)
    w_board, w_scan = ((_W_BOARD, _W_SCAN) if opts.board else (0.0, 0.95))

    preview: dict[str, Any] = {"n": 0, "at": 0.0, "meshed_at": 0.0, "mesh": None,
                               "dirty": False, "frac": -1.0}
    z_lo, z_hi = float(bounds[0][2]), float(bounds[1][2])

    def scan_fraction() -> float:
        """How far through the scan shots the progress bar is (0..1)."""
        if job.phase != "scan" or w_scan <= 0:
            return 0.0
        return min(max((job.progress / 100.0 - w_board) / w_scan, 0.0), 1.0)

    def update_preview(force: bool = False) -> None:
        """Guided runs: write the model as built so far.

        The mesh is the volume fused from the shots processed so far, shown
        up to a height that rises with the scan's progress, so the model
        builds up layer by layer from the platform, a little at every update,
        and is whole only when the last shot is in."""
        if not opts.board or job.phase != "scan":
            return
        now = time.monotonic()
        if not force and now - preview["at"] < PROGRESS_EVERY_S:
            return
        frac = scan_fraction()
        try:
            if preview["mesh"] is None or (preview["dirty"] and
                                           now - preview["meshed_at"] >= REMESH_EVERY_S):
                preview["mesh"] = volume.mesh()
                preview["meshed_at"], preview["dirty"] = now, False
            if abs(frac - preview["frac"]) < 0.002 and not force:
                return
            cut = sim_recon.clip_below(preview["mesh"], z_lo + max(frac, 0.02) * (z_hi - z_lo))
            if cut is None:
                return
            sim_recon.export_glb(cut, sim_dir / PROGRESS_GLB)
        except sim_recon.ReconError:
            return          # nothing of the model seen yet
        except Exception:  # noqa: BLE001 — a preview must never stop the scan
            log.warning("progress mesh failed", exc_info=True)
            return
        preview["at"], preview["frac"] = now, frac
        preview["n"] += 1
        job.preview_mesh = f"/scans/{scan_id}/simulated/progress.glb?v={preview['n']}"

    pacer.on_tick = update_preview

    def pose_of(point: ScanPathPoint):
        pose = camera_pose_at(point.az_deg, point.el_deg, geom)
        quat = (_level_camera_quat(pose.camera_xyz_mm, target) if opts.aim
                else pose.camera_quat)
        if quat is None:
            raise RuntimeError("the pose model gave no camera orientation")
        R, t = _w2c(pose.camera_xyz_mm, quat)
        return pose, quat, R, t

    # ── phase 1: the model on the ChArUco board ──
    if opts.board:
        bpts = board_points(plan)
        bdir = sim_dir / BOARD_DIR
        bdir.mkdir(parents=True, exist_ok=True)
        measure = _BoardMeasure(cv_board, R_bw, t_bw, sim_model.size_mm)
        job.phase, job.stage = "board", "board views"
        job.total, job.done = len(bpts), 0
        job.board = measure.summary(0, len(bpts))
        b_rings = sorted({p.el_deg for p in bpts})
        for i, point in enumerate(bpts):
            job.current = {"kind": "board", "index": i, "count": len(bpts),
                           "az_deg": point.az_deg, "el_deg": point.el_deg,
                           "ring": b_rings.index(point.el_deg), "rings": len(b_rings)}
            _pose, _q, R, t = pose_of(point)
            frame = sim_render.render(scene, R, t, k,
                                      sim_render.light_dir_for(point.az_deg), rng=rng)
            name = f"VIRTUAL_board_{i:02d}.jpg"
            (bdir / name).write_bytes(sim_render.encode_jpeg(frame.rgb))
            measure.add(frame, R, t)
            job.latest_frame = f"/scans/{scan_id}/simulated/board/{name}"
            job.done = i + 1
            job.board = measure.summary(i + 1, len(bpts))
            pacer.finish(w_board * (i + 1) / len(bpts))
        if not job.board.get("located"):
            job.warnings.append("the board was not found in any board view")
        simulation["board"] = job.board
        manifest = manifest.model_copy(update={"simulation": simulation})
        storage.write_manifest(manifest)

    # ── phase 2: the scan path ──
    job.total, job.done, job.stage, job.phase = len(path), 0, "rendering", "scan"

    for i, point in enumerate(path):
        job.current = {"kind": "scan", "index": i, "count": len(path),
                       "az_deg": point.az_deg, "el_deg": point.el_deg,
                       "ring": rings.index(round(point.el_deg, 3)), "rings": len(rings)}
        pose, quat, R, t = pose_of(point)
        frame = sim_render.render(scene, R, t, k, sim_render.light_dir_for(point.az_deg),
                                  rng=rng)
        if not np.any(frame.depth_object > 0):
            empty_frames += 1
        optical = R.T @ np.array([0.0, 0.0, 1.0])
        meta = CaptureMeta(
            index=point.index,
            az_deg=point.az_deg,
            el_deg=point.el_deg,
            camera_xyz_mm=_vec3(pose.camera_xyz_mm),
            look_at_xyz_mm=_vec3(tuple(float(v) for v in target) if opts.aim
                                 else pose.look_at_xyz_mm),
            optical_axis_unit=Vec3(x=float(optical[0]), y=float(optical[1]),
                                   z=float(optical[2])),
            camera_quat=[float(q) for q in quat],
            quat_frame="stored",
            timestamp=_now(),
            planned_az_deg=point.az_deg,
            planned_el_deg=point.el_deg,
            camera_preset=SIM_PRESET,
            action="photo",
            rig_online=None,
            simulated=True,
        )
        cap_id, _o, _t, _m, width, height = storage.save_capture_with_thumb(
            scan_id, meta, sim_render.encode_jpeg(frame.rgb))
        captures.append(Capture(
            **meta.model_dump(), capture_id=cap_id,
            thumb_url=f"/captures/{cap_id}/thumb", full_url=f"/captures/{cap_id}/full",
            meta_url=f"/captures/{cap_id}/meta", stored_width=width, stored_height=height,
        ))
        depth = sim_recon.degrade_depth(frame.depth_object, frame.grazing, rng, volume.stats)
        volume.integrate(depth, frame.depth_any, frame.rgb, R, t, k)
        job.done += 1
        job.latest_frame = f"/captures/{cap_id}/full"
        # Only the scan shots build the model; it rises from the platform
        # with the progress (see update_preview).
        preview["dirty"] = True
        if i == 0:
            update_preview(force=True)
        if job.done % 8 == 0 or job.done == job.total:
            manifest = manifest.model_copy(update={"captures": list(captures)})
            storage.write_manifest(manifest)
        pacer.finish(w_board + w_scan * (i + 1) / len(path))
    job.current = None
    job.phase = "finish"
    t_render = time.monotonic() - t_start

    if empty_frames:
        job.warnings.append(f"{empty_frames} of {len(path)} frames do not show the model "
                            "at all — the plan or the camera aim may miss it")

    # ── the same export the Library's "Export SfM priors" does ──
    job.stage = "exporting SfM priors"
    storage.materialize_scan_photos(scan_id)
    from sfm_export import write_sfm_priors
    write_sfm_priors(scan_id)

    # ── simulated reconstruction ──
    job.stage = "fusing depth into a mesh"
    t_mesh = time.monotonic()
    mesh = volume.mesh()
    sim_recon.export_mesh(mesh, sim_dir / MESH_PLY, sim_dir / MESH_GLB)
    if opts.board:
        (sim_dir / PROGRESS_GLB).unlink(missing_ok=True)
        job.preview_mesh = f"/scans/{scan_id}/simulated/mesh.glb"
    recon = {
        "method": ("VIRTUAL: the renderer's depth maps, degraded like MVS depth "
                   f"({sim_recon.DEPTH_NOISE_FRAC:.1%} noise, samples beyond "
                   f"{sim_recon.MAX_GRAZING_DEG:g} deg dropped), fused in a TSDF and "
                   "meshed with marching cubes. Not COLMAP, not from the photographs."),
        "voxel_mm": round(volume.voxel, 4),
        "grid": list(volume.dims),
        "views": volume.stats.views,
        "dropped_grazing_samples": volume.stats.dropped_grazing,
        "vertices": int(len(mesh.vertices)),
        "triangles": int(len(mesh.faces)),
        "watertight": bool(mesh.is_watertight),
        "mesh_ply": f"{SIM_DIR}/{MESH_PLY}",
        "mesh_glb": f"{SIM_DIR}/{MESH_GLB}",
        "seconds_render": round(t_render, 1),
        "seconds_mesh": round(time.monotonic() - t_mesh, 1),
    }
    simulation = {**simulation, "status": "done", "reconstruction": recon,
                  "warnings": list(job.warnings), "finished": _now()}
    (sim_dir / REPORT).write_text(json.dumps(simulation, indent=2), encoding="utf-8")
    (sim_dir / README).write_text(_README_TEXT.format(
        source=job.source_name, mesh_ply=MESH_PLY, mesh_glb=MESH_GLB), encoding="utf-8")
    manifest = manifest.model_copy(update={"captures": list(captures),
                                           "simulation": simulation})
    storage.write_manifest(manifest)
    job.progress, job.eta_s = 100.0, 0.0 if opts.pace_s else None
    return scan_id


def _mark_failed(scan_id: str, message: str) -> None:
    """Say on the scan itself that its simulation did not finish."""
    try:
        manifest = storage.read_manifest(scan_id)
        sim = dict(manifest.simulation or {"virtual": True})
        sim.update(status="failed", error=message, finished=_now())
        storage.write_manifest(manifest.model_copy(update={"simulation": sim}))
    except Exception:  # noqa: BLE001
        log.exception("could not mark simulated scan %s failed", scan_id)


# ── async front door (event loop) ────────────────────────────────────────


def _ui_log(level: str, msg: str) -> None:
    {"W": log.warning, "E": log.error}.get(level, log.info)(msg)
    try:
        from ws_hub import hub
        hub.emit_log({"level": level, "source": "api", "tag": "sim", "msg": msg})
    except Exception:  # noqa: BLE001
        pass


def new_job(source_name: str, opts: SimOptions) -> SimJob:
    """Register a job. Refuses while another simulated scan is running: the
    renderer takes a whole core and a second one only slows both down."""
    with _jobs_lock:
        running = next((j for j in _jobs.values()
                        if j.status in ("queued", "running")), None)
        if running is not None:
            raise SimRefused(f"a virtual scan of {running.source_name} is still "
                             "running; wait for it to finish")
        job = SimJob(job_id=secrets.token_hex(6), source_name=safe_name(source_name),
                     options=asdict(opts), started=_now())
        _jobs[job.job_id] = job
        return job


async def run_job(job: SimJob, upload: Path, opts: SimOptions) -> None:
    """Run a registered job in a worker thread and publish the Library list
    from the loop (the model broadcast needs it) when the scan appears and
    when it is finished."""
    import scan_task

    loop = asyncio.get_running_loop()

    def created(_scan_id: str) -> None:
        loop.call_soon_threadsafe(scan_task.publish_scan_list)

    _ui_log("I", f"virtual scan of {job.source_name} started")
    try:
        scan_id = await asyncio.to_thread(run_simulation, job, upload, opts, created)
        job.status, job.stage, job.phase = "done", "done", "done"
        _ui_log("I", f"virtual scan {scan_id} done ({job.total} frames, mesh written)")
    except Exception as exc:  # noqa: BLE001 — the job reports every failure
        job.status, job.stage, job.phase = "failed", "failed", "failed"
        job.current = None
        job.error = str(exc) if isinstance(exc, (SimRefused, sim_recon.ReconError)) \
            else f"{type(exc).__name__}: {exc}"
        if not isinstance(exc, SimRefused):
            log.exception("simulated scan %s failed", job.job_id)
        if job.scan_id:
            await asyncio.to_thread(_mark_failed, job.scan_id, job.error)
        _ui_log("E", f"virtual scan of {job.source_name} failed: {job.error}")
    finally:
        job.finished = _now()
        try:
            upload.unlink()
        except OSError:
            pass
        scan_task.publish_scan_list()
