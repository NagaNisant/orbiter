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
``simulation`` block and the ``simulated`` tag, every capture is
``simulated: true``, every JPEG says so in its EXIF, `sfm_priors.json` says
``"simulated": true``, the mesh files are named ``SIMULATED_mesh.*`` next to
a ``README_SIMULATED.txt``, and the Library shows a SIMULATED badge.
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

SIM_DIR = "simulated"
MESH_PLY = "SIMULATED_mesh.ply"
MESH_GLB = "SIMULATED_mesh.glb"
REPORT = "SIMULATED_report.json"
README = "README_SIMULATED.txt"

_README_TEXT = """\
SIMULATED SCAN - NOT A REAL CAPTURE
===================================

Everything in this scan was produced by Orbiter's simulated scan from an
uploaded CAD model ({source}). No motor moved, no encoder was read and no
photograph was taken:

* the photos are renders of the model, from the camera poses the rig would
  use for the scan plan (EXIF ImageDescription says SIMULATED);
* the poses are exact by construction, so they say nothing about the rig's
  real accuracy;
* {mesh_ply} / {mesh_glb} were fused from the renderer's own depth (with
  simulated noise), not reconstructed from the photographs by COLMAP.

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

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


_jobs: dict[str, SimJob] = {}
_jobs_lock = threading.Lock()


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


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
    try:
        sim_model = sim_render.load_model(upload, units=opts.units, fit_mm=opts.fit_mm,
                                          up_axis=opts.up_axis, platform_top_z=top_z)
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
        "simulated": True,
        "status": "running",
        "warning": "SIMULATED SCAN - rendered from a CAD model; not a real capture",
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
    }
    manifest = created.model_copy(update={
        "simulation": simulation,
        "tags": ["simulated"],
        "notes": (f"SIMULATED SCAN from {job.source_name} - rendered, not photographed. "
                  "Not a real capture."),
    })
    storage.write_manifest(manifest)
    if on_scan_created is not None:
        on_scan_created(scan_id)

    scene = sim_render.Scene.build(sim_model, top_z)
    k = SIM_INTRINSICS
    volume = sim_recon.TsdfVolume(bounds[0], bounds[1])
    rng = np.random.default_rng(int.from_bytes(job.job_id.encode()[:8], "little"))
    captures: list[Capture] = []
    empty_frames = 0
    job.total, job.done, job.stage = len(path), 0, "rendering"

    for point in path:
        pose = camera_pose_at(point.az_deg, point.el_deg, geom)
        quat = (_level_camera_quat(pose.camera_xyz_mm, target) if opts.aim
                else pose.camera_quat)
        if quat is None:
            raise RuntimeError("the pose model gave no camera orientation")
        R, t = _w2c(pose.camera_xyz_mm, quat)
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
        if job.done % 8 == 0 or job.done == job.total:
            manifest = manifest.model_copy(update={"captures": list(captures)})
            storage.write_manifest(manifest)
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
    recon = {
        "method": ("SIMULATED: the renderer's depth maps, degraded like MVS depth "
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
    return scan_id


def _mark_failed(scan_id: str, message: str) -> None:
    """Say on the scan itself that its simulation did not finish."""
    try:
        manifest = storage.read_manifest(scan_id)
        sim = dict(manifest.simulation or {"simulated": True})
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
            raise SimRefused(f"a simulated scan of {running.source_name} is still "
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

    _ui_log("I", f"simulated scan of {job.source_name} started")
    try:
        scan_id = await asyncio.to_thread(run_simulation, job, upload, opts, created)
        job.status, job.stage = "done", "done"
        _ui_log("I", f"simulated scan {scan_id} done ({job.total} frames, mesh written)")
    except Exception as exc:  # noqa: BLE001 — the job reports every failure
        job.status, job.stage = "failed", "failed"
        job.error = str(exc) if isinstance(exc, (SimRefused, sim_recon.ReconError)) \
            else f"{type(exc).__name__}: {exc}"
        if not isinstance(exc, SimRefused):
            log.exception("simulated scan %s failed", job.job_id)
        if job.scan_id:
            await asyncio.to_thread(_mark_failed, job.scan_id, job.error)
        _ui_log("E", f"simulated scan of {job.source_name} failed: {job.error}")
    finally:
        job.finished = _now()
        try:
            upload.unlink()
        except OSError:
            pass
        scan_task.publish_scan_list()
