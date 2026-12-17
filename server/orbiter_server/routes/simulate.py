"""Simulated scans: upload a CAD model, get a (clearly labelled) scan + mesh.

See `sim_scan.py` for what runs. Every route lives under /scans so the Vite
dev proxy already forwards it.
"""

import asyncio
import re
import tempfile
from pathlib import Path

from fastapi import APIRouter, File, Form, HTTPException, UploadFile
from fastapi.responses import FileResponse

import sim_render
import sim_scan
import storage
from config import settings

router = APIRouter(prefix="/scans", tags=["virtual scans"])

#: What GET /scans/{id}/simulated/{name} serves, and as what.
_FILES = {
    "mesh.glb": (sim_scan.MESH_GLB, "model/gltf-binary"),
    "mesh.ply": (sim_scan.MESH_PLY, "application/octet-stream"),
    "report.json": (sim_scan.REPORT, "application/json"),
    "progress.glb": (sim_scan.PROGRESS_GLB, "model/gltf-binary"),
    "README.txt": (sim_scan.README, "text/plain"),
}


@router.post("/simulate", status_code=202)
async def simulate_scan(
    file: UploadFile = File(..., description="STL, OBJ, GLB/glTF, PLY or OFF"),
    units: str = Form("auto"),
    fit_mm: float | None = Form(None),
    up_axis: str = Form("auto"),
    aim: bool = Form(True),
    guided: bool = Form(False),
    pace_s: float | None = Form(None),
) -> dict:
    """Start a SIMULATED scan of an uploaded model.

    The model is rendered from every point of the current Motion planner path,
    at the poses the rig would record, stored as a normal Library scan marked
    `simulation`, exported for COLMAP, and fused into `VIRTUAL_mesh.glb/.ply`.
    Returns at once with a job id; poll `GET /scans/simulate/jobs/{job_id}`.

    ``guided`` is the guided demo: the model stands on a (rendered) ChArUco
    board, the run starts with board views that are located by ChArUco
    detection and used to measure the model, and the whole run is paced to
    about ``pace_s`` seconds (default 270) so the operator can follow the
    prompts and move the rig by hand. Its output is labelled VIRTUAL too.
    """
    name = file.filename or "model"
    ext = Path(name).suffix.lower()
    if ext not in sim_render.MODEL_EXTENSIONS:
        raise HTTPException(status_code=415, detail=(
            f"{ext or 'a file without an extension'} is not a model type the virtual "
            f"scan reads ({', '.join(sim_render.MODEL_EXTENSIONS)})"))
    if units not in ("auto", *sim_render.UNIT_MM):
        raise HTTPException(status_code=422, detail=f"unknown units {units!r}")
    if up_axis not in ("auto", "y", "z"):
        raise HTTPException(status_code=422, detail=f"unknown up axis {up_axis!r}")
    if fit_mm is not None and not fit_mm > 0:
        fit_mm = None
    if guided:
        pace = sim_scan.GUIDED_PACE_S if pace_s is None else pace_s
        if not 0 <= pace <= sim_scan.MAX_PACE_S:
            raise HTTPException(status_code=422, detail=(
                f"pace_s must be 0..{sim_scan.MAX_PACE_S:g} seconds"))
    else:
        pace = None
    opts = sim_scan.SimOptions(units=units, fit_mm=fit_mm, up_axis=up_axis, aim=aim,
                               board=guided, pace_s=pace or None)

    # Spool the upload to disk (glTF parsers want a path; GLBs are big).
    tmp_dir = settings.storage_dir / "tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix="sim-upload-", suffix=ext, dir=str(tmp_dir))
    tmp = Path(tmp_name)
    size = 0
    try:
        with open(fd, "wb") as out:
            while chunk := await file.read(1 << 20):
                size += len(chunk)
                if size > sim_scan.MAX_UPLOAD_BYTES:
                    raise HTTPException(status_code=413, detail=(
                        f"the model is over {sim_scan.MAX_UPLOAD_BYTES >> 20} MB"))
                out.write(chunk)
        if size == 0:
            raise HTTPException(status_code=422, detail="the uploaded file is empty")
        try:
            job = sim_scan.new_job(name, opts)
        except sim_scan.SimRefused as exc:
            raise HTTPException(status_code=409, detail=str(exc))
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    asyncio.create_task(sim_scan.run_job(job, tmp, opts))
    return job.to_dict()


@router.get("/simulate/jobs")
def list_simulation_jobs() -> list[dict]:
    """Simulated-scan jobs since the server started, newest first."""
    return [j.to_dict() for j in sim_scan.list_jobs()]


@router.get("/simulate/jobs/{job_id}")
def get_simulation_job(job_id: str) -> dict:
    job = sim_scan.get_job(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"no virtual-scan job {job_id}")
    return job.to_dict()


@router.post("/simulate/jobs/{job_id}/cancel")
def cancel_simulation_job(job_id: str) -> dict:
    """Stop a running simulated scan. The scan it started is kept, marked failed."""
    job = sim_scan.get_job(job_id)
    if job is None:
        raise HTTPException(status_code=404, detail=f"no virtual-scan job {job_id}")
    if job.status in ("queued", "running"):
        job.cancel_requested = True
    return job.to_dict()


_BOARD_NAME = re.compile(r"(VIRTUAL|SIMULATED)_board_\d{2}\.jpg")


@router.get("/{scan_id}/simulated/board/{name}")
def get_simulated_board_view(scan_id: str, name: str) -> FileResponse:
    """A guided demo's board view (a render of the model on the ChArUco board)."""
    if not _BOARD_NAME.fullmatch(name):
        raise HTTPException(status_code=404, detail=f"no board view {name!r}")
    try:
        manifest = storage.read_manifest(scan_id)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail=f"scan {scan_id} not found")
    if manifest.simulation is None:
        raise HTTPException(status_code=404, detail=f"scan {scan_id} is not virtual")
    path = sim_scan.scan_output_dir(scan_id) / sim_scan.BOARD_DIR / name
    if not path.is_file():
        raise HTTPException(status_code=404, detail=f"{name} is not there")
    return FileResponse(path, media_type="image/jpeg")


@router.get("/{scan_id}/simulated/{name}")
def get_simulated_file(scan_id: str, name: str) -> FileResponse:
    """A simulated scan's outputs: mesh.glb, mesh.ply, report.json, README.txt."""
    if name not in _FILES:
        raise HTTPException(status_code=404, detail=f"no virtual-scan file {name!r}")
    try:
        manifest = storage.read_manifest(scan_id)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail=f"scan {scan_id} not found")
    if manifest.simulation is None:
        raise HTTPException(status_code=404, detail=f"scan {scan_id} is not virtual")
    fname, media = _FILES[name]
    path = sim_scan.output_file(scan_id, fname)
    if not path.is_file():
        raise HTTPException(status_code=404, detail=f"{fname} is not there (yet)")
    return FileResponse(path, media_type=media, filename=f"{scan_id}_{fname}")
