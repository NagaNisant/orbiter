"""The simulated scan: CAD upload → rendered captures → SfM priors → mesh.

Covers the route end to end on a small plan, that every output says it is
SIMULATED, that the rendered pixels agree with the poses the priors export,
and the manual pose model's camera convention the renderer relies on.
"""

from __future__ import annotations

import io
import json
import time
import zipfile

import numpy as np
import pytest
import trimesh
from fastapi import FastAPI
from fastapi.testclient import TestClient
from PIL import Image

import sim_render
import sim_scan
from config import settings
from geom.pose import GeomParams, _level_camera_quat, camera_pose_at
from models import MotionPlan
from orbiter_model import model
from routes import captures, photos, scans, simulate
from sfm_export import _three_object_quat_to_world_R, build_sfm_priors


def _stl_bytes(mesh: trimesh.Trimesh) -> bytes:
    return mesh.export(file_type="stl")


@pytest.fixture
def env(tmp_path, monkeypatch):
    monkeypatch.setattr(settings, "storage_dir", tmp_path)
    saved = {k: getattr(model, k) for k in ("motion_plan", "calib_extrinsic")}
    plan = MotionPlan.model_validate({"discrete": {
        "el_start_deg": 10, "el_max_deg": 50, "el_steps": 1, "az_step_deg": 60}})
    model.update(motion_plan=plan.model_dump(mode="json"), calib_extrinsic=None)
    sim_scan._jobs.clear()
    app = FastAPI()
    for r in (simulate, scans, photos, captures):
        app.include_router(r.router)
    with TestClient(app) as client:
        yield client
    model.update(**saved)
    sim_scan._jobs.clear()


def _wait(client: TestClient, job_id: str, timeout: float = 240.0) -> dict:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        job = client.get(f"/scans/simulate/jobs/{job_id}").json()
        if job["status"] in ("done", "failed"):
            return job
        time.sleep(0.2)
    raise AssertionError("simulated scan did not finish")


def test_manual_pose_camera_looks_at_its_target():
    """`camera_quat` is a three.js object quaternion with -Z down the optical
    axis; the manual model used to aim +Z instead (cameras faced away)."""
    geom = GeomParams(extrinsic=None, arm_radius=225.0, camera_offset=80.0)
    for az, el in ((0, 0), (40, 30), (200, -20), (90, 89)):
        pose = camera_pose_at(az, el, geom)
        forward = _three_object_quat_to_world_R(list(pose.camera_quat)) @ [0, 0, 1]
        assert np.allclose(forward, pose.optical_axis_unit, atol=1e-4)


def test_render_projects_through_the_exported_pose(tmp_path):
    """The model lands where the priors' pinhole camera says it does."""
    k = sim_scan.SIM_INTRINSICS
    path = tmp_path / "ball.stl"
    path.write_bytes(_stl_bytes(trimesh.creation.icosphere(subdivisions=4, radius=15)))
    model_ = sim_render.load_model(path, platform_top_z=-8.5)
    scene = sim_render.Scene.build(model_, -8.5)
    centre = model_.bounds.mean(axis=0)
    pose = camera_pose_at(30, 20, GeomParams(extrinsic=None, arm_radius=225.0,
                                             camera_offset=80.0))
    quat = _level_camera_quat(pose.camera_xyz_mm, tuple(centre))
    R, t = sim_scan._w2c(pose.camera_xyz_mm, quat)
    frame = sim_render.render(scene, R, t, k, sim_render.light_dir_for(30))
    ys, xs = np.nonzero(frame.depth_object > 0)
    # A ball on the optical axis images as a circle centred on the principal
    # point, to within rasterisation.
    assert abs((xs.min() + xs.max() + 1) / 2 - k.cx) <= 1.0
    assert abs((ys.min() + ys.max() + 1) / 2 - k.cy) <= 1.0
    # And the depth at the centre pixel is the ball's near side.
    d = frame.depth_object[int(k.cy), int(k.cx)]
    dist = np.linalg.norm(np.asarray(pose.camera_xyz_mm) - centre)
    assert abs(d - (dist - 15)) < 0.5


def test_upload_runs_a_labelled_simulated_scan(env):
    client = env
    shape = trimesh.creation.annulus(r_min=10, r_max=25, height=30)
    r = client.post("/scans/simulate",
                    files={"file": ("ring part.stl", _stl_bytes(shape), "model/stl")},
                    data={"units": "auto", "up_axis": "z", "aim": "true"})
    assert r.status_code == 202, r.text
    job = _wait(client, r.json()["job_id"])
    assert job["status"] == "done", job
    sid = job["scan_id"]

    # The Library lists it as simulated.
    listed = {s["scan_id"]: s for s in client.get("/scans").json()}
    assert listed[sid]["simulated"] is True
    assert listed[sid]["simulation_status"] == "done"
    assert listed[sid]["simulation_source"] == "ring_part.stl"

    manifest = client.get(f"/scans/{sid}").json()
    sim = manifest["simulation"]
    assert sim["virtual"] is True and sim["status"] == "done"
    assert "virtual" in manifest["tags"]
    assert "VIRTUAL SCAN" in manifest["notes"]
    assert len(manifest["captures"]) == 12        # 6 + 6 points on this plan
    assert all(c["simulated"] is True for c in manifest["captures"])
    assert all(c["rig_online"] is None for c in manifest["captures"])

    # Each photo says what it is, in EXIF.
    full = client.get(manifest["captures"][0]["full_url"])
    assert full.status_code == 200
    exif = Image.open(io.BytesIO(full.content)).getexif()
    assert "VIRTUAL SCAN" in exif.get(0x010E, "")

    # SfM priors: flagged, and in the renderer's own intrinsics.
    priors = json.loads((settings.scans_dir / sid / "sfm_priors.json").read_text())
    assert priors["virtual"] is True
    assert priors["camera_intrinsics"] == sim_scan.SIM_INTRINSICS.as_dict()
    assert all(img["virtual"] for img in priors["images"])
    assert priors == build_sfm_priors(sid)
    assert len(list((settings.scans_dir / sid / "photos").glob("*.jpg"))) == 12

    # The mesh: served, named VIRTUAL, roughly the size of the part.
    glb = client.get(f"/scans/{sid}/simulated/mesh.glb")
    assert glb.status_code == 200 and glb.content[:4] == b"glTF"
    ply = settings.scans_dir / sid / "virtual" / "VIRTUAL_mesh.ply"
    mesh = trimesh.load(ply)
    ext = np.ptp(mesh.vertices, axis=0)
    assert np.allclose(ext[:2], 50, atol=3) and abs(ext[2] - 30) < 3
    assert "NOT A REAL CAPTURE" in (settings.scans_dir / sid / "virtual" /
                                    "README_VIRTUAL.txt").read_text()
    assert client.get(f"/scans/{sid}/simulated/report.json").json()["status"] == "done"

    # The archive carries the simulated outputs too.
    names = zipfile.ZipFile(io.BytesIO(client.get(f"/scans/{sid}/download").content)).namelist()
    assert "virtual/VIRTUAL_mesh.glb" in names
    assert "virtual/README_VIRTUAL.txt" in names


def test_upload_refusals(env):
    client = env
    r = client.post("/scans/simulate", files={"file": ("notes.txt", b"hi", "text/plain")})
    assert r.status_code == 415
    r = client.post("/scans/simulate", files={"file": ("bad.stl", b"not a model", "model/stl")})
    assert r.status_code == 202
    job = _wait(client, r.json()["job_id"])
    assert job["status"] == "failed" and job["error"]
    assert client.get("/scans/nope/simulated/mesh.glb").status_code == 404


# ── guided demo: board phase, measurement, pacing, stop ──────────────────


def _box_upload(client: TestClient, **form) -> dict:
    box = trimesh.creation.box(extents=(40.0, 30.0, 50.0))
    r = client.post("/scans/simulate",
                    files={"file": ("box.stl", _stl_bytes(box), "model/stl")},
                    data={"units": "mm", **form})
    assert r.status_code == 202, r.text
    return r.json()


def test_guided_board_phase_measures_the_model(env):
    client = env
    job = _wait(client, _box_upload(client, guided="true", pace_s="0")["job_id"])
    assert job["status"] == "done", job
    assert job["progress"] == 100.0
    assert job["preview_mesh"].endswith("/simulated/mesh.glb")
    assert client.get(job["preview_mesh"]).content[:4] == b"glTF"
    board = job["board"]
    assert board["views_done"] == board["views"] == sim_scan.BOARD_VIEWS
    # Real ChArUco detection finds the rendered board in (nearly) every view,
    # and the pose it solves agrees with the pose the frame was rendered from.
    assert board["located"] >= sim_scan.BOARD_VIEWS - 2
    assert board["pose_error_mm"] < 2.0
    assert board["pose_error_deg"] < 0.5
    # The model measured through the board-estimated poses matches the CAD.
    for measured, cad in zip(board["measured_size_mm"], (40.0, 30.0, 50.0)):
        assert abs(measured - cad) < 3.0, board

    scan_id = job["scan_id"]
    manifest = client.get(f"/scans/{scan_id}").json()
    sim = manifest["simulation"]
    assert sim["virtual"] is True and sim["guided"] is True
    assert sim["board"]["located"] == board["located"]
    view = client.get(f"/scans/{scan_id}/simulated/board/VIRTUAL_board_00.jpg")
    assert view.status_code == 200
    exif = Image.open(io.BytesIO(view.content)).getexif()
    assert "VIRTUAL SCAN" in exif.get(0x010E, "")
    assert client.get(f"/scans/{scan_id}/simulated/board/../../manifest.json").status_code == 404
    readme = client.get(f"/scans/{scan_id}/simulated/README.txt").text
    assert "VIRTUAL SCAN" in readme


def test_guided_run_is_paced_and_can_be_stopped(env):
    client = env
    started = _box_upload(client, guided="true", pace_s="600")
    t0 = time.monotonic()
    job = started
    while time.monotonic() - t0 < 60:
        job = client.get(f"/scans/simulate/jobs/{started['job_id']}").json()
        if job["done"] >= 1 and job["progress"] > 0:
            break
        time.sleep(0.2)
    # Paced: a 600 s run has processed one frame and is waiting out its slot,
    # with the progress tied to the frames done, not the clock.
    assert job["status"] == "running"
    assert job["phase"] == "board" and job["current"]["kind"] == "board"
    assert 0 < job["progress"] <= 100 * sim_scan._W_BOARD * 2 / sim_scan.BOARD_VIEWS
    assert job["eta_s"] > 500
    assert job["latest_frame"].endswith(".jpg")
    # The board views measure the model; the model itself builds up from
    # the scan shots, so there is nothing to show yet.
    assert job["preview_mesh"] is None

    r = client.post(f"/scans/simulate/jobs/{started['job_id']}/cancel")
    assert r.status_code == 200
    job = _wait(client, started["job_id"], timeout=30)
    assert job["status"] == "failed" and "stopped" in job["error"]
    sim = client.get(f"/scans/{job['scan_id']}").json()["simulation"]
    assert sim["status"] == "failed" and sim["virtual"] is True


def test_guided_rejects_a_silly_pace(env):
    box = trimesh.creation.box(extents=(10.0, 10.0, 10.0))
    r = env.post("/scans/simulate",
                 files={"file": ("box.stl", _stl_bytes(box), "model/stl")},
                 data={"guided": "true", "pace_s": "99999"})
    assert r.status_code == 422


def test_scans_from_before_the_rename_still_serve(env, tmp_path):
    """A scan saved under simulated/SIMULATED_* (before "virtual") still serves."""
    import storage
    from models import CreateScanReq, EncoderZero, Geometry

    created = storage.create_scan(CreateScanReq(
        geometry=Geometry(arm_radius_mm=0, camera_offset_mm=0, base_height_mm=0),
        encoder_zero=EncoderZero(az_zero_raw_deg=0, el_zero_raw_deg=0)))
    storage.write_manifest(created.model_copy(update={"simulation": {"simulated": True}}))
    old = settings.scans_dir / created.scan_id / "simulated"
    (old / "board").mkdir(parents=True)
    (old / "README_SIMULATED.txt").write_text("SIMULATED SCAN - NOT A REAL CAPTURE")
    (old / "board" / "SIMULATED_board_00.jpg").write_bytes(b"\xff\xd8")
    r = env.get(f"/scans/{created.scan_id}/simulated/README.txt")
    assert r.status_code == 200 and "NOT A REAL CAPTURE" in r.text
    assert env.get(f"/scans/{created.scan_id}/simulated/board/SIMULATED_board_00.jpg"
                   ).status_code == 200
