"""The phone-camera session workflow end to end, with no hardware.

A stand-in IP Webcam answers `/photo.jpg`; the rig is offline (or simulated
online by setting the model's live fields — no firmware is called). Covers:
the camera URL setting and its validation, a manual session from `new_scan`
through `take_shot` to the manifest on disk, which scan each capture lands
in, the REST routes the Library uses (list, read, thumbnails, full image,
meta, notes, zip, SfM priors, delete), and the rig-offline marking.
"""

from __future__ import annotations

import asyncio
import io
import json
import zipfile

import httpx
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from PIL import Image

import camera_io
import commands
import scan_task
from config import settings
from orbiter_model import model
from routes import captures, command, photos, scans

BASE = "http://phone.test:8080"


def _jpeg(w: int = 640, h: int = 480) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", (w, h), (90, 120, 150)).save(buf, "JPEG")
    return buf.getvalue()


class FakeIPWebcam:
    """IP Webcam as camera_io sees it: no /status, stills on /photo.jpg."""

    def __init__(self) -> None:
        self.jpeg = _jpeg()
        self.down = False
        self.calls: list[str] = []

    def __call__(self, req: httpx.Request) -> httpx.Response:
        self.calls.append(req.url.path)
        if self.down:
            raise httpx.ConnectError("unreachable", request=req)
        if req.url.path == "/photo.jpg":
            return httpx.Response(200, content=self.jpeg, headers={"content-type": "image/jpeg"})
        return httpx.Response(404, text="Not found")


@pytest.fixture
def env(tmp_path, monkeypatch):
    monkeypatch.setattr(settings, "storage_dir", tmp_path)
    phone = FakeIPWebcam()
    transport = httpx.MockTransport(phone)
    monkeypatch.setattr(camera_io, "_client", lambda: httpx.AsyncClient(transport=transport))
    monkeypatch.setattr(camera_io, "_PHOTO_BACKOFF_S", 0.0, raising=False)
    camera_io._node_cache.clear()
    camera_io._caps_cache.clear()
    saved = {k: getattr(model, k) for k in (
        "camera_url", "camera_preset", "esp_online", "az", "el", "esp_ip",
        "current_scan_id", "captures", "loaded_captures", "loaded_scan_id")}
    model.update(camera_url=BASE, camera_preset="native", esp_online=False, az=0.0, el=0.0,
                 current_scan_id=None, captures=[])
    app = FastAPI()
    for r in (scans, photos, captures, command):
        app.include_router(r.router)
    yield phone, TestClient(app)
    model.update(**saved)
    camera_io._node_cache.clear()
    camera_io._caps_cache.clear()


def run(name: str, args: dict | None = None):
    return asyncio.run(commands.dispatch(name, args or {}))


# ── camera URL setting ─────────────────────────────────────────────────────

@pytest.mark.parametrize(("typed", "stored"), [
    ("http://192.168.1.51:8080", "http://192.168.1.51:8080"),
    ("  192.168.1.51:8080 ", "http://192.168.1.51:8080"),   # as shown on the phone
    ("phone.local:8080/", "http://phone.local:8080/"),
    ("https://cam.example:8443", "https://cam.example:8443"),
    ("", ""),                                                # clears the camera
])
def test_camera_url_is_normalised(env, typed, stored) -> None:
    assert run("set_endpoints", {"camera_url": typed}) == {"camera_url": stored}
    assert model.camera_url == stored
    if stored:
        assert camera_io.camera_base() == stored.rstrip("/")


@pytest.mark.parametrize("bad", ["ftp://phone:21", "http://", "rtsp://1.2.3.4/x",
                                 "http://1.2.3.4:notaport"])
def test_an_unusable_camera_url_is_refused_and_not_stored(env, bad) -> None:
    with pytest.raises(commands.CommandError, match="camera_url"):
        run("set_endpoints", {"camera_url": bad})
    assert model.camera_url == BASE
    with pytest.raises(commands.CommandError):
        run("set_camera_url", {"url": bad})


def test_the_http_command_route_reports_a_bad_url_as_400(env) -> None:
    _, client = env
    r = client.post("/command/set_endpoints", json={"camera_url": "ftp://x"})
    assert r.status_code == 400 and "http" in r.json()["detail"]


@pytest.mark.parametrize(("typed", "stored"), [
    ("192.168.1.42", "192.168.1.42"), ("http://192.168.1.42/", "192.168.1.42"),
    ("orbiter.local:80", "orbiter.local:80")])
def test_esp_host_is_normalised(env, typed, stored, monkeypatch) -> None:
    import discovery
    monkeypatch.setattr(discovery, "sync_to_model", lambda: asyncio.sleep(0))
    assert run("set_endpoints", {"esp_ip": typed})["esp_ip"] == stored


def test_a_bad_esp_host_is_refused(env) -> None:
    with pytest.raises(commands.CommandError, match="esp_ip"):
        run("set_endpoints", {"esp_ip": "192.168.1.42/state"})


# ── a manual session ────────────────────────────────────────────────────────

def test_manual_session_end_to_end(env) -> None:
    phone, client = env
    sid = run("new_scan")["scan_id"]
    first = run("take_shot")
    second = run("take_shot")
    assert first["scan_id"] == second["scan_id"] == sid
    run("save_scan_notes", {"notes": "bench test"})
    assert run("save_scan")["saved"] is True
    assert phone.calls.count("/photo.jpg") == 2

    # Listed, with both captures, in the scan they were taken in.
    listed = {s["scan_id"]: s for s in client.get("/scans").json()}
    assert listed[sid]["captures_count"] == 2
    man = client.get(f"/scans/{sid}").json()
    assert [c["index"] for c in man["captures"]] == [0, 1]
    assert man["notes"] == "bench test"
    ids = [c["capture_id"] for c in man["captures"]]
    assert ids[0] != ids[1]

    # Media and metadata are served for each capture.
    for i, cid in enumerate(ids):
        full = client.get(f"/captures/{cid}/full")
        assert full.status_code == 200 and full.content[:2] == b"\xff\xd8"
        for tier in ("thumb", "thumb/small", "thumb/tiny"):
            assert client.get(f"/captures/{cid}/{tier}").status_code == 200
        assert client.get(f"/scans/{sid}/photos/{i}/thumb").status_code == 200
        meta = client.get(f"/captures/{cid}/meta").json()
        assert meta["index"] == i and meta["rig_online"] is False
        assert (meta.get("stored_width"), meta.get("stored_height")) in ((640, 480), (None, None))

    # The zip carries the manifest and both photos.
    z = zipfile.ZipFile(io.BytesIO(client.get(f"/scans/{sid}/download").content))
    names = z.namelist()
    assert any(n.endswith("manifest.json") for n in names)
    assert sum(n.lower().endswith(".jpg") for n in names) >= 2

    # A new session leaves the old one intact and starts empty.
    sid2 = run("new_scan")["scan_id"]
    assert sid2 != sid and model.captures == []
    run("take_shot")
    assert len(client.get(f"/scans/{sid}").json()["captures"]) == 2
    assert len(client.get(f"/scans/{sid2}").json()["captures"]) == 1


def test_offline_shots_are_marked_and_flagged_in_the_priors(env) -> None:
    _, client = env
    sid = run("new_scan")["scan_id"]
    run("take_shot")                                   # rig offline
    model.update(esp_online=True, az=90.0, el=30.0)    # as if /state had answered
    run("take_shot")
    run("save_scan")
    caps = client.get(f"/scans/{sid}").json()["captures"]
    assert [c["rig_online"] for c in caps] == [False, True]
    assert (caps[1]["az_deg"], caps[1]["el_deg"]) == (90.0, 30.0)

    model.update(current_scan_id=None)                 # the Library exports a saved scan
    r = client.post(f"/scans/{sid}/sfm_priors")
    assert r.status_code == 200 and r.json()["photos_ready"] == 2
    priors = json.loads((settings.scans_dir / sid / "sfm_priors.json").read_text())
    assert priors["offline_poses"] == 1
    flags = [img.get("pose_from_encoders", True) for img in priors["images"]]
    assert flags == [False, True]


def test_a_dead_camera_fails_the_shot_and_stores_nothing(env) -> None:
    phone, client = env
    sid = run("new_scan")["scan_id"]
    phone.down = True
    with pytest.raises(Exception):
        run("take_shot")
    assert model.captures == []
    assert client.get(f"/scans/{sid}").json()["captures"] == []


def test_no_camera_url_fails_the_shot(env) -> None:
    run("new_scan")
    model.update(camera_url="")
    with pytest.raises(Exception, match="(?i)camera"):
        run("take_shot")


def test_the_active_session_is_protected_from_rest_deletes(env) -> None:
    _, client = env
    sid = run("new_scan")["scan_id"]
    run("take_shot")
    cid = model.captures[0]["capture_id"]
    assert client.delete(f"/scans/{sid}/photos/{cid}").status_code == 409
    model.update(current_scan_id=None)
    assert client.delete(f"/scans/{sid}").status_code == 200
    assert client.get(f"/scans/{sid}").status_code == 404
    # The capture bytes stay in the immutable pool until a GC sweep.
    assert client.get(f"/captures/{cid}/full").status_code == 200


def test_unknown_scan_is_404(env) -> None:
    _, client = env
    assert client.get("/scans/nope").status_code == 404
    assert client.post("/scans/nope/sfm_priors").status_code == 404


def test_the_env_camera_url_seeds_an_empty_model(env, monkeypatch) -> None:
    model.update(camera_url="")
    monkeypatch.setattr(settings, "camera_url", "192.168.1.51:8080")
    assert commands.seed_camera_url_from_settings() == "http://192.168.1.51:8080"
    assert model.camera_url == "http://192.168.1.51:8080"
    # A URL the operator stored is never overwritten by the env default.
    monkeypatch.setattr(settings, "camera_url", "http://10.0.0.9:8080")
    assert commands.seed_camera_url_from_settings() is None
    assert model.camera_url == "http://192.168.1.51:8080"
    # A malformed env value is ignored, not stored.
    model.update(camera_url="")
    monkeypatch.setattr(settings, "camera_url", "ftp://nope")
    assert commands.seed_camera_url_from_settings() is None and model.camera_url == ""


def test_a_blank_esp_ip_in_the_env_means_mdns(monkeypatch) -> None:
    from config import Settings
    monkeypatch.setenv("ORBITER_ESP_IP", "")
    assert Settings(_env_file=None).esp_ip == "orbiter.local"
    monkeypatch.setenv("ORBITER_ESP_IP", " 192.168.1.42 ")
    assert Settings(_env_file=None).esp_ip == "192.168.1.42"
