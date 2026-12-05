"""The server ↔ firmware contract, checked against the firmware SOURCE.

No board is needed: every `EspProxy` call is sent to a recording stand-in,
and each request it makes is then looked up in `firmware/main/`:

  * the (method, path) must be registered in `orbiter_main.c`'s URI table;
  * every JSON key the server sends must be one that path's handler in
    `http_handlers.c` actually reads.

A renamed field on either side (say `step_hz` → `rate_hz`) would otherwise
only show on the rig, as a firmware that silently takes its default.
"""

from __future__ import annotations

import asyncio
import json
import re
from pathlib import Path

import httpx
import pytest

from esp_proxy import esp
from orbiter_model import model
from drive import axes_info

FW = Path(__file__).resolve().parents[2] / "firmware" / "main"

pytestmark = pytest.mark.skipif(not (FW / "orbiter_main.c").exists(),
                                reason="firmware sources not in this checkout")

STATE = {"state": "idle", "motors_enabled": True, "spinning_az": False, "spinning_el": False,
         "azimuth": {"angle_deg": 1.0}, "elevation": {"angle_deg": 2.0},
         "calibration": {"az_zero_raw_deg": 0.0, "el_zero_raw_deg": 138.296},
         "motor_cal": {"active": False,
                       "az": {"valid": True, "steps_per_deg": 61.2, "max_speed_dps": 40.0,
                              "dir_sign": -1},
                       "el": {"valid": True, "steps_per_deg": 90.0, "max_speed_dps": 6.0,
                              "dir_sign": 1}}}


def _uri_table() -> dict[tuple[str, str], str]:
    """(METHOD, path) → handler function name, from orbiter_main.c."""
    src = (FW / "orbiter_main.c").read_text(encoding="utf-8")
    rows = re.findall(r'\.uri\s*=\s*"([^"]+)"\s*,\s*\.method\s*=\s*HTTP_(\w+)\s*,'
                      r'\s*\.handler\s*=\s*(\w+)', src)
    return {(method, uri): handler for uri, method, handler in rows}


def _handler_keys() -> dict[str, set[str]]:
    """Handler function name → the JSON keys its body reads."""
    src = (FW / "http_handlers.c").read_text(encoding="utf-8")
    out: dict[str, set[str]] = {}
    for m in re.finditer(r"^esp_err_t\s+(\w+)\s*\(httpd_req_t \*req\)\s*\{", src, re.M):
        start = m.end()
        nxt = re.search(r"^esp_err_t\s+\w+\s*\(httpd_req_t \*req\)\s*\{", src[start:], re.M)
        body = src[start:start + nxt.start()] if nxt else src[start:]
        keys = set(re.findall(r'json_\w+\(\s*body\s*,\s*"(\w+)"', body))
        keys |= set(re.findall(r'strstr\(\s*body\s*,\s*"\\"(\w+)\\""\s*\)', body))
        out[m.group(1)] = keys
    return out


class Recorder:
    def __init__(self) -> None:
        self.requests: list[tuple[str, str, dict]] = []

    def __call__(self, req: httpx.Request) -> httpx.Response:
        raw = req.read()
        try:
            body = json.loads(raw) if raw and req.method == "POST" and req.url.path != "/ota" else {}
        except ValueError:
            body = {}
        self.requests.append((req.method, req.url.path, body))
        path = req.url.path
        if path == "/state":
            return httpx.Response(200, json=STATE)
        if path in ("/move", "/motor/calibrate"):
            return httpx.Response(202, json={"status": "accepted", "task_id": 1})
        if path == "/calibrate/el_sign":
            return httpx.Response(200, json={"status": "ok", "el_sign": body.get("sign")})
        if path == "/calibrate":
            return httpx.Response(200, json={"status": "ok", "az_zero_raw_deg": 0.0,
                                             "el_zero_raw_deg": 0.0})
        return httpx.Response(200, json={"status": "ok"})


@pytest.fixture
def rec(tmp_path, monkeypatch):
    from config import settings
    # Model updates persist; keep them out of the checkout's data/ folder.
    monkeypatch.setattr(settings, "storage_dir", tmp_path)
    saved = {k: getattr(model, k) for k in ("move_hz_max_az", "move_hz_max_el",
                                             "encoder_zero")}
    fake = Recorder()
    mk = lambda: httpx.AsyncClient(transport=httpx.MockTransport(fake),  # noqa: E731
                                   base_url="http://esp.test")
    monkeypatch.setattr(esp, "_client", mk())
    monkeypatch.setattr(esp, "_stop_client", mk)
    monkeypatch.setattr(esp, "_http_lock", asyncio.Lock(), raising=False)
    monkeypatch.setattr(esp, "base_url", "http://esp.test")
    monkeypatch.setattr(esp, "_state_seen", False)
    yield fake
    model.update(motor_cal=None, axes=axes_info(), spinning_az=False, spinning_el=False,
                 **saved)


def _exercise() -> None:
    async def run() -> None:
        await esp.fetch_state()
        esp.apply_motor_calibration({"run": {"active": False}, **STATE["motor_cal"]})
        model.update(move_hz_max_az=900, move_hz_max_el=200)
        await esp.move(azimuth_deg=10.0, elevation_deg=5.0)
        await esp.calibrate("el", "current")
        await esp.calibrate("both", "explicit", az_raw_deg=1.0, el_raw_deg=2.0)
        await esp.motors(True)
        await esp.set_el_sign(-1)
        await esp.spin("az", "cw", 600)
        await esp.spin_stop("az")
        await esp.motor_calibrate("az", arm_removed=False)
        await esp.motor_calibrate_cancel()
        await esp.motor_compensation("az", enabled=True)
        await esp.reboot()
        for path in ("/health", "/test/encoder", "/motor/calibration"):
            await esp.get_json(path)
    asyncio.run(run())


def test_every_request_the_server_makes_is_a_firmware_route(rec) -> None:
    _exercise()
    table = _uri_table()
    assert table, "no URI table parsed from orbiter_main.c"
    sent = {(m, p) for m, p, _ in rec.requests}
    missing = sorted(r for r in sent if r not in table)
    assert not missing, f"server calls routes the firmware does not register: {missing}"
    # And the ones we meant to cover were all reached.
    for route in [("POST", "/move"), ("POST", "/calibrate"), ("POST", "/motors"),
                  ("POST", "/calibrate/el_sign"),
                  ("POST", "/spin"), ("POST", "/spin/stop"), ("POST", "/motor/calibrate"),
                  ("POST", "/motor/calibrate/cancel"), ("POST", "/motor/compensation"),
                  ("POST", "/reboot"), ("GET", "/state"), ("GET", "/health"),
                  ("GET", "/test/encoder"), ("GET", "/motor/calibration")]:
        assert route in sent, route


def test_every_field_the_server_sends_is_read_by_the_firmware(rec) -> None:
    _exercise()
    table, keys = _uri_table(), _handler_keys()
    problems = []
    for method, path, body in rec.requests:
        if method != "POST" or not body:
            continue
        handler = table[(method, path)]
        unread = set(body) - keys.get(handler, set())
        if unread:
            problems.append(f"{path} ({handler}) ignores {sorted(unread)}")
    assert not problems, "; ".join(problems)


def test_ota_route_is_registered() -> None:
    assert ("POST", "/ota") in _uri_table()


def test_the_log_websocket_path_matches() -> None:
    src = (FW / "orbiter_main.c").read_text(encoding="utf-8")
    assert 'log_bus_register_ws(server, "/ws/log")' in src
    assert esp._ws_url.endswith("/ws/log")


def test_set_el_sign_command_validates_and_updates_the_model(rec) -> None:
    import commands
    for bad in ({}, {"sign": 0}, {"sign": 2}, {"sign": "up"}, {"sign": 0.5}):
        with pytest.raises(commands.CommandError):
            asyncio.run(commands.dispatch("set_el_sign", bad))
    assert not [r for r in rec.requests if r[1] == "/calibrate/el_sign"]
    asyncio.run(commands.dispatch("set_el_sign", {"sign": -1}))
    assert rec.requests[-1] == ("POST", "/calibrate/el_sign", {"sign": -1})
    assert model.encoder_zero["el_sign"] == -1
