# Software guide: running and testing Orbiter without the hardware

This page is for whoever works on the software while the scanner is being
built. It says how to install and start every part, how to test each part
without the ESP32, motors, encoders, laser or stereo cameras, and what to do,
in order, once the hardware is on the bench.

The README stays the full reference; this page links into it.

## 0. What talks to what

Two capture workflows live in this repo. Keep them apart:

| Workflow | Camera | Software | What it produces |
|---|---|---|---|
| **Turntable photo session** (the main one) | One Android phone running **IP Webcam** (or the rig's CameraStreamer capture-node app) | `server/` + `ui/` (+ `firmware/` on the ESP32) | A scan: photos with an (az, el) pose each, `manifest.json`, `sfm_priors.json` for COLMAP |
| **Binocular laser-stripe scanner** | Two UVC cameras behind **camserver** (a separate program, not in this repo) and a line laser | `native/` (the Native CV Workbench), which reads its settings from `server/` | A coloured point cloud, a photo session, and `orbiter-recon`'s textured mesh |

The phone is **not** one of the stereo cameras. The workbench never reads
`camera_url`, and the web UI's phone settings do not affect it.

## 1. Install

Python 3.11 or newer, Node 20 or newer.

```bash
# from the repo root
python -m venv .venv
source .venv/bin/activate              # Windows: .venv\Scripts\activate
pip install -e "./server[dev]"         # server + pytest
pip install -e ./native                # the workbench (needs ./server installed too)

cd ui && npm ci && cd ..
```

On a headless Linux box the workbench and its tests need the Qt/GL system
libraries: `sudo apt install libegl1 libgl1 libxkbcommon0 libfontconfig1 libdbus-1-3`.

## 2. Start Orbiter (server + web UI)

```bash
# terminal 1: the server, on :8000; data goes to ./data under the current folder
cd server
uvicorn orbiter_server.app:app --reload --port 8000

# terminal 2: the web UI, on :5173 (Vite proxies the API to :8000)
cd ui
npm run dev
```

Open <http://localhost:5173>. With no ESP32 the top bar shows **ESP** red and
the firmware panels say "firmware not reachable". That is expected and safe:
on start the server only reads from the firmware (`GET /state`, the `/ws/log`
stream).

Or everything in Docker: `cd docker && cp .env.example .env`, set `ESP32_IP`
and `CAMERA_URL` (both optional), `docker compose up`.

Configuration, in order of precedence:

1. what you set in the web UI (stored in `<storage>/orbiter_state.json`);
2. environment variables / `server/.env` (`ORBITER_ESP_IP`, `ORBITER_CAMERA_URL`,
   `ORBITER_STORAGE_DIR`, ...: README §11.3); `docker/.env`'s `ESP32_IP` and
   `CAMERA_URL` map onto these;
3. built-in defaults (`orbiter.local` for the ESP32, no camera).

## 3. Connect the Android phone (IP Webcam)

1. Install **IP Webcam** on the phone, put the phone on the same Wi-Fi as
   the computer, and press **Start server** in the app. It shows an address
   like `http://192.168.1.51:8080`.
2. In the web UI open **Machine config** and type that address into
   **Camera URL** (the scheme can be left out: `192.168.1.51:8080` becomes
   `http://192.168.1.51:8080`). Only `scheme://host:port` is used. A URL that
   is not `http`/`https` or has no host is refused, with the reason in the log
   panel.
3. The **Camera** thumbnail in the Scaner tab turns live and reads
   `IP WEBCAM`. `GET /camera/stream/status` shows the connection and the last
   error.

What the server uses on the phone: `/photo.jpg` for stills, `/video` for the
live preview, `/sensors.json` for the phone tilt, `/settings/focus_distance`
and `/focus`/`/nofocus` for the focus lock.

**A still that fails, fails the shot.** No placeholder image is ever saved.

**Shots with the ESP32 offline** are saved, but marked `rig_online: false`.
Their az/el are not encoder readings. The Scaner tab says so,
`sfm_priors.json` flags them `pose_from_encoders: false`, and
`colmap/sfm_priors_to_colmap.py` leaves them out of the priors.

Inside Docker, `localhost` is the container. Always use the phone's LAN IP.

### Without a phone

`tools/fake_ipwebcam.py` serves IP Webcam's endpoints with synthetic frames:

```bash
python tools/fake_ipwebcam.py --port 8080      # --fail-photos to test the error path
# Machine config -> Camera URL = http://127.0.0.1:8080
```

With it you can create a session, take shots, save, browse the Library, export
SfM priors and download the zip, with no hardware at all. The images carry no
geometry, so they are no use for reconstruction.

### Virtual scan from a model file

For demos, and for working on the reconstruction side without motors,
encoders or a phone: **Library → Virtual scan**. Pick an STL, OBJ,
GLB/glTF, PLY or OFF file and press **Run virtual scan** (units, fit, up axis and aim are under **options**). The server
(`sim_scan.py`, `POST /scans/simulate`):

1. stands the model on the 120 mm platform, centred on the AZ axis (units:
   glTF is metres, everything else mm; `auto` fits implausible sizes to
   100 mm, or set **units** / **fit to** yourself; **up** is Y for
   GLB/glTF/OBJ and Z for STL/PLY/OFF unless you say otherwise);
2. walks the current **Motion planner** path and, at each point, takes the
   camera pose the rig would record (`camera_pose_at` with the rig's current
   geometry, calibrated or not). With **aim at the model** on (default) the
   camera stays where the rig puts it but turns to face the model, as an
   operator would aim the phone; off, it keeps the rig's own optical axis;
3. renders a 1280×720 frame there (numpy rasteriser, speckled surface so a
   matcher has features, room light, sensor noise) and stores it through the
   normal capture path: pool, thumbnails, manifest;
4. writes `sfm_priors.json` and `photos/` as **Export SfM priors** would, so the
   session can also go through the real COLMAP chain;
5. fuses the renderer's depth (with MVS-like noise and grazing samples
   dropped) into a TSDF and meshes it: `scans/<id>/virtual/VIRTUAL_mesh.glb`
   and `.ply`, shown in the Library with downloads.

A 73-shot plan takes about a minute. **It is labelled virtual everywhere it is saved**:
the manifest's `simulation` block (`"virtual": true`) and `virtual` tag,
`simulated: true` on every capture, `"virtual": true` in `sfm_priors.json`
(`sfm_priors_to_colmap.py` warns), VIRTUAL SCAN in the EXIF of every JPEG,
the `VIRTUAL_*` file names and `README_VIRTUAL.txt`, which says in full that
it was rendered from a CAD model. The Library page itself stays plain: a
small VIRTUAL badge on the scan row and on its mesh, no source file name.
(Scans made before the rename keep their `simulated/SIMULATED_*` files and
still load.) The poses
are exact by construction and the mesh is not reconstructed from the photos,
so it says nothing about the rig's accuracy.

**Guided demo…** runs the same virtual scan as a walk-through, for showing
the scanner while the motors and encoders are not working:

1. Setup prompts, one at a time: lay the ChArUco board on the platform, put
   the model on it, connect the phone (ticked off by itself when the stream is
   live), place the camera to the right, tilt it until the board is in view,
   switch the line laser on and tilt it across the model.
2. The model stands on a rendered ChArUco board (the one configured for
   calibration). The run starts with 12 views of it on the board; OpenCV
   finds the board in each, solves the camera pose from it and measures the
   model through that pose. The demo shows the measured size. Then the Motion planner's path is rendered as usual.
3. The run is paced to about 4.5 minutes (`pace_s`, default 270). Each frame
   gets a slot, and the prompt says where to move the rig for it ("rotate the
   platform +20° to 40°", "tilt the camera arm up to 30°"). The percentage
   only reaches a frame's mark once that frame has been rendered and
   processed. The live phone feed is on the left. If the phone's stream is
   down, **Use this computer's camera** shows a local camera instead;
   otherwise you see the newest render, labelled virtual. The model builds up
   on the right, layer by layer from the platform: every 2 s the server
   writes the mesh fused from the shots so far, cut at a height that rises
   with the scan's progress (`virtual/VIRTUAL_progress.glb`), so it is whole
   only at 100 %.
4. At 100 % **Execute** shows the generated mesh. **Stop** cancels the run
   (`POST /scans/simulate/jobs/{id}/cancel`); the scan stays, marked failed.

The guided run is still a virtual scan, labelled as above. Its board views
are saved as `virtual/board/VIRTUAL_board_NN.jpg`, and the measurement is
under `simulation.board` in the manifest.

## 4. Use the Native CV Workbench

```bash
orbiter-native --server http://localhost:8000
```

The workbench is a client of the Orbiter server. It polls `GET /config` every
couple of seconds for the ChArUco board, which camera is which eye, the
camserver address and any stored calibration.

| What you see | Why | What to do |
|---|---|---|
| `ORBITER SERVER UNREACHABLE — START orbiter-server OR CHECK --server` | Nothing answers at `--server`. (Older builds said "NO BOARD SPEC FROM THE SERVER — SET THE BOARD IN THE WEB UI" here, which was misleading: the board was never the problem.) | Start the server first (§2), or pass the right `--server` URL. |
| `NO BOARD SPEC FROM THE SERVER — SET THE BOARD IN THE WEB UI` | The server answers but its board fields are unusable. | Machine config → Step 3 · ChArUco board. The default is 8×8, DICT_5X5_100, 36 mm / 26.64 mm. Measure your printed board. |
| Both camera panels offline / `LEFT AND RIGHT CAMERA OFFLINE — CHECK CAMSERVER` | No camserver, or no cameras chosen. The default camserver address, `http://192.168.0.222:8088`, is the original author's LAN, not yours. | Run camserver with the two UVC cameras, then in the web UI's **Stereo** tab set its host, pick the LEFT and RIGHT camera and **Apply**. |

Without the stereo cameras and camserver, the workbench can only be started
and its tests run. Calibration, scanning and photo capture need the cameras.

## 5. Prepare and compile the firmware

The firmware is an ESP-IDF v6 project. The easiest build needs Docker and
no local toolchain:

```bash
cd firmware
docker run --rm -v "$PWD:/project" -w /project espressif/idf:release-v6.0 \
    bash -c "idf.py set-target esp32 && idf.py build"
```

The output is `build/orbiter.bin`. `build/` and `sdkconfig` are gitignored.

Before flashing a real board, set the Wi-Fi credentials and the **Board
wiring** in `idf.py menuconfig` → Orbiter Configuration (README §10.2).
Only two wirings exist: the jumper-wire bench (`ORBITER_BOARD_WIRED`) and the
Orbiter-Simple carrier (`ORBITER_BOARD_SIMPLE`). The v3 **Factory F0.7** board
is a draft and has **no** pin profile in the firmware. Do not guess one.

If the build machine cannot reach `components.espressif.com` (the mDNS
component comes from there), vendor the component from
`github.com/espressif/esp-protocols` at tag `mdns-v1.11.1` and point an
`override_path` at it in a scratch copy of `main/idf_component.yml`. That is
how it was compiled for this guide. Do not commit that change.

## 6. Test each part

| Part | Command | Needs hardware? |
|---|---|---|
| Server (API, sessions, storage, camera client, commands, calibration maths, firmware proxy) | `cd server/orbiter_server && pytest -q` | No |
| Phone session workflow (IP Webcam stand-in → manifest → Library routes) | `pytest -q test_session_workflow.py` (in `server/orbiter_server`) | No |
| Server ↔ firmware contract (every route and JSON field the server sends exists in the firmware source) | `pytest -q test_firmware_contract.py` | No |
| Native workbench (calibration flow, stripe detection, stereo maths, reconstruction runner with a fake COLMAP) | `cd native && QT_QPA_PLATFORM=offscreen pytest -q` | No (GPU and OpenGL tests skip without them) |
| Web UI | `cd ui && npx tsc -b && npx vite build` | No |
| Firmware | the Docker build in §5 | No (compiling only) |
| Reconstruction for real | `orbiter-recon --session <dir> --check`, then `orbiter-recon --session <dir>` | Docker + the `colmap/colmap` image; a real session from the stereo rig |

What these tests do **not** prove: that motors turn the right way, that
encoders read the right sign, that the phone focuses, that the laser is
visible, or that a calibration is accurate. Those need the rig (§8).

## 7. What still needs hardware, and why

| Feature | Status in software | Needs |
|---|---|---|
| Moves, jog, spin, speed knobs | Implemented and tested against a mock firmware; the server refuses EL outside −25…+90° and moves before motor calibration | ESP32 + drivers + motors |
| Encoder readout, zero, EL sign | Implemented; the EL-sign setting is now in Machine config → Step 2 | AS5600s + magnets |
| Motor self-calibration | Implemented in firmware and UI | The motors; EL needs the arm **removed** (full turns) |
| Geometry (ChArUco hand-eye) calibration | Implemented, solver tested on synthetic data | Rig, phone, printed board |
| Automated scan (motion planner) | Implemented, tested with a mocked rig and phone | Rig + phone |
| Phone stills / preview | Implemented, tested with a stand-in | The phone |
| Laser on/off from the ESP32 | **Not implemented anywhere.** The v3 head carries a 12×30 line laser, but no firmware route, no GPIO and no driver are defined for it; the F0.7 board that would switch it is a draft | A decision on how the laser is powered and switched (a GPIO and a driver), then a firmware route |
| Laser-stripe detection, laser-plane calibration | Implemented in `native/` and tested on synthetic frames | Stereo cameras + laser |
| Stereo calibration and scanning | Implemented in `native/` | Two UVC cameras + camserver |
| Reconstruction | `orbiter-recon` texture-only ran end to end in COLMAP 4.3 on a synthetic session; the dense mode needs a CUDA GPU | A real session |
| The v3 arm in the software | The software still models the v2 arm (`cad/v2/assembly/Orbiter.glb`) | A v3 rig model in the server (README "New in v0.5") |

## 8. When the hardware arrives

Do these in order. Each step needs the one before it.

1. **Decide the electronics.** If the teammates build the jumper-wire bench or
   Orbiter-Simple, the firmware pin maps exist (README §6). If they build the
   F0.7 board, its pin map has to be added to the firmware first.
2. **Flash over USB the first time:** `idf.py menuconfig` (Wi-Fi, board
   wiring, EL limits), `idf.py -p <port> flash monitor`, and write down the
   IP from the boot log. After that, use OTA (Firmware panel, or README §10.1).
3. **Point the server at it:** Machine config → ESP IP (or leave mDNS on).
   The top bar's ESP dot turns green.
4. **Encoders without power to the motors:** Firmware panel → encoder
   diagnostics. Both sensors should answer with a magnet detected, neither too
   weak nor too strong. Turn each axis by hand and watch the angle move.
5. **Motor calibration (Step 1):** AZ first. For EL, **remove the arm**
   and tick "the arm is off", because it turns full circles. This measures
   steps/°, direction and top speed. The drawings say a 7:1 AZ belt, but the
   bench measured 113:16. Use what the calibration measures.
6. **Zero the encoders (Step 2):** arm level, platform facing forward →
   **Zero EL**, **Zero AZ**. Then raise the arm by hand: `el (now)` must
   increase. If it falls, **Flip EL sign** and check again.
7. **First moves:** small jogs from the UI with a hand near the power switch.
   Then an absolute move inside the EL travel.
8. **Phone:** mount it at the end of the arm, set the Camera URL (§3), and
   check the preview and a **Take shot**. The shot should *not* say "rig
   offline".
9. **ChArUco board (Step 3):** print it, measure a square with a ruler, enter
   the real sizes.
10. **Geometry calibration (Step 4):** run it, then
    **Test calibration accuracy**.
11. **First real scan:** Motion planner → Start scan, Library → Export SfM
    priors → the COLMAP container (README §14).
12. **Stereo rig, if used:** start camserver, set it up in the Stereo tab, then
    `orbiter-native` → calibrate per eye, the pair, the laser plane, readout →
    scan → `orbiter-recon`.
