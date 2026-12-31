#!/usr/bin/env python3
"""SonicCam-64 Live Acoustic Camera (Functional Beamforming + Noise Squelch) & Web UI.

Streams simultaneously over the single USB-C cable:
  - Coaxial UVC camera (/dev/video0, MJPG 1280x720)
  - 64-channel 96 kS/s Sync FT245 FIFO acoustic beamforming (FT232HL)
  - Live SHT40 speed of sound & FPGA auto-boot via RP2040 (/dev/ttyACM0)

DSP Engine:
  - Eigen-cleaned Functional Beamforming (Dougherty, configurable nu=1..12) running at ~20+ fps
  - Eigenvalue coherence ratio + absolute dB Noise Squelch gate -> spotless silent-room video
  - Temporal EMA smoothing & Fluke-style feathered alpha heatmap overlay
"""
import os

# CRITICAL: prevent OpenBLAS thread-thrashing on small batched (20, 2352, 64) matmuls (56x faster!)
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import argparse
import base64
import collections
import hmac
import json
import math
import queue
import secrets
import threading
import time
import urllib.parse
from http import HTTPStatus
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import calib
import camera
import dsp
import extras
import modes
from soniccam_bringup import FRAME_LEN, parse_frames
from soniccam_link import rp2040_exec

ROOT = Path(__file__).resolve().parent.parent
CALIB_PATH = ROOT / "host" / "calibration.json"
CLIP_PATH = Path("/tmp/soniccam_calib_clip.npz")
SURVEY_PATH = ROOT / "host" / "survey.json"
SURVEY_MAX = 200
MICCAL_PATH = ROOT / "host" / "mic_cal.json"
CAMERA_PATH = ROOT / "host" / "camera.json"

FS = 96000.0
NFFT = 512
FREQS_ALL = np.fft.rfftfreq(NFFT, 1.0 / FS)

# Acoustic tangent-plane grid: tx = X/Z, ty = Y/Z (covers +/- 46 deg H, +/- 38 deg V)
TX_MAX = 1.05
TY_MAX = 0.78
GRID_NX = 56
GRID_NY = 42
GRID_TX = np.linspace(-TX_MAX, TX_MAX, GRID_NX)
GRID_TY = np.linspace(TY_MAX, -TY_MAX, GRID_NY)
MAX_STEER_BINS = 96  # precomputed per band (~115 MB at most)
TOP_BINS = 32        # strongest of those beamformed each update
REC_MAX = int(10 * FS)  # ponytail: raw recording held in RAM, 10 s cap

COLORMAPS = {
    "inferno": cv2.COLORMAP_INFERNO,
    "turbo": cv2.COLORMAP_TURBO,
    "jet": cv2.COLORMAP_JET,
    "hot": cv2.COLORMAP_HOT,
}


def default_homography(w=1280, h=720, fov_x_deg=76.0):
    """Default centered pinhole mapping from acoustic (tx, ty) -> image pixel (px, py)."""
    fx = (w / 2.0) / math.tan(math.radians(fov_x_deg / 2.0))
    fy = fx
    cx, cy = w / 2.0, h / 2.0
    return np.array([[fx, 0.0, cx], [0.0, -fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def grid_to_tangent_matrix():
    """3x3 matrix mapping acoustic grid pixel (gx, gy) -> (tx, ty)."""
    sx = (2.0 * TX_MAX) / (GRID_NX - 1)
    sy = (2.0 * TY_MAX) / (GRID_NY - 1)
    return np.array(
        [[sx, 0.0, -TX_MAX], [0.0, -sy, TY_MAX], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


M_GRID_TO_TAN = grid_to_tangent_matrix()


class SonicCamEngine:
    def __init__(self, camera_dev="/dev/video0", rp_port="/dev/ttyACM0", ftdi_url="ftdi://0x0403:0x6014/1", replay=None):
        self.replay = dsp.load_recording(replay) if replay else None
        if self.replay and float(self.replay["fs"]) != FS:
            raise ValueError("replay needs a 96 kS/s recording")
        self.rp_lock = threading.Lock()
        self.last_csm = None      # (S, freqs) of the latest update, for auto-focus / CLEAN-SC
        self.sources = []         # CLEAN-SC result
        self.sources_t = 0.0
        self.rec = None           # raw PCM chunks while recording
        self.rec_path = ""
        self.camera_dev = camera_dev
        self.rp_port = rp_port
        self.ftdi_url = ftdi_url
        self.running = True

        self.coords = self.replay["coords"] if self.replay else dsp.load_mic_coords()
        self.c_ms = float(self.replay["c_ms"]) if self.replay else 345.0
        self.temp_c = None
        self.rh_pct = None

        # Configurable acoustic & visualization parameters
        self.lock = threading.Lock()
        self.f_lo = 2500.0
        self.f_hi = 15000.0
        self.z_dist = 1.2
        self.dr_db = 9.0          # Tight industrial-camera dynamic range (hides sidelobes)
        self.bf_nu = 6.0          # Functional beamforming order: 1=DAS, 6=Sharp, 10=Laser
        self.squelch_coh = 3.5    # Rank-aware spatial coherence lambda_1 / mean(lambda_2..K) (noise ~1.8x)
        self.squelch_db = 66.0    # Absolute band level floor (dB; quiet room ~60-64 dB)
        self.smooth_alpha = 0.55  # Temporal EMA responsiveness (0.2=smooth, 1.0=instant)
        self.opacity = 0.78
        self.colormap = "turbo"
        self.gain_shift = 2
        self.show_fov_rect = True
        self.show_crosshair = True
        self.show_heatmap = True
        self.cam_rotate = 0

        # Precomputed steering tensors
        self._steering_dirty = True
        self._bins = None
        self._A_conj = None

        # Live camera state
        self.frame_w = 1280
        self.frame_h = 720
        self.latest_frame = None
        self.cam_fps = 0.0
        self.cam_ok = False

        # Live acoustic state
        self.latest_heat_grid = np.zeros((GRID_NY, GRID_NX), dtype=np.float32)
        self.peak_tx = 0.0
        self.peak_ty = 0.0
        self.peak_snr_db = 0.0
        self.band_level_db = 0.0
        self.coherence_ratio = 1.0
        self.gate_gain = 0.0
        self.acoustic_fps = 0.0
        self.acoustic_ok = False
        self.spectrum_db = [-60.0] * 96
        self.last_err = ""

        # Calibration, tracker & clip recorder state
        self.H_tan_to_px = default_homography(self.frame_w, self.frame_h)
        self.calibrated = False
        self.calib_meta = {}
        self.calib_points = []
        self._load_calibration()

        self.frozen = False
        self.integrate = "off"     # off | max | avg
        self._acc, self._acc_n = None, 0
        self.grade_ref_db = 80.0   # "medium" threshold at 1 m; uncalibrated knob
        self.peak_db = 0.0
        self.listen_aim = None     # (tx, ty); None follows the peak
        self.listeners = set()
        self._listen = extras.Listen()
        self.last_pcm = None
        self.last_pcm_t = None
        self.dead_pcm, self.clip_mics, self.dead_fpga = [], [], []
        self.seq_gaps, self.overruns = 0, 0
        try:
            self.survey = json.loads(SURVEY_PATH.read_text()) if SURVEY_PATH.exists() else []
        except (OSError, ValueError) as e:
            SURVEY_PATH.rename(SURVEY_PATH.with_suffix(".bad"))  # keep it, never overwrite
            self.survey, self.last_err = [], f"Unreadable survey moved aside: {e}"

        self.track_active = False
        self.auto_collect = False
        self.track_box = None
        self.track_template = None
        self.track_score = 0.0
        self.last_auto_time = 0.0

        self.recording_clip = False
        self._clip_frames = []
        self._clip_meta = []
        self.last_clip_count = 0

        self.recent = collections.deque(maxlen=int(3 * FS) // (NFFT * 6) + 1)  # last ~3 s of PCM
        self.miccal_caps, self.miccal = [], None
        if MICCAL_PATH.exists():
            try:
                self.miccal = calib.load(MICCAL_PATH)
            except (OSError, ValueError, KeyError) as e:
                self.last_err = f"Ignored {MICCAL_PATH.name}: {e}"
        self.cam_model, self._maps, self._boards = None, (None, None), []
        if CAMERA_PATH.exists():
            try:
                self.cam_model = camera.load(CAMERA_PATH)
            except (OSError, ValueError, KeyError) as e:
                self.last_err = f"Ignored {CAMERA_PATH.name}: {e}"
        self.pano, self._pano_on, self._pano_rejected = None, False, 0

    # ---- mic calibration wizard (plan 2.2) ----
    def _recent_pcm(self, seconds=1.0):
        chunks = list(self.recent)
        n = int(seconds * FS)
        if sum(map(len, chunks)) < n:
            raise ValueError(f"need {seconds:g} s of audio; wait a moment")
        return np.concatenate(chunks)[-n:]

    def miccal_action(self, body):
        action = body.get("action")
        run = lambda expr, port: self._rp(expr)
        if action == "capture":
            pos = [_finite(body.get(k)) for k in "xyz"]
            if None in pos or not (abs(pos[0]) <= 3 and abs(pos[1]) <= 3 and 0.1 <= pos[2] <= 5):
                raise ValueError("source position: x, y within 3 m, z from 0.1 to 5 m")
            if len(self.miccal_caps) >= 8:
                raise ValueError("8 positions is enough: solve or clear")
            self.miccal_caps.append((self._recent_pcm(), tuple(pos)))
        elif action == "solve":
            if len(self.miccal_caps) < 3:
                raise ValueError(f"capture at least 3 source positions (have {len(self.miccal_caps)})")
            cal = calib.solve(self.miccal_caps, self.coords, self.c_ms, FS)
            calib.save(MICCAL_PATH, cal)
            self.miccal, self._acc = cal, None
        elif action in ("push", "pull"):
            if self.replay:
                raise ValueError("no RP2040 in replay mode")
            if action == "push":
                if self.miccal is None:
                    raise ValueError("nothing to store: solve or load first")
                calib.push(self.miccal, self.rp_port, run)
            else:
                cal = calib.pull(self.rp_port, run)
                if cal is None:
                    raise ValueError("no calibration stored on the RP2040")
                calib.save(MICCAL_PATH, cal)
                self.miccal, self._acc = cal, None
        elif action == "clear":  # local only; an RP2040 copy stays until overwritten
            self.miccal_caps, self.miccal, self._acc = [], None, None
            MICCAL_PATH.unlink(missing_ok=True)
        else:
            raise ValueError("unknown action")
        return {"ok": True, **self.miccal_state()}

    def miccal_state(self):
        cal = self.miccal
        return {"positions": len(self.miccal_caps), "active": cal is not None,
                "bad": [m + 1 for m in cal.get("bad", [])] if cal else [],
                "spread_deg": cal.get("spread_deg") if cal else None}

    # ---- camera alignment (plan 2.7) ----
    def _camera_for(self, w, h):
        """Camera model scaled to the frame, or None -> click homography."""
        cam = self.cam_model
        if cam is None or cam.get("cam_rotate", 0) != self.cam_rotate:
            return None
        if tuple(cam["size"]) == (w, h):
            return cam
        sx, sy = w / cam["size"][0], h / cam["size"][1]
        if abs(sx / sy - 1) > 0.01:
            return None
        return {**cam, "K": np.diag([sx, sy, 1.0]) @ cam["K"], "size": (w, h)}

    def _grid_maps(self, cam, z):
        key = (id(self.cam_model), z, tuple(cam["size"]))
        if self._maps[0] != key:
            self._maps = (key, camera.grid_maps(cam, z, TX_MAX, TY_MAX, GRID_NX, GRID_NY))
        return self._maps[1]

    def _warp_heat(self, heat, H, cam, z, w, h):
        if cam is None:
            return cv2.warpPerspective(heat, H @ M_GRID_TO_TAN, (w, h), flags=cv2.INTER_CUBIC,
                                       borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
        mx, my = self._grid_maps(cam, z)
        return cv2.remap(heat, mx, my, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)

    def camera_action(self, body):
        action = body.get("action")
        if action == "clear":
            self.cam_model, self._boards = None, []
            CAMERA_PATH.unlink(missing_ok=True)
            return {"ok": True, **self.camera_state()}
        with self.lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
            points, z = list(self.calib_points), self.z_dist
        if frame is None:
            raise ValueError("no camera frame")
        h, w = frame.shape[:2]
        if action == "board":
            cols, rows = _finite(body.get("cols", 9)), _finite(body.get("rows", 6))
            if cols is None or rows is None or not (3 <= cols <= 20 and 3 <= rows <= 20):
                raise ValueError("cols and rows are inner corners, 3 to 20")
            size = (int(cols), int(rows))
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if not cv2.findChessboardCornersSB(gray, size)[0]:
                raise ValueError(f"no {size[0]}x{size[1]} chessboard in this frame")
            if self._boards and (self._boards[0][0] != gray.shape or self._boards[0][1] != size):
                self._boards = []
            self._boards = (self._boards + [(gray.shape, size, gray)])[-30:]
            return {"ok": True, **self.camera_state()}
        if action == "intrinsics":
            square = _finite(body.get("square", 0.025))
            if square is None or not 0.005 <= square <= 0.2:
                raise ValueError("square size in metres, 0.005 to 0.2")
            if len(self._boards) < 5:
                raise ValueError(f"capture at least 5 chessboard views (have {len(self._boards)})")
            _, (cols, rows), _ = self._boards[0]
            cam = camera.calibrate([g for _, _, g in self._boards], cols, rows, square)
        elif action == "pose":
            offset = [_finite(body.get(k, 0)) for k in "xyz"]
            if None in offset or max(map(abs, offset)) > 1:
                raise ValueError("camera offset from array centre, within 1 m")
            base = self._camera_for(w, h) or camera.default_camera(w, h)
            cam = camera.solve_pose(base, points, offset, z)
            if not cam["pose_rms_px"] <= 0.05 * w:
                raise ValueError(f"fit too poor ({cam['pose_rms_px']:.0f} px rms): clear the clicks and retry")
        else:
            raise ValueError("unknown action")
        cam["cam_rotate"] = self.cam_rotate
        camera.save(CAMERA_PATH, cam)
        self.cam_model = camera.load(CAMERA_PATH)
        return {"ok": True, **self.camera_state()}

    def camera_state(self):
        cam = self.cam_model
        return {"model": cam is not None, "views": len(self._boards),
                "active": self._camera_for(self.frame_w, self.frame_h) is not None,
                "rms_px": None if cam is None else cam.get("rms_px"),
                "pose_rms_px": None if cam is None else cam.get("pose_rms_px")}

    # ---- PRPD / bearing / panorama (plan phase 4) ----
    def analyse_mode(self, body):
        mode, mains = body.get("mode"), _finite(body.get("mains"))
        if mode not in ("prpd", "bearing") or mains not in (None, 50.0, 60.0):
            raise ValueError("mode is prpd or bearing; mains is 50, 60 or empty")
        pcm = self._recent_pcm(2.0)
        with self.lock:
            tx, ty = self.listen_aim or (self.peak_tx, self.peak_ty)
            z, c, lo, hi = self.z_dist, self.c_ms, self.f_lo, self.f_hi
        env = modes.beam_envelope(pcm, self.coords, np.array([tx * z, ty * z, z]), c, lo, hi)
        aim = [round(math.degrees(math.atan(a)), 1) for a in (tx, ty)]
        if mode == "prpd":
            r = modes.prpd(env, FS, mains=mains)
            out = {k: r[k] for k in ("mains_hz", "f0_hz", "periodic", "limit")}
            out["phase_deg"], out["amp"] = r["phase_deg"][:3000].tolist(), r["amp"][:3000].tolist()
        else:
            r = modes.envelope_spectrum(env, FS)
            out = {"amp": r["amp"].tolist(), "f_max": float(r["freqs"][-1]), "floor": r["floor"],
                   "peaks": r["peaks"], "limit": r["limit"]}
        return {"ok": True, "aim": aim, **out}

    def pano_action(self, body):
        action = body.get("action")
        if action == "start":
            if not self._pano_on:
                cam = self.cam_model
                fov = 76.0 if cam is None else math.degrees(2 * math.atan(cam["size"][0] / 2 / cam["K"][0][0]))
                self.pano, self._pano_on, self._pano_rejected = modes.Panorama(fov_x_deg=fov), True, 0
                self.pano.frames = 0
                threading.Thread(target=self._pano_loop, args=(self.pano,), daemon=True).start()
        elif action == "stop":
            self._pano_on = False
        elif action == "reset":
            self.pano, self._pano_on = None, False
        elif action != "status":
            raise ValueError("unknown action")
        return {"ok": True, "running": self._pano_on, "frames": 0 if self.pano is None else self.pano.frames,
                "rejected": self._pano_rejected, "limit": modes.LIMITS["panorama"]}

    def _pano_loop(self, pano):
        while self.running and self._pano_on and self.pano is pano:
            with self.lock:
                frame = None if self.latest_frame is None else self.latest_frame.copy()
                heat, H, z = self.latest_heat_grid.copy(), self.H_tan_to_px.copy(), self.z_dist
            if frame is not None:
                h, w = frame.shape[:2]
                warped = np.clip(self._warp_heat(heat, H, self._camera_for(w, h), z, w, h), 0, 1)
                try:
                    if pano.add(frame, warped):
                        pano.frames += 1
                    else:
                        self._pano_rejected += 1
                except ValueError as e:  # frame size changed (camera rotated)
                    self.last_err, self._pano_on = f"Panorama stopped: {e}", False
            time.sleep(0.4)

    def pano_jpeg(self):
        pano = self.pano
        img = None if pano is None else pano.render()
        if img is None:
            return None
        ok, jpg = cv2.imencode(".jpg", img)
        return jpg.tobytes() if ok else None

    def _load_calibration(self):
        if CALIB_PATH.exists():
            try:
                d = json.loads(CALIB_PATH.read_text())
                H = np.array(d["H_tan_to_px"], dtype=np.float64)
                if H.shape == (3, 3):
                    self.H_tan_to_px = H
                    self.calibrated = True
                    self.calib_meta = d.get("meta", {})
                    self.cam_rotate = int(d.get("cam_rotate", 0))
                    print(f"[calib] Loaded calibration from {CALIB_PATH}: {self.calib_meta}")
            except Exception as e:
                print(f"[calib] Failed loading {CALIB_PATH}: {e}")

    def _rebuild_steering(self):
        with self.lock:
            flo, fhi, z, c_ms = self.f_lo, self.f_hi, self.z_dist, self.c_ms
            self._steering_dirty = False

        bins = np.where((FREQS_ALL >= flo) & (FREQS_ALL <= fhi))[0]
        if len(bins) == 0:
            bins = np.array([int(np.argmin(np.abs(FREQS_ALL - flo)))])
        if len(bins) > MAX_STEER_BINS:
            bins = bins[np.linspace(0, len(bins) - 1, MAX_STEER_BINS, dtype=int)]
        self._A_conj = dsp.steering(self.coords, dsp.grid(GRID_TX, GRID_TY, z), FREQS_ALL[bins], c_ms)
        self._bins = bins

    def _rp(self, expr):
        with self.rp_lock:
            return rp2040_exec(expr, self.rp_port)

    def _apply_sht(self, sht):
        if not sht.get("ok"):
            return
        with self.lock:
            c = float(sht["c_ms"])
            if abs(c - self.c_ms) > 0.2:
                self._steering_dirty = True
            self.c_ms = c
            self.temp_c = float(sht["temp_c"])
            self.rh_pct = float(sht["rh_pct"])

    def _apply_status(self, st):
        fpga = st.get("fpga", {})
        self.dead_fpga = fpga.get("mics", {}).get("dead_mics", [])
        self.overruns = int(str(fpga.get("overrun_cnt", 0)), 0)
        self._apply_sht(st.get("sht40", {}))

    def _sht_loop(self):
        while self.running:
            time.sleep(30.0)
            try:
                if self.running:
                    self._apply_status(self._rp("main.get_status()"))
            except Exception as e:
                self.last_err = f"SHT40 refresh: {e}"

    def auto_focus(self):
        last = self.last_csm
        if last is None:
            return {"ok": False, "error": "No acoustic data yet"}
        S, freqs = last  # ordered weakest to strongest; the 8 strongest keep the sweep near 1 s
        z = dsp.auto_focus(S[-8:], freqs[-8:], self.coords, self.c_ms, GRID_TX, GRID_TY)
        self.update_config({"z_dist": z})
        return {"ok": True, "z_dist": round(z, 2)}

    def analyse(self):
        """CLEAN-SC on the latest (frozen) CSM; markers stay on the video for 8 s."""
        last = self.last_csm
        if last is None:
            return {"ok": False, "error": "No acoustic data yet"}
        S, freqs = last
        A = dsp.steering(self.coords, dsp.grid(GRID_TX, GRID_TY, self.z_dist), freqs, self.c_ms)
        q = dsp.clean_sc(S, A)
        found = []
        # merge neighbouring grid cells, strongest first, down to -15 dB
        for j in np.argsort(q)[::-1]:
            if q[j] <= 0 or q[j] < q.max() * 0.03 or len(found) >= 5:
                break
            iy, ix = divmod(int(j), GRID_NX)
            if all(abs(iy - f["iy"]) > 2 or abs(ix - f["ix"]) > 2 for f in found):
                tx, ty = float(GRID_TX[ix]), float(GRID_TY[iy])
                found.append({"iy": iy, "ix": ix, "tx": tx, "ty": ty,
                              "ang_x": round(math.degrees(math.atan(tx)), 1),
                              "ang_y": round(math.degrees(math.atan(ty)), 1),
                              "level_db": round(float(10 * np.log10(q[j] / q.max())), 1)})
        with self.lock:
            self.sources, self.sources_t = found, time.perf_counter()
        return {"ok": True, "sources": found}

    def toggle_raw_record(self):
        with self.lock:
            if self.rec is None:
                self.rec = []
                return {"ok": True, "recording": True}
            chunks, self.rec = self.rec, None
        if not chunks:
            return {"ok": False, "recording": False, "error": "No data captured"}
        path = f"/tmp/soniccam_raw_{time.strftime('%Y%m%d_%H%M%S')}.npz"
        dsp.save_recording(path, np.concatenate(chunks)[:REC_MAX], FS, self.c_ms, self.gain_shift, self.coords)
        self.rec_path = path
        return {"ok": True, "recording": False, "path": path}

    def start(self):
        if not self.replay:
            try:
                st = self._rp("main.get_status()")
                if not st.get("conf_done") or st.get("fpga", {}).get("magic") != "0x5C64":
                    print("[init] FPGA not configured, loading soniccam.rbf via RP2040...")
                    self._rp("main.load_fpga()")
                    st = self._rp("main.get_status()")
                self._apply_status(st)
                dsp.detect_cic(rp2040_exec, self.rp_port)
                print(
                    f"[init] RP2040/FPGA ready | T={self.temp_c} C, RH={self.rh_pct}%, "
                    f"c={self.c_ms:.2f} m/s, mics={st.get('fpga',{}).get('mics',{}).get('alive_count')}/64"
                )
            except Exception as e:
                self.last_err = f"RP2040 init error: {e}"
                print(f"[init] {self.last_err}")
            threading.Thread(target=self._sht_loop, daemon=True).start()

        self._rebuild_steering()
        self.t_cam = threading.Thread(target=self._camera_loop, daemon=True)
        self.t_aud = threading.Thread(target=self._acoustic_loop, daemon=True)
        self.t_cam.start()
        self.t_aud.start()

    def stop(self):
        self.running = False
        try:
            if not self.replay:
                self._rp("main.handle_cmd('stream_stop')")
        except Exception:
            pass

    def _apply_rotation(self, frame):
        rot = self.cam_rotate
        if rot == 90:
            return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        if rot == 180:
            return cv2.rotate(frame, cv2.ROTATE_180)
        if rot == 270:
            return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return frame

    def _camera_loop(self):
        cap = cv2.VideoCapture(self.camera_dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            if self.replay:
                with self.lock:
                    self.latest_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
            self.last_err = f"Failed to open camera {self.camera_dev}"
            print(f"[cam] {self.last_err}")
            return
        self.cam_ok = True
        t_prev = time.perf_counter()
        last_clip_t = 0.0
        while self.running:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            frame = self._apply_rotation(frame)
            h, w = frame.shape[:2]
            now = time.perf_counter()
            dt = max(now - t_prev, 1e-3)
            t_prev = now

            with self.lock:
                self.frame_w, self.frame_h = w, h
                if not self.frozen:
                    self.latest_frame = frame
                self.cam_fps = 0.85 * self.cam_fps + 0.15 * (1.0 / dt)
                if self.track_active and self.track_template is not None and self.track_box is not None:
                    self._update_tracker_locked(frame)
                if self.recording_clip and (now - last_clip_t) >= 0.15 and len(self._clip_frames) < 120:
                    small = cv2.resize(frame, (640, 360))
                    self._clip_frames.append(small)
                    self._clip_meta.append([self.peak_tx, self.peak_ty, self.coherence_ratio, self.band_level_db, self.peak_snr_db])
                    last_clip_t = now
        cap.release()

    def _update_tracker_locked(self, frame):
        h, w = frame.shape[:2]
        bx, by, bw, bh = self.track_box
        pad = max(bw, bh)
        x0 = max(0, int(bx - pad))
        y0 = max(0, int(by - pad))
        x1 = min(w, int(bx + bw + pad))
        y1 = min(h, int(by + bh + pad))
        roi = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        th, tw = self.track_template.shape[:2]
        if roi.shape[0] <= th or roi.shape[1] <= tw:
            return
        res = cv2.matchTemplate(roi, self.track_template, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)
        self.track_score = float(max_val)
        if max_val > 0.45:
            nx, ny = x0 + max_loc[0], y0 + max_loc[1]
            self.track_box = (nx, ny, tw, th)
            if max_val > 0.72:
                patch = roi[max_loc[1] : max_loc[1] + th, max_loc[0] : max_loc[0] + tw]
                self.track_template = cv2.addWeighted(self.track_template, 0.92, patch, 0.08, 0)
            now = time.perf_counter()
            if self.auto_collect and self.gate_gain > 0.5 and (now - self.last_auto_time) > 0.35:
                cx, cy = nx + tw / 2.0, ny + th / 2.0
                u, v = cx / w, cy / h
                if not any(math.hypot(p["u"] - u, p["v"] - v) < 0.065 for p in self.calib_points):
                    self.calib_points.append(
                        {
                            "u": round(u, 4), "v": round(v, 4),
                            "px": round(cx, 1), "py": round(cy, 1),
                            "tx": round(self.peak_tx, 4), "ty": round(self.peak_ty, 4),
                            "snr": round(self.peak_snr_db, 1),
                            "z": self.z_dist,
                        }
                    )
                    self.last_auto_time = now
                    if len(self.calib_points) >= 4:
                        self._fit_calibration_locked(save=False)

    def _ftdi_chunks(self):
        """Yield ~32 ms PCM chunks from the FT232H."""
        from pyftdi.ftdi import Ftdi

        ftdi = None
        try:
            self._rp(f"main.handle_cmd('stream_start 0 {self.gain_shift}')")
            ftdi = Ftdi()
            ftdi.open_from_url(self.ftdi_url)
            ftdi.set_bitmode(0xFF, Ftdi.BitMode.RESET)
            time.sleep(0.02)
            ftdi.set_bitmode(0xFF, Ftdi.BitMode.SYNCFF)
            ftdi.set_latency_timer(2)
            ftdi.read_data_set_chunksize(65536)
            ftdi.purge_buffers()
            time.sleep(0.06)
            ftdi.purge_buffers()
            target_bytes = FRAME_LEN * NFFT * 6
            while self.running:
                raw = bytearray()
                t0 = time.perf_counter()
                while len(raw) < target_bytes and self.running and (time.perf_counter() - t0) < 0.25:
                    d = ftdi.read_data_bytes(65536, attempt=1)
                    if d:
                        raw.extend(d)
                if len(raw) >= FRAME_LEN * (NFFT + 4):
                    seqs, pcm, _ = parse_frames(bytes(raw))
                    # within one read only: a frame split across reads is expected
                    self.seq_gaps += int(np.sum((np.diff(seqs.astype(np.int32)) & 0xFFFF) != 1))
                    yield pcm
        except Exception as e:
            self.last_err = f"FT232HL error: {e}"
            print(f"[audio] {self.last_err}")
        finally:
            if ftdi is not None:
                try:
                    ftdi.set_bitmode(0x00, Ftdi.BitMode.RESET)
                    ftdi.close()
                except Exception:
                    pass
            try:
                self._rp("main.handle_cmd('stream_stop')")
            except Exception:
                pass

    def _replay_chunks(self):
        pcm, step = self.replay["pcm"], NFFT * 6
        due = time.perf_counter()
        while self.running:
            for i in range(0, len(pcm) - NFFT + 1, step):
                if not self.running:
                    return
                yield pcm[i : i + step]
                due = max(due + len(pcm[i : i + step]) / FS, time.perf_counter() - 0.2)
                time.sleep(max(0.0, due - time.perf_counter()))

    def _acoustic_loop(self):
        t_prev = time.perf_counter()
        for pcm in self._replay_chunks() if self.replay else self._ftdi_chunks():
            if len(pcm) < NFFT:
                continue
            self.acoustic_ok = True
            if self._steering_dirty:
                self._rebuild_steering()
                self._acc = None
            self.last_pcm, self.last_pcm_t = np.array(pcm), time.perf_counter()
            self.recent.append(self.last_pcm)
            self.dead_pcm, self.clip_mics = extras.channel_health(pcm)
            self._feed_listeners(pcm)
            with self.lock:
                if self.rec is not None and sum(map(len, self.rec)) < REC_MAX:
                    self.rec.append(np.array(pcm))
                nu = self.bf_nu
                dr = self.dr_db
                sq_coh = self.squelch_coh
                sq_db = self.squelch_db
                ema = self.smooth_alpha
                frozen, integrate = self.frozen, self.integrate

            if frozen:
                continue

            X_full = dsp.snapshots(pcm, NFFT)
            n_blk = len(X_full)
            mag_all = np.mean(np.abs(X_full), axis=(0, 2))
            spec_idx = np.linspace(1, len(mag_all) - 1, 96, dtype=int)
            spec_db = (20.0 * np.log10(mag_all[spec_idx] + 1e-6)).tolist()

            bins, A_conj = self._bins, self._A_conj
            Xb = X_full[:, bins, :]
            # squelch level stays uncompensated so squelch_db keeps its meaning
            band_level_db = float(20.0 * np.log10(np.sqrt(np.mean(np.abs(Xb) ** 2)) + 1e-6))
            Xb = Xb * dsp.droop_gain(FREQS_ALL[bins])[None, :, None].astype(np.float32)
            cal = self.miccal
            if cal is not None:
                Xb = calib.apply(Xb, FREQS_ALL[bins], cal)
            energy = np.sum(np.abs(Xb) ** 2, axis=(0, 2))
            top = np.argsort(energy)[-TOP_BINS:]
            S = dsp.csm(Xb[:, top, :])
            self.last_csm = (S, FREQS_ALL[bins][top])

            # Coherence gate on the raw CSM: dominant eigenvalue over the mean of the next few
            eig_w = np.linalg.eigvalsh(S)
            k_rank = max(3, min(n_blk, 8))
            noise_floor = np.maximum(np.mean(eig_w[:, -k_rank:-1], axis=1), 1e-6)
            coherence_ratio = float(np.percentile(eig_w[:, -1] / noise_floor, 80))

            power = dsp.beamform(S, A_conj, max(nu, 1.0), bins=top)
            if integrate != "off":
                if self._acc is None:
                    self._acc, self._acc_n = power, 1
                elif integrate == "max":
                    self._acc = np.maximum(self._acc, power)
                else:
                    self._acc_n += 1
                    self._acc = self._acc + (power - self._acc) / self._acc_n
                power = self._acc

            # Standard functional-beamforming level (uncalibrated, not SPL)
            db = 10.0 * np.log10(np.maximum(power, 1e-18))
            # standard dB spreads by ~nu; widen the window so the dr slider looks as before
            dr = dr * max(1.0, math.sqrt(nu))
            peak_db = float(np.max(db))
            med_db = float(np.median(db))
            snr_db = peak_db - med_db
            db_grid = db.reshape(GRID_NY, GRID_NX)

            # Sub-pixel peak refinement
            iy, ix = np.unravel_index(int(np.argmax(db_grid)), db_grid.shape)
            dx = dy = 0.0
            if 0 < ix < GRID_NX - 1:
                denom = db_grid[iy, ix - 1] - 2 * db_grid[iy, ix] + db_grid[iy, ix + 1]
                if abs(denom) > 1e-6:
                    dx = float(np.clip(0.5 * (db_grid[iy, ix - 1] - db_grid[iy, ix + 1]) / denom, -0.5, 0.5))
            if 0 < iy < GRID_NY - 1:
                denom = db_grid[iy - 1, ix] - 2 * db_grid[iy, ix] + db_grid[iy + 1, ix]
                if abs(denom) > 1e-6:
                    dy = float(np.clip(0.5 * (db_grid[iy - 1, ix] - db_grid[iy + 1, ix]) / denom, -0.5, 0.5))
            pt_tan = M_GRID_TO_TAN @ np.array([ix + dx, iy + dy, 1.0])

            # Smooth dual-stage Noise Squelch Gate (coherence ratio AND band level):
            # In a silent room, gate -> 0.0 so the video stays 100% spotless!
            g_coh = float(np.clip((coherence_ratio - sq_coh) / max(sq_coh * 0.6, 1.0), 0.0, 1.0))
            g_lvl = float(np.clip((band_level_db - sq_db) / 6.0, 0.0, 1.0))
            # hunting a weak steady source: show the integrated map ungated
            gate = 1.0 if integrate != "off" else g_coh * g_lvl

            norm_raw = np.clip((db_grid - (peak_db - dr)) / max(dr, 1.0), 0.0, 1.0).astype(np.float32) * gate

            now = time.perf_counter()
            dt = max(now - t_prev, 1e-3)
            t_prev = now

            with self.lock:
                self.latest_heat_grid = (1.0 - ema) * self.latest_heat_grid + ema * norm_raw
                self.peak_tx = float(pt_tan[0])
                self.peak_ty = float(pt_tan[1])
                self.peak_snr_db = snr_db
                self.peak_db = peak_db
                self.band_level_db = band_level_db
                self.coherence_ratio = coherence_ratio
                self.gate_gain = gate
                self.spectrum_db = [round(v, 1) for v in spec_db]
                self.acoustic_fps = 0.85 * self.acoustic_fps + 0.15 * (1.0 / dt)

    def _feed_listeners(self, pcm):
        if not self.listeners:
            return
        with self.lock:
            tx, ty = self.listen_aim or (self.peak_tx, self.peak_ty)
            z, c, lo, hi = self.z_dist, self.c_ms, self.f_lo, self.f_hi
        data = self._listen.block(pcm, self.coords, np.array([tx * z, ty * z, z]), c, lo, hi)
        for q in list(self.listeners):
            if q.full():  # slow client: drop the oldest, stay near real time
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
            q.put_nowait(data)

    def set_listen_aim(self, body):
        u, v = _finite(body.get("u")), _finite(body.get("v"))
        with self.lock:
            if u is None or v is None:
                self.listen_aim = None
                return {"ok": True, "aim": None}
            cam = self._camera_for(self.frame_w, self.frame_h)
            if cam is None:
                t = np.linalg.solve(self.H_tan_to_px, [u * self.frame_w, v * self.frame_h, 1.0])
                tx, ty = t[0] / t[2], t[1] / t[2]
            else:  # the remap tables already hold pixel -> grid position
                mx, my = self._grid_maps(cam, self.z_dist)
                iy = int(np.clip(v * self.frame_h, 0, mx.shape[0] - 1))
                ix = int(np.clip(u * self.frame_w, 0, mx.shape[1] - 1))
                tx = mx[iy, ix] / (GRID_NX - 1) * 2 * TX_MAX - TX_MAX
                ty = TY_MAX - my[iy, ix] / (GRID_NY - 1) * 2 * TY_MAX
            self.listen_aim = (float(np.clip(tx, -TX_MAX, TX_MAX)), float(np.clip(ty, -TY_MAX, TY_MAX)))
            return {"ok": True, "aim": [round(math.degrees(math.atan(a)), 1) for a in self.listen_aim]}

    def auto_band(self):
        if self.last_pcm is None or len(self.last_pcm) < NFFT:
            return {"ok": False, "error": "No acoustic data yet"}
        lo, hi = extras.auto_band(self.last_pcm)
        self.update_config({"f_lo": lo, "f_hi": hi})
        return {"ok": True, "f_lo": lo, "f_hi": hi}

    def grade(self):
        """(level at 1 m, grade) of the current peak, or (None, None) when nothing is above the gate."""
        if self.gate_gain < 0.5:
            return None, None
        level, g = extras.leak_grade(self.peak_db, self.z_dist, self.gain_shift, self.grade_ref_db)
        return round(level, 1), g

    def health(self):
        age = None if self.last_pcm_t is None else time.perf_counter() - self.last_pcm_t
        dead = sorted(set(self.dead_pcm) | set(self.dead_fpga))
        return {"dead": dead, "clip": self.clip_mics, "gaps": self.seq_gaps, "overruns": self.overruns,
                "temp_c": self.temp_c, "mics_xy": self.coords[:, :2].tolist(),
                "hints": extras.hints(dead, self.clip_mics, self.seq_gaps, self.overruns, self.temp_c,
                                      self.cam_ok, age, self.last_err, replay=bool(self.replay))}

    def _save_survey(self):
        tmp = SURVEY_PATH.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.survey))
        tmp.replace(SURVEY_PATH)

    def survey_add(self, body):
        jpg = self.render_jpeg()
        with self.lock:
            if len(self.survey) >= SURVEY_MAX:
                return {"ok": False, "error": "Survey full: export it, then clear"}
            level, g = self.grade()
            entry = {k: str(body.get(k, ""))[:500] for k in ("label", "location", "note")}
            entry.update(
                time=time.strftime("%Y-%m-%d %H:%M:%S"), grade=g or "none",
                level_1m_db="" if level is None else level, f_lo=self.f_lo, f_hi=self.f_hi,
                ang_x=round(math.degrees(math.atan(self.peak_tx)), 1), ang_y=round(math.degrees(math.atan(self.peak_ty)), 1),
                z_m=round(self.z_dist, 2), temp_c="" if self.temp_c is None else self.temp_c,
                spectrum=self.spectrum_db, jpg=base64.b64encode(jpg).decode(),
            )
            self.survey.append(entry)
            self._save_survey()
            return {"ok": True, "count": len(self.survey)}

    def survey_clear(self):
        with self.lock:
            self.survey = []
            self._save_survey()
            return {"ok": True, "count": 0}

    def _project_tan(self, tx, ty, H, cam=None, z=1.2):
        if cam is not None:
            p = camera.project(cam, tx, ty, z)
            return (float(p[0]), float(p[1])) if np.isfinite(p).all() else None
        v = H @ np.array([tx, ty, 1.0], dtype=np.float64)
        if abs(v[2]) < 1e-9:
            return None
        return float(v[0] / v[2]), float(v[1] / v[2])

    def render_jpeg(self):
        with self.lock:
            if self.latest_frame is None:
                img = np.zeros((720, 1280, 3), dtype=np.uint8)
                cv2.putText(img, "Waiting for camera...", (420, 360), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (200, 200, 200), 2)
                ok, jpg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                return jpg.tobytes() if ok else b""

            disp = self.latest_frame.copy()
            h, w = disp.shape[:2]
            heat_norm = self.latest_heat_grid.copy()
            H = self.H_tan_to_px.copy()
            cam, z = self._camera_for(w, h), self.z_dist
            show_heat = self.show_heatmap
            show_rect = self.show_fov_rect
            show_cross = self.show_crosshair
            opacity = self.opacity
            cmap_id = COLORMAPS.get(self.colormap, cv2.COLORMAP_TURBO)
            ptx, pty, gate = self.peak_tx, self.peak_ty, self.gate_gain
            coh, lvl = self.coherence_ratio, self.band_level_db
            points = list(self.calib_points)
            tbox = self.track_box if self.track_active else None
            tscore = self.track_score
            calibrated = self.calibrated or cam is not None
            rec = self.recording_clip
            rec_n = len(self._clip_frames)
            sources = list(self.sources) if time.perf_counter() - self.sources_t < 8.0 else []
            status = " ".join(s for s, on in (("FROZEN", self.frozen), (f"INTEGRATING ({self.integrate})", self.integrate != "off")) if on)

        # 1. Warp feathered acoustic heatmap onto camera frame
        if show_heat and float(np.max(heat_norm)) > 0.02:
            warped = self._warp_heat(heat_norm, H, cam, z, w, h)
            warped = np.clip(warped, 0.0, 1.0)
            warped_u8 = (warped * 255.0).astype(np.uint8)
            heat_bgr = cv2.applyColorMap(warped_u8, cmap_id)
            # Fluke-style feathered alpha curve: low values stay crystal-clear transparent!
            alpha = (np.power(np.clip((warped - 0.10) / 0.90, 0.0, 1.0), 1.55))[:, :, None] * opacity
            disp = (disp.astype(np.float32) * (1.0 - alpha) + heat_bgr.astype(np.float32) * alpha).astype(np.uint8)

        # 2. Dashed rectangle showing SonicCam acoustic FOV
        if show_rect:
            corners_tan = [(-TX_MAX, TY_MAX), (TX_MAX, TY_MAX), (TX_MAX, -TY_MAX), (-TX_MAX, -TY_MAX)]
            pts = [self._project_tan(cx_t, cy_t, H, cam, z) for cx_t, cy_t in corners_tan]
            if all(p is not None for p in pts):
                ipts = [(int(round(p[0])), int(round(p[1]))) for p in pts]
                color = (0, 255, 255) if calibrated else (255, 210, 0)
                for i in range(4):
                    p1, p2 = ipts[i], ipts[(i + 1) % 4]
                    for s in range(0, 24, 2):
                        a = (int(p1[0] + (p2[0] - p1[0]) * s / 24), int(p1[1] + (p2[1] - p1[1]) * s / 24))
                        b = (int(p1[0] + (p2[0] - p1[0]) * min(s + 1, 24) / 24), int(p1[1] + (p2[1] - p1[1]) * min(s + 1, 24) / 24))
                        cv2.line(disp, a, b, color, 2, cv2.LINE_AA)

        # 3. Show crosshair ONLY when sound passes the noise gate (no jittery crosshair in silence!)
        if show_cross and gate > 0.15:
            p = self._project_tan(ptx, pty, H, cam, z)
            if p is not None:
                px, py = int(round(p[0])), int(round(p[1]))
                if -20 <= px <= w + 20 and -20 <= py <= h + 20:
                    col = (80, 255, 120)
                    cv2.circle(disp, (px, py), 14, col, 2, cv2.LINE_AA)
                    cv2.line(disp, (px - 22, py), (px + 22, py), col, 2, cv2.LINE_AA)
                    cv2.line(disp, (px, py - 22), (px, py + 22), col, 2, cv2.LINE_AA)
                    txt = f"({math.degrees(math.atan(ptx)):+.1f},{math.degrees(math.atan(pty)):+.1f})deg | {lvl:.0f}dB | coh {coh:.1f}x"
                    cv2.putText(disp, txt, (px + 18, py - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(disp, txt, (px + 18, py - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)

        for n, src in enumerate(sources, 1):
            p = self._project_tan(src["tx"], src["ty"], H, cam, z)
            if p is not None and -20 <= p[0] <= w + 20 and -20 <= p[1] <= h + 20:
                q = (int(p[0]), int(p[1]))
                cv2.drawMarker(disp, q, (255, 255, 255), cv2.MARKER_DIAMOND, 20, 2)
                cv2.putText(disp, f"{n}: {src['level_db']:.0f} dB", (q[0] + 12, q[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)

        if status:
            cv2.putText(disp, status, (20, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2, cv2.LINE_AA)

        if rec:
            cv2.circle(disp, (30, 34), 10, (0, 0, 255), -1)
            cv2.putText(disp, f"REC CALIB CLIP ({rec_n} frames)", (48, 41), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)

        for pt in points:
            px, py = int(round(pt["u"] * w)), int(round(pt["v"] * h))
            cv2.circle(disp, (px, py), 6, (0, 230, 255), -1, cv2.LINE_AA)

        if tbox is not None:
            bx, by, bw, bh = [int(v) for v in tbox]
            col = (0, 255, 0) if tscore > 0.55 else (0, 140, 255)
            cv2.rectangle(disp, (bx, by), (bx + bw, by + bh), col, 2)

        ok, jpg = cv2.imencode(".jpg", disp, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
        return jpg.tobytes() if ok else b""

    def toggle_clip_record(self):
        with self.lock:
            if not self.recording_clip:
                self._clip_frames = []
                self._clip_meta = []
                self.recording_clip = True
                return {"ok": True, "recording": True}
            else:
                self.recording_clip = False
                frames = list(self._clip_frames)
                meta = list(self._clip_meta)
                self.last_clip_count = len(frames)
        if frames:
            np.savez_compressed(CLIP_PATH, frames=np.array(frames, dtype=np.uint8), meta=np.array(meta, dtype=np.float32))
        return {"ok": True, "recording": False, "saved_frames": len(frames), "path": str(CLIP_PATH)}

    def click_video(self, u, v, mode="record"):
        with self.lock:
            if self.latest_frame is None:
                return {"ok": False, "error": "No camera frame yet"}
            h, w = self.latest_frame.shape[:2]
            cx, cy = int(round(u * w)), int(round(v * h))
            if mode == "track":
                tw, th = 88, 88
                x0, y0 = max(0, min(w - tw, cx - tw // 2)), max(0, min(h - th, cy - th // 2))
                gray = cv2.cvtColor(self.latest_frame, cv2.COLOR_BGR2GRAY)
                self.track_template = gray[y0 : y0 + th, x0 : x0 + tw].copy()
                self.track_box = (x0, y0, tw, th)
                self.track_active = True
                self.auto_collect = True
                self.track_score = 1.0
            self.calib_points.append(
                {
                    "u": round(u, 4), "v": round(v, 4),
                    "px": round(cx, 1), "py": round(cy, 1),
                    "tx": round(self.peak_tx, 4), "ty": round(self.peak_ty, 4),
                    "snr": round(self.peak_snr_db, 1),
                    "z": self.z_dist,
                }
            )
            self.last_auto_time = time.perf_counter()
            if len(self.calib_points) >= 4:
                self._fit_calibration_locked(save=False)
            return {"ok": True, "count": len(self.calib_points)}

    def _fit_calibration_locked(self, save=True):
        pts = self.calib_points
        if len(pts) < 3:
            return {"ok": False, "error": f"Need at least 3 points (have {len(pts)})"}
        w, h = self.frame_w, self.frame_h
        src = np.array([[p["tx"], p["ty"]] for p in pts], dtype=np.float64)
        dst = np.array([[p["u"] * w, p["v"] * h] for p in pts], dtype=np.float64)
        if np.linalg.matrix_rank(np.column_stack([src, np.ones(len(src))]), tol=0.05) < 3:
            # a degenerate fit gives a singular H, which breaks overlay and listen aim
            return {"ok": False, "error": "Points are in one spot or line: move the source between clicks"}
        H = None
        if len(pts) >= 6:
            H, _ = cv2.findHomography(src, dst, cv2.RANSAC, 35.0)
            method = "homography_ransac"
        if H is None:
            X = np.column_stack([src, np.ones(len(src))])
            coef, _, _, _ = np.linalg.lstsq(X, dst, rcond=None)
            H = np.eye(3, dtype=np.float64)
            H[0, :], H[1, :] = coef[:, 0], coef[:, 1]
            method = "affine_lsq"
        proj = (H @ np.column_stack([src, np.ones(len(src))]).T).T
        proj = proj[:, :2] / proj[:, 2:3]
        rms_px = float(np.sqrt(np.mean(np.sum((proj - dst) ** 2, axis=1))))
        Hn = H / H[2, 2]
        fx_est = float(math.hypot(Hn[0, 0], Hn[1, 0]))
        fov_x = float(2.0 * math.degrees(math.atan2(w / 2.0, max(fx_est, 1.0))))
        roll = float(math.degrees(math.atan2(Hn[1, 0], Hn[0, 0])))
        self.H_tan_to_px = H
        self.calibrated = True
        self.calib_meta = {"method": method, "n_points": len(pts), "rms_px": round(rms_px, 1), "est_fov_x_deg": round(fov_x, 1), "est_roll_deg": round(roll, 1)}
        if save:
            CALIB_PATH.write_text(json.dumps({"H_tan_to_px": H.tolist(), "frame_w": w, "frame_h": h, "cam_rotate": self.cam_rotate, "meta": self.calib_meta, "points": pts}, indent=2))
        return {"ok": True, "saved": save, "meta": self.calib_meta}

    def fit_and_save(self):
        with self.lock:
            return self._fit_calibration_locked(save=True)

    def reset_calibration(self, clear_saved=False):
        with self.lock:
            self.calib_points = []
            self.track_active = False
            self.auto_collect = False
            self.track_box = None
            self.track_template = None
            if clear_saved:
                self.H_tan_to_px = default_homography(self.frame_w, self.frame_h)
                self.calibrated = False
                self.calib_meta = {}
                if CALIB_PATH.exists():
                    CALIB_PATH.unlink()
            return {"ok": True}

    def get_state(self):
        with self.lock:
            return {
                "cam_ok": self.cam_ok, "acoustic_ok": self.acoustic_ok,
                "cam_fps": round(self.cam_fps, 1), "acoustic_fps": round(self.acoustic_fps, 1),
                "temp_c": self.temp_c, "rh_pct": self.rh_pct, "c_ms": round(self.c_ms, 2),
                "f_lo": self.f_lo, "f_hi": self.f_hi, "z_dist": self.z_dist,
                "dr_db": self.dr_db, "bf_nu": self.bf_nu,
                "squelch_coh": self.squelch_coh, "squelch_db": self.squelch_db,
                "smooth_alpha": self.smooth_alpha, "opacity": self.opacity, "colormap": self.colormap,
                "show_fov_rect": self.show_fov_rect, "show_crosshair": self.show_crosshair, "show_heatmap": self.show_heatmap,
                "cam_rotate": self.cam_rotate,
                "peak_ang_x": round(math.degrees(math.atan(self.peak_tx)), 1),
                "peak_ang_y": round(math.degrees(math.atan(self.peak_ty)), 1),
                "peak_snr_db": round(self.peak_snr_db, 1),
                "band_level_db": round(self.band_level_db, 1),
                "coherence_ratio": round(self.coherence_ratio, 1),
                "gate_gain": round(self.gate_gain, 2),
                "calibrated": self.calibrated, "calib_meta": self.calib_meta, "calib_count": len(self.calib_points),
                "track_active": self.track_active, "track_score": round(self.track_score, 2),
                "recording_clip": self.recording_clip, "clip_frames": len(self._clip_frames) if self.recording_clip else self.last_clip_count,
                "spectrum_db": self.spectrum_db, "last_err": self.last_err,
                "raw_recording": self.rec is not None, "raw_path": self.rec_path,
                "frozen": self.frozen, "integrate": self.integrate, "grade_ref_db": self.grade_ref_db,
                "level_1m_db": self.grade()[0], "grade": self.grade()[1], "survey_count": len(self.survey),
                "miccal": self.miccal_state(), "camera": self.camera_state(),
            }

    def update_config(self, cfg):
        with self.lock:
            dirty = False
            for k in ("f_lo", "f_hi", "z_dist"):
                if k in cfg:
                    v = _finite(cfg[k])
                    if v is not None and (k != "z_dist" or v > 0.05):
                        setattr(self, k, v)
                        dirty = True
            if "frozen" in cfg:
                self.frozen = bool(cfg["frozen"])
            if cfg.get("integrate") in ("off", "max", "avg"):
                self.integrate, self._acc = cfg["integrate"], None
            for k in ("dr_db", "bf_nu", "squelch_coh", "squelch_db", "smooth_alpha", "opacity", "grade_ref_db"):
                if k in cfg and _finite(cfg[k]) is not None:
                    setattr(self, k, _finite(cfg[k]))
            if "colormap" in cfg and cfg["colormap"] in COLORMAPS:
                self.colormap = cfg["colormap"]
            for k in ("show_fov_rect", "show_crosshair", "show_heatmap", "auto_collect"):
                if k in cfg:
                    setattr(self, k, bool(cfg[k]))
            if "track_active" in cfg and not cfg["track_active"]:
                self.track_active = False
                self.auto_collect = False
                self.track_box = None
            if "cam_rotate" in cfg and _finite(cfg["cam_rotate"]) is not None:
                self.cam_rotate = int(float(cfg["cam_rotate"])) % 360
            if dirty:
                self._steering_dirty = True
        return self.get_state()


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>SonicCam-64 Pro Live</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0d1117; color: #e6edf3; font-family: system-ui, -apple-system, sans-serif; display: flex; height: 100vh; overflow: hidden; }
  #main { flex: 1; display: flex; flex-direction: column; padding: 12px; gap: 10px; min-width: 0; }
  #topbar { display: flex; align-items: center; justify-content: space-between; background: #161b22; padding: 10px 16px; border-radius: 10px; border: 1px solid #30363d; }
  #topbar h1 { font-size: 16px; font-weight: 700; }
  .badges { display: flex; gap: 8px; font-size: 12px; font-family: monospace; flex-wrap: wrap; }
  .badge { padding: 4px 9px; border-radius: 6px; background: #21262d; border: 1px solid #30363d; }
  .badge.ok { border-color: #238636; color: #7ee787; }
  .badge.hot { border-color: #f0883e; color: #ffa657; }
  #videoWrap { flex: 1; position: relative; display: flex; align-items: center; justify-content: center; background: #010409; border-radius: 10px; border: 1px solid #30363d; overflow: hidden; min-height: 0; }
  #streamImg { max-width: 100%; max-height: 100%; cursor: crosshair; user-select: none; display: block; }
  #sidebar { width: 350px; background: #161b22; border-left: 1px solid #30363d; padding: 12px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }
  .card { background: #0d1117; border: 1px solid #30363d; border-radius: 10px; padding: 11px; display: flex; flex-direction: column; gap: 8px; }
  .card h2 { font-size: 12px; text-transform: uppercase; letter-spacing: 0.7px; color: #58a6ff; }
  button { background: #21262d; color: #e6edf3; border: 1px solid #30363d; padding: 7px 10px; border-radius: 7px; font-size: 12px; font-weight: 600; cursor: pointer; }
  button:hover { background: #30363d; }
  button.primary { background: #1f6feb; border-color: #388bfd; color: #fff; }
  button.good { background: #238636; border-color: #2ea043; color: #fff; }
  button.danger { background: #da3633; border-color: #f85149; color: #fff; }
  button.active { background: #1f6feb; border-color: #58a6ff; color: #fff; }
  .row { display: flex; gap: 6px; flex-wrap: wrap; }
  .row > button { flex: 1; min-width: 68px; }
  label.ctrl { display: flex; flex-direction: column; gap: 2px; font-size: 12px; color: #c9d1d9; }
  label.ctrl span { display: flex; justify-content: space-between; }
  input[type=range] { width: 100%; accent-color: #58a6ff; }
  select { background: #161b22; color: #e6edf3; border: 1px solid #30363d; padding: 6px 8px; border-radius: 6px; font-size: 12px; }
  .chk { display: flex; align-items: center; gap: 8px; font-size: 12px; cursor: pointer; }
  #specCanvas { width: 100%; height: 78px; background: #010409; border-radius: 6px; border: 1px solid #21262d; }
  .mono { font-family: monospace; font-size: 11px; color: #8b949e; line-height: 1.4; white-space: pre-wrap; }
</style>
</head>
<body>
<div id="main">
  <div id="topbar">
    <h1>SonicCam-64 Pro (Functional Beamforming)</h1>
    <div class="badges">
      <div id="bCam" class="badge">CAM --</div>
      <div id="bAud" class="badge">MIC64 --</div>
      <div id="bGate" class="badge">GATE --</div>
      <div id="bEnv" class="badge">c = --</div>
    </div>
  </div>
  <div id="videoWrap">
    <img id="streamImg" src="/video_feed" alt="SonicCam Live Feed" draggable="false">
  </div>
</div>

<div id="sidebar">
  <div class="card">
    <h2>Job preset</h2>
    <div class="row">
      <button onclick="preset(20000,44000,9,3.5,6)">Air leak</button>
      <button onclick="preset(20000,40000,12,3.0,6)">Discharge</button>
      <button onclick="preset(5000,20000,9,3.5,6)">Bearing</button>
      <button onclick="preset(1500,12000,9,3.5,6)">Noise</button>
    </div>
    <canvas id="gramCanvas" width="310" height="90" style="width:100%;height:90px;cursor:ew-resize;touch-action:none" aria-label="Spectrogram 0 to 48 kHz; drag to select a band"></canvas>
    <div class="mono">Drag across the spectrogram (0&ndash;48 kHz) to pick a band.</div>
    <div class="row">
      <button onclick="act('/api/autoband')">Auto band</button>
      <button id="btnFreeze" onclick="updCfg({frozen: !frozen})">Freeze</button>
      <button onclick="snapshot()">Snapshot</button>
      <button id="btnVideo" onclick="clipVideo()">Record clip</button>
    </div>
    <label class="chk">Weak-source hunt
      <select onchange="updCfg({integrate:this.value})"><option value="off">Off</option><option value="max">Max hold</option><option value="avg">Long average</option></select></label>
  </div>
  <div class="card">
    <h2>Listen &amp; survey</h2>
    <label class="chk"><input type="checkbox" id="listenChk" onchange="toggleListen(this.checked)"> Listen (click video to aim)</label>
    <audio id="listenAudio" controls style="width:100%;height:32px;display:none"></audio>
    <div id="gradeInfo" class="mono">Grade: --</div>
    <label class="ctrl"><span>Medium-grade threshold (dB, uncalibrated)</span>
      <input type="number" value="80" step="1" onchange="updCfg({grade_ref_db:+this.value})"></label>
    <input id="svLabel" placeholder="Tag (e.g. valve 3)" aria-label="Tag">
    <input id="svLoc" placeholder="Location" aria-label="Location">
    <input id="svNote" placeholder="Note" aria-label="Note">
    <div class="row"><button class="primary" onclick="surveyAdd()">Add entry (<span id="svCount">0</span>)</button>
      <button onclick="surveyClear()">Clear</button></div>
    <div class="mono"><a href="/api/survey.html" style="color:#58a6ff">Export HTML</a> &middot; <a href="/api/survey.csv" style="color:#58a6ff">Export CSV</a></div>
  </div>
  <div class="card">
    <h2>Health</h2>
    <canvas id="micCanvas" width="150" height="150" style="align-self:center" aria-label="Microphone array; red is silent, orange is clipping"></canvas>
    <div id="healthInfo" class="mono">--</div>
  </div>
  <!-- 1. Acoustic Mode & Noise Squelch -->
  <div class="card">
    <h2>1. Frequency Band &amp; Sharpness</h2>
    <div class="row">
      <button onclick="setBand(1500,12000)">Audible</button>
      <button onclick="setBand(4000,15000)">Tweeter</button>
      <button onclick="setBand(22000,44000)">Ultrasonic</button>
      <button onclick="setBand(36000,42000)">Leak 40k</button>
    </div>
    <canvas id="specCanvas" width="310" height="78"></canvas>
    <div class="row">
      <button id="nu1" onclick="setNu(1)">DAS (Wide)</button>
      <button id="nu6" class="active" onclick="setNu(6)">Sharp (&nu;=6)</button>
      <button id="nu10" onclick="setNu(10)">Laser (&nu;=10)</button>
    </div>
    <label class="ctrl">
      <span><span>Noise Squelch (Coherence)</span><b id="cohVal">3.5x</b></span>
      <input id="cohSlider" type="range" min="1.2" max="14" step="0.3" value="3.5" oninput="updCfg({squelch_coh:+this.value}); cohVal.textContent=(+this.value).toFixed(1)+'x'">
    </label>
    <label class="ctrl">
      <span><span>Min Level Gate (dB)</span><b id="lvlVal">66 dB</b></span>
      <input id="lvlSlider" type="range" min="45" max="100" step="1" value="66" oninput="updCfg({squelch_db:+this.value}); lvlVal.textContent=this.value+' dB'">
    </label>
    <label class="ctrl">
      <span><span>Dynamic Range</span><b id="drVal">9 dB</b></span>
      <input id="drSlider" type="range" min="3" max="18" step="1" value="9" oninput="updCfg({dr_db:+this.value}); drVal.textContent=this.value+' dB'">
    </label>
    <label class="ctrl">
      <span><span>Smoothing</span><b id="smVal">55%</b></span>
      <input id="smSlider" type="range" min="15" max="100" step="5" value="55" oninput="updCfg({smooth_alpha:this.value/100}); smVal.textContent=this.value+'%'">
    </label>
  </div>

  <!-- 2. Display -->
  <div class="card">
    <h2>2. Overlay &amp; Focus</h2>
    <label class="ctrl">
      <span><span>Opacity</span><b id="opVal">78%</b></span>
      <input id="opSlider" type="range" min="10" max="100" step="5" value="78" oninput="updCfg({opacity:this.value/100}); opVal.textContent=this.value+'%'">
    </label>
    <label class="ctrl">
      <span><span>Focus Distance (Z)</span><b id="zVal">1.2 m</b></span>
      <input id="zSlider" type="range" min="0.4" max="4.0" step="0.1" value="1.2" oninput="updCfg({z_dist:+this.value}); zVal.textContent=(+this.value).toFixed(1)+' m'">
    </label>
    <div class="row">
      <select id="cmapSel" onchange="updCfg({colormap:this.value})" style="flex:1">
        <option value="turbo" selected>Colormap: Turbo (Fluke-style)</option>
        <option value="inferno">Colormap: Inferno</option>
        <option value="jet">Colormap: Jet</option>
        <option value="hot">Colormap: Hot</option>
      </select>
      <button onclick="rotateCam()" style="flex:0 0 auto">Rot <span id="rotLbl">0&deg;</span></button>
    </div>
    <label class="chk"><input type="checkbox" checked onchange="updCfg({show_fov_rect:this.checked})"> Show SonicCam FOV Box</label>
    <label class="chk"><input type="checkbox" checked onchange="updCfg({show_crosshair:this.checked})"> Show Active Peak Crosshair</label>
  </div>

  <!-- 3. Test Audio (Left / Right / Both) & Clip Recorder -->
  <div class="card">
    <h2>3. Test Audio &amp; Calibration Clip</h2>
    <div class="row">
      <button id="chL" class="active" onclick="setPan(-1)">Left Only</button>
      <button id="chB" onclick="setPan(0)">Both</button>
      <button id="chR" onclick="setPan(1)">Right Only</button>
    </div>
    <button id="btnAudio" class="good" onclick="toggleAudio()">&#9654; Play Test Audio</button>
    <div class="row">
      <select id="audioMode" onchange="restartAudioIfPlaying()" style="flex:1">
        <option value="bandnoise" selected>Tweeter Noise 4&ndash;15 kHz</option>
        <option value="chirp">Chirp 4&ndash;15 kHz</option>
        <option value="tone10k">Pure Tone 10 kHz</option>
      </select>
      <input id="volSlider" type="range" min="5" max="100" value="75" oninput="setVol(this.value)" style="width:90px">
    </div>
    <button id="btnClip" class="primary" onclick="toggleClip()">&#9210; Record Calib Clip (for AI auto-calib)</button>
    <div class="row">
      <button onclick="act('/api/autofocus')">Auto-focus</button>
      <button onclick="act('/api/analyse')">Analyse (CLEAN-SC)</button>
      <button onclick="act('/api/record')">Record raw (start/stop)</button>
    </div>
    <div id="actInfo" class="mono"></div>
    <div id="calibInfo" class="mono">Status: Ready</div>
    <div class="row">
      <button onclick="fitCalib()">Fit Clicks</button>
      <button onclick="clearPoints(true)">Reset Default</button>
    </div>
  </div>

  <div class="card">
    <h2>4. Mic calibration wizard</h2>
    <div class="mono">Put one steady wideband source at a measured position, capture, move it, repeat (3+ positions), then solve. x right, y up, z out from the array, metres.</div>
    <div class="row">
      <input id="mcX" type="number" step="0.05" value="0" aria-label="Source x in metres" style="width:30%">
      <input id="mcY" type="number" step="0.05" value="0" aria-label="Source y in metres" style="width:30%">
      <input id="mcZ" type="number" step="0.05" value="1" aria-label="Source z in metres" style="width:30%">
    </div>
    <div class="row">
      <button id="mcCapture" onclick="mic('capture')">Capture</button>
      <button id="mcSolve" class="primary" onclick="mic('solve')">Solve</button>
      <button id="mcClear" onclick="mic('clear')">Clear</button>
    </div>
    <div class="row">
      <button id="mcPush" onclick="mic('push')">Store on RP2040</button>
      <button id="mcPull" onclick="mic('pull')">Load from RP2040</button>
    </div>
    <div id="mcInfo" class="mono" aria-live="polite"></div>
  </div>

  <div class="card">
    <h2>5. Camera alignment</h2>
    <div class="mono">Optional lens step: show a chessboard at 5+ angles. Then click 3+ sound sources on the video and fit the pose. Without it the click fit above is used.</div>
    <div class="row">
      <label class="ctrl">Cols <input id="cbCols" type="number" value="9" min="3" max="20" style="width:60px"></label>
      <label class="ctrl">Rows <input id="cbRows" type="number" value="6" min="3" max="20" style="width:60px"></label>
      <label class="ctrl">Square m <input id="cbSq" type="number" value="0.025" step="0.001" style="width:80px"></label>
    </div>
    <div class="row">
      <button id="camBoard" onclick="camAct('board')">Capture board</button>
      <button id="camIntr" onclick="camAct('intrinsics')">Calibrate lens</button>
    </div>
    <div class="mono">Camera position from array centre, m (right, up, forward)</div>
    <div class="row">
      <input id="cpX" type="number" step="0.01" value="0" aria-label="Camera x offset" style="width:30%">
      <input id="cpY" type="number" step="0.01" value="0" aria-label="Camera y offset" style="width:30%">
      <input id="cpZ" type="number" step="0.01" value="0" aria-label="Camera z offset" style="width:30%">
    </div>
    <div class="row">
      <button id="camPose" class="primary" onclick="camAct('pose')">Fit pose from clicks</button>
      <button id="camClear" onclick="camAct('clear')">Remove camera model</button>
    </div>
    <div id="camInfo" class="mono" aria-live="polite"></div>
  </div>

  <div class="card">
    <h2>6. Discharge &amp; bearing</h2>
    <div class="mono">Uses the last 2 s, the current band, and the listen aim (else the loudest point).</div>
    <div class="row">
      <select id="mains" aria-label="Mains frequency" style="flex:1"><option value="">Mains: auto</option><option value="50">50 Hz</option><option value="60">60 Hz</option></select>
      <button id="btnPrpd" onclick="runMode('prpd')">Discharge pattern</button>
      <button id="btnBearing" onclick="runMode('bearing')">Bearing spectrum</button>
    </div>
    <canvas id="modeCanvas" width="310" height="130" style="width:100%;background:#010409;border-radius:6px" aria-label="Discharge phase pattern or envelope spectrum"></canvas>
    <div id="modeInfo" class="mono" aria-live="polite"></div>
    <div id="modeLimit" class="mono"></div>
  </div>

  <div class="card">
    <h2>7. Acoustic panorama</h2>
    <div class="row">
      <button id="panoStart" onclick="pano('start')">Start</button>
      <button id="panoStop" onclick="pano('stop')">Stop</button>
      <button id="panoReset" onclick="pano('reset')">Reset</button>
    </div>
    <div id="panoInfo" class="mono" aria-live="polite"></div>
    <a id="panoLink" href="/api/pano.jpg" target="_blank" style="display:none"><img id="panoImg" alt="Acoustic panorama" style="width:100%"></a>
    <div class="mono">__PANO_LIMIT__</div>
  </div>
</div>

<script>
let camRotate = 0, audioPan = -1, panNode = null, audioCtx = null, gainNode = null, srcNode = null, chirpTimer = null, playing = false;

function setPan(p) {
  audioPan = p;
  document.getElementById('chL').className = p === -1 ? 'active' : '';
  document.getElementById('chB').className = p === 0 ? 'active' : '';
  document.getElementById('chR').className = p === 1 ? 'active' : '';
  if (panNode) panNode.pan.value = p;
  if (playing) updateAudioBtn();
}
function updateAudioBtn() {
  const b = document.getElementById('btnAudio');
  const side = audioPan < 0 ? 'LEFT' : (audioPan > 0 ? 'RIGHT' : 'BOTH');
  if (playing) { b.textContent = `⏹ Stop ${side} Audio`; b.className = 'danger'; }
  else { b.textContent = `▶ Play ${side} Audio`; b.className = 'good'; }
}
function stopAudio() {
  playing = false;
  if (chirpTimer) { clearInterval(chirpTimer); chirpTimer = null; }
  if (srcNode) { try { srcNode.stop(); } catch(e){} srcNode.disconnect(); srcNode = null; }
  panNode = null;
  if (audioCtx) { audioCtx.close(); audioCtx = null; }
  updateAudioBtn();
}
function startAudio() {
  stopAudio();
  const mode = document.getElementById('audioMode').value;
  const vol = (+document.getElementById('volSlider').value) / 100.0;
  audioCtx = new (window.AudioContext || window.webkitAudioContext)();
  gainNode = audioCtx.createGain(); gainNode.gain.value = vol * 0.85;
  panNode = audioCtx.createStereoPanner(); panNode.pan.value = audioPan;
  gainNode.connect(panNode); panNode.connect(audioCtx.destination);
  if (mode === 'bandnoise') {
    const sr = audioCtx.sampleRate, len = sr * 2, buf = audioCtx.createBuffer(1, len, sr), d = buf.getChannelData(0);
    for (let i = 0; i < len; i++) d[i] = Math.random() * 2 - 1;
    const bs = audioCtx.createBufferSource(); bs.buffer = buf; bs.loop = true;
    const hp = audioCtx.createBiquadFilter(); hp.type = 'highpass'; hp.frequency.value = 4200;
    const lp = audioCtx.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 15000;
    bs.connect(hp); hp.connect(lp); lp.connect(gainNode); bs.start(); srcNode = bs;
  } else if (mode === 'chirp') {
    const osc = audioCtx.createOscillator(); osc.type = 'sine'; osc.connect(gainNode); osc.start(); srcNode = osc;
    const sw = () => { if (!audioCtx || !srcNode) return; const t = audioCtx.currentTime; osc.frequency.cancelScheduledValues(t); osc.frequency.setValueAtTime(4000, t); osc.frequency.exponentialRampToValueAtTime(15000, t + 0.18); };
    sw(); chirpTimer = setInterval(sw, 190);
  } else {
    const osc = audioCtx.createOscillator(); osc.type = 'sine'; osc.frequency.value = 10000; osc.connect(gainNode); osc.start(); srcNode = osc;
  }
  playing = true;
  updateAudioBtn();
}
function toggleAudio() { playing ? stopAudio() : startAudio(); }
function restartAudioIfPlaying() { if (playing) startAudio(); }
function setVol(v) { if (gainNode) gainNode.gain.value = (v / 100.0) * 0.85; }

async function postJson(url, body) {
  return await (await fetch(url, { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body || {}) })).json();
}
function updCfg(obj) { postJson('/api/config', obj); }
function setBand(flo, fhi) { updCfg({f_lo: flo, f_hi: fhi}); }
function setNu(nu) {
  updCfg({bf_nu: nu});
  ['nu1','nu6','nu10'].forEach(id => document.getElementById(id).className = '');
  document.getElementById('nu'+nu).className = 'active';
}
function rotateCam() { camRotate = (camRotate + 90) % 360; updCfg({cam_rotate: camRotate}); }
async function act(url) {
  const r = await postJson(url, {});
  let t = r.error || '';
  if (r.z_dist) t = 'Focus ' + r.z_dist + ' m';
  if (r.sources) t = r.sources.map((s, i) => (i + 1) + ': ' + s.ang_x + '°, ' + s.ang_y + '°, ' + s.level_db + ' dB').join(' | ') || 'No sources';
  if (r.recording) t = 'Recording (max 10 s)…';
  if (r.path) t = 'Saved ' + r.path;
  if (r.f_lo) t = 'Band ' + (r.f_lo/1000).toFixed(1) + '-' + (r.f_hi/1000).toFixed(1) + ' kHz';
  document.getElementById('actInfo').textContent = t;
}
const num = (id) => document.getElementById(id).value;
async function mic(action) {
  document.getElementById('mcInfo').textContent = action === 'solve' ? 'Solving… (about 10 s)' : '…';
  const r = await postJson('/api/miccal', {action, x: num('mcX'), y: num('mcY'), z: num('mcZ')});
  document.getElementById('mcInfo').textContent = r.ok ? micText(r) : 'Error: ' + r.error;
}
function micText(m) {
  return m.positions + ' position(s) captured | ' + (m.active ? 'calibration ON, spread ' + m.spread_deg + '°, bad mics: ' + (m.bad.join(', ') || 'none') : 'no calibration');
}
async function camAct(action) {
  const pose = action === 'pose';
  document.getElementById('camInfo').textContent = '…';
  const r = await postJson('/api/camera', {action, cols: num('cbCols'), rows: num('cbRows'), square: num('cbSq'),
    x: pose ? num('cpX') : 0, y: pose ? num('cpY') : 0, z: pose ? num('cpZ') : 0});
  document.getElementById('camInfo').textContent = r.ok ? camText(r) : 'Error: ' + r.error;
}
function camText(c) {
  let t = c.views + ' board view(s) | ' + (c.model ? (c.active ? 'camera model ON' : 'camera model saved for another rotation/size') : 'using click fit');
  if (c.rms_px != null) t += ' | lens ' + c.rms_px.toFixed(2) + ' px';
  if (c.pose_rms_px != null) t += ' | pose ' + c.pose_rms_px.toFixed(1) + ' px';
  return t;
}
async function runMode(mode) {
  const info = document.getElementById('modeInfo'), c = document.getElementById('modeCanvas'), g = c.getContext('2d');
  info.textContent = 'Analysing…';
  const r = await postJson('/api/mode', {mode, mains: num('mains')});
  g.clearRect(0, 0, c.width, c.height);
  if (!r.ok) { info.textContent = 'Error: ' + r.error; return; }
  document.getElementById('modeLimit').textContent = r.limit;
  const at = 'aim ' + r.aim[0] + '°, ' + r.aim[1] + '° | ';
  g.fillStyle = g.strokeStyle = '#3fb950';
  if (mode === 'prpd') {
    if (!r.periodic) { info.textContent = at + 'no mains-locked pattern'; return; }
    const top = Math.max(1, ...r.amp);
    r.phase_deg.forEach((p, i) => g.fillRect(p / 360 * c.width, c.height - 4 - r.amp[i] / top * (c.height - 8), 2, 2));
    info.textContent = at + r.amp.length + ' pulses, ' + r.f0_hz.toFixed(2) + ' Hz (phase 0-360° left to right)';
  } else {
    const top = Math.max(1e-9, ...r.amp);
    g.beginPath();
    r.amp.forEach((a, i) => { const x = i / (r.amp.length - 1) * c.width, y = c.height - 2 - a / top * (c.height - 8); i ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke();
    info.textContent = at + '0-' + Math.round(r.f_max) + ' Hz | ' + (r.peaks.map(p => p.hz.toFixed(1) + ' Hz (snr ' + p.snr.toFixed(0) + ')').join(', ') || 'no clear repetition');
  }
}
let panoTimer = null, panoSeq = 0;
async function pano(action) {
  clearTimeout(panoTimer);
  const seq = ++panoSeq;
  const r = await postJson('/api/pano', {action});
  if (seq !== panoSeq) return;  // a later click supersedes an in-flight status poll
  if (!r.ok) { document.getElementById('panoInfo').textContent = 'Error: ' + r.error; return; }
  document.getElementById('panoInfo').textContent = (r.running ? 'Panning: turn slowly. ' : '') + r.frames + ' frame(s) placed' + (r.rejected ? ', ' + r.rejected + ' rejected (slower, or aim at more texture)' : '');
  document.getElementById('panoLink').style.display = r.frames ? 'block' : 'none';
  if (r.frames) document.getElementById('panoImg').src = '/api/pano.jpg?' + Date.now();
  if (r.running) panoTimer = setTimeout(() => pano('status'), 1000);
}

async function toggleClip() {
  const r = await postJson('/api/clip/toggle', {});
  const b = document.getElementById('btnClip');
  if (r.recording) { b.textContent = '⏹ Stop & Save Calib Clip'; b.className = 'danger'; }
  else { b.textContent = `⏺ Record Calib Clip (saved ${r.saved_frames}f)`; b.className = 'primary'; }
}
async function fitCalib() { const r = await postJson('/api/calib/fit', {}); if (!r.ok) alert(r.error || 'Need >=3 clicks'); }
async function clearPoints(resetSaved) { await postJson('/api/calib/reset', {clear_saved: resetSaved}); }

document.getElementById('streamImg').addEventListener('click', async (ev) => {
  const rect = ev.target.getBoundingClientRect();
  const u = (ev.clientX - rect.left) / rect.width, v = (ev.clientY - rect.top) / rect.height;
  if (u >= 0 && u <= 1 && v >= 0 && v <= 1) {
    if (document.getElementById('listenChk').checked) await postJson('/api/listen', {u, v});
    else await postJson('/api/click', {u, v, mode: 'record'});
  }
});

function drawSpec(dbArr, flo, fhi) {
  const c = document.getElementById('specCanvas'), ctx = c.getContext('2d'), w = c.width, h = c.height;
  ctx.fillStyle = '#010409'; ctx.fillRect(0, 0, w, h);
  if (!dbArr || !dbArr.length) return;
  const x0 = Math.max(0, (flo / 48000) * w), x1 = Math.min(w, (fhi / 48000) * w);
  ctx.fillStyle = 'rgba(88, 166, 255, 0.22)'; ctx.fillRect(x0, 0, Math.max(2, x1 - x0), h);
  ctx.strokeStyle = '#3fb950'; ctx.lineWidth = 1.5; ctx.beginPath();
  for (let i = 0; i < dbArr.length; i++) {
    const x = (i / (dbArr.length - 1)) * w;
    const y = h - 4 - Math.max(0, Math.min(1, (dbArr[i] - 35) / 80)) * (h - 10);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
  ctx.fillStyle = '#8b949e'; ctx.font = '10px monospace';
  ctx.fillText('0k', 4, h - 4); ctx.fillText('24k', w/2 - 8, h - 4); ctx.fillText('48k', w - 24, h - 4);
}

const $id = (id) => document.getElementById(id);
let frozen = false, recorder = null;

function preset(flo, fhi, dr, coh, nu) {
  setBand(flo, fhi); setNu(nu);
  for (const [id, v] of [['drSlider', dr], ['cohSlider', coh]]) { $id(id).value = v; $id(id).dispatchEvent(new Event('input')); }
}
function toggleListen(on) {
  const a = $id('listenAudio');
  a.style.display = on ? 'block' : 'none';
  if (on) { a.src = '/api/listen.wav?' + Date.now(); a.play().catch(() => {}); }
  else { a.pause(); a.removeAttribute('src'); a.load(); postJson('/api/listen', {}); }
}
function download(url, name) { const a = document.createElement('a'); a.href = url; a.download = name; a.click(); }
function frameCanvas(c) {
  const img = $id('streamImg');
  c = c || document.createElement('canvas');
  c.width = img.naturalWidth || 1280; c.height = img.naturalHeight || 720;
  c.getContext('2d').drawImage(img, 0, 0);
  return c;
}
function snapshot() { download(frameCanvas().toDataURL('image/png'), 'soniccam_' + Date.now() + '.png'); }
function clipVideo() {
  if (recorder) { recorder.stop(); return; }
  const c = frameCanvas(), parts = [];
  const timer = setInterval(() => c.getContext('2d').drawImage($id('streamImg'), 0, 0, c.width, c.height), 66);
  recorder = new MediaRecorder(c.captureStream(15), {mimeType: 'video/webm'});
  recorder.ondataavailable = (e) => parts.push(e.data);
  recorder.onstop = () => {
    clearInterval(timer); recorder = null; $id('btnVideo').textContent = 'Record clip';
    download(URL.createObjectURL(new Blob(parts, {type: 'video/webm'})), 'soniccam_' + Date.now() + '.webm');
  };
  recorder.start(1000);
  $id('btnVideo').textContent = 'Stop clip';
}
async function surveyAdd() {
  const r = await postJson('/api/survey/add', {label: $id('svLabel').value, location: $id('svLoc').value, note: $id('svNote').value});
  $id('actInfo').textContent = r.ok ? 'Survey entry ' + r.count + ' saved' : r.error;
}
async function surveyClear() { if (confirm('Delete all survey entries?')) await postJson('/api/survey/clear', {}); }

let dragHz = null;
const hzAt = (e) => { const r = e.target.getBoundingClientRect(); return 48000 * Math.max(0, Math.min(1, (e.clientX - r.left) / r.width)); };
$id('gramCanvas').addEventListener('pointerdown', (e) => { dragHz = hzAt(e); e.target.setPointerCapture(e.pointerId); });
$id('gramCanvas').addEventListener('pointerup', (e) => {
  if (dragHz === null) return;
  const a = Math.min(dragHz, hzAt(e)), b = Math.max(dragHz, hzAt(e));
  dragHz = null;
  if (b - a > 300) setBand(Math.round(a), Math.round(b));
});
function drawGram(db, flo, fhi) {
  const c = $id('gramCanvas'), g = c.getContext('2d'), w = c.width, h = c.height;
  if (!frozen) {
    g.drawImage(c, 0, 0, w, h - 6, 0, 1, w, h - 6);
    db.forEach((v, i) => { const t = Math.max(0, Math.min(1, (v - 35) / 80)); g.fillStyle = 'hsl(' + (240 - 240 * t) + ',90%,' + (8 + 50 * t) + '%)'; g.fillRect(i * w / db.length, 0, w / db.length + 1, 1); });
  }
  g.fillStyle = '#010409'; g.fillRect(0, h - 5, w, 5);
  g.fillStyle = '#58a6ff'; g.fillRect(flo / 48000 * w, h - 5, Math.max(2, (fhi - flo) / 48000 * w), 5);
}
async function pollHealth() {
  try {
    const r = await (await fetch('/api/health')).json();
    const g = $id('micCanvas').getContext('2d');
    g.clearRect(0, 0, 150, 150);
    const s = 70 / Math.max(...r.mics_xy.map(p => Math.hypot(p[0], p[1])));
    r.mics_xy.forEach(([x, y], i) => {
      g.fillStyle = r.dead.includes(i + 1) ? '#f85149' : r.clip.includes(i + 1) ? '#f0883e' : '#3fb950';
      g.beginPath(); g.arc(75 + x * s, 75 - y * s, 3.5, 0, 7); g.fill();
    });
    $id('healthInfo').textContent = 'Gaps ' + r.gaps + ' | overruns ' + r.overruns + ' | ' + (r.temp_c === null ? '--' : r.temp_c) + ' °C\n' + (r.hints.join('\n') || 'All good');
  } catch (e) {}
  setTimeout(pollHealth, 1500);
}
pollHealth();

async function poll() {
  try {
    const st = await (await fetch('/api/state')).json();
    document.getElementById('bCam').textContent = `CAM ${st.cam_fps}fps`;
    document.getElementById('bCam').className = 'badge ' + (st.cam_ok ? 'ok' : '');
    document.getElementById('bAud').textContent = `MIC64 ${st.acoustic_fps}fps`;
    document.getElementById('bAud').className = 'badge ' + (st.acoustic_ok ? 'ok' : '');
    const bg = document.getElementById('bGate');
    bg.textContent = `${st.band_level_db.toFixed(0)}dB(uncal) | coh ${st.coherence_ratio.toFixed(1)}x | ${st.gate_gain > 0.1 ? 'ACTIVE' : 'QUIET'}`;
    bg.className = 'badge ' + (st.gate_gain > 0.1 ? 'hot' : '');
    document.getElementById('bEnv').textContent = `c=${st.c_ms}m/s`;
    camRotate = st.cam_rotate; document.getElementById('rotLbl').textContent = camRotate + '°';
    let info = `Lvl: ${st.band_level_db.toFixed(1)} dB | Coherence: ${st.coherence_ratio.toFixed(1)}x\n`;
    info += st.camera.active ? 'Calib: camera model' : st.calibrated ? `Calib: SAVED (err=${st.calib_meta.rms_px}px, FOV≈${st.calib_meta.est_fov_x_deg}°)` : `Calib: Default FOV (${st.calib_count} clicks)`;
    if (st.last_err) info += `\nERR: ${st.last_err}`;
    document.getElementById('calibInfo').textContent = info;
    drawSpec(st.spectrum_db, st.f_lo, st.f_hi);
    frozen = st.frozen;
    $id('btnFreeze').textContent = frozen ? 'Resume' : 'Freeze';
    drawGram(st.spectrum_db, st.f_lo, st.f_hi);
    $id('gradeInfo').textContent = st.grade ? 'Relative grade: ' + st.grade.toUpperCase() + ' (' + st.level_1m_db + ' dB @1 m, uncalibrated)' : 'Grade: -- (nothing above the gate)';
    $id('svCount').textContent = st.survey_count;
    if (!$id('mcInfo').textContent) $id('mcInfo').textContent = micText(st.miccal);
    if (!$id('camInfo').textContent) $id('camInfo').textContent = camText(st.camera);
  } catch (e) {}
  setTimeout(poll, 220);
}
poll();
</script>
</body>
</html>
"""


def _finite(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


LOCAL_HOSTS = ("127.0.0.1", "localhost", "::1")


def make_handler(engine: SonicCamEngine, token=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _allowed(self):
            """Localhost: Host must be local (DNS rebinding). Otherwise: token in ?token= or cookie."""
            if token is None:
                ok = urllib.parse.urlsplit("//" + self.headers.get("Host", "")).hostname in LOCAL_HOSTS
            else:
                q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query).get("token", [""])[0]
                c = SimpleCookie(self.headers.get("Cookie", "")).get("sc_token")
                ok = any(hmac.compare_digest(t.encode(), token.encode()) for t in (q, c.value if c else ""))
            origin = self.headers.get("Origin")
            if self.command == "POST" and origin:
                ok = ok and urllib.parse.urlsplit(origin).netloc == self.headers.get("Host")
            if not ok:
                self.send_error(HTTPStatus.FORBIDDEN)
            return ok

        def _send_json(self, obj, code=200):
            data = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _send_file(self, text, ctype, name):
            data = text.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype + "; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{name}"')
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _listen_stream(self):
            if len(engine.listeners) >= 4:
                self.send_error(HTTPStatus.SERVICE_UNAVAILABLE)
                return
            q = queue.Queue(maxsize=8)
            engine.listeners.add(q)
            try:
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "audio/wav")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(extras.wav_header())
                while engine.running:
                    try:
                        self.wfile.write(q.get(timeout=2.0))
                    except queue.Empty:
                        self.wfile.write(bytes(4800))  # silence; also detects a gone client
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                engine.listeners.discard(q)

        def do_GET(self):
            if not self._allowed():
                return
            path = urllib.parse.urlparse(self.path).path
            if path in ("/", "/index.html"):
                body = HTML_PAGE.replace("__PANO_LIMIT__", modes.LIMITS["panorama"]).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                if token:
                    self.send_header("Set-Cookie", f"sc_token={token}; HttpOnly; SameSite=Strict; Path=/")
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/state":
                self._send_json(engine.get_state())
            elif path == "/api/health":
                self._send_json(engine.health())
            elif path in ("/api/survey.html", "/api/survey.csv"):
                with engine.lock:
                    entries = list(engine.survey)
                if path.endswith("csv"):
                    self._send_file(extras.report_csv(entries), "text/csv", "soniccam_survey.csv")
                else:
                    self._send_file(extras.report_html(entries), "text/html", "soniccam_survey.html")
            elif path == "/api/pano.jpg":
                jpg = engine.pano_jpeg()
                if jpg is None:
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/api/listen.wav":
                self._listen_stream()
            elif path == "/video_feed":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while engine.running:
                        jpg = engine.render_jpeg()
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        time.sleep(0.035)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            if not self._allowed():
                return
            path = urllib.parse.urlparse(self.path).path
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 <= length <= 65536:
                self.send_error(HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                body = {}
            if not isinstance(body, dict):
                body = {}
            wizard = {"/api/miccal": engine.miccal_action, "/api/camera": engine.camera_action,
                      "/api/mode": engine.analyse_mode, "/api/pano": engine.pano_action}.get(path)
            if wizard:
                try:
                    self._send_json(wizard(body))
                except (ValueError, RuntimeError, OSError, KeyError, cv2.error) as e:
                    self._send_json({"ok": False, "error": str(e)})
            elif path == "/api/autofocus":
                self._send_json(engine.auto_focus())
            elif path == "/api/analyse":
                self._send_json(engine.analyse())
            elif path == "/api/record":
                self._send_json(engine.toggle_raw_record())
            elif path == "/api/autoband":
                self._send_json(engine.auto_band())
            elif path == "/api/listen":
                self._send_json(engine.set_listen_aim(body))
            elif path == "/api/survey/add":
                self._send_json(engine.survey_add(body))
            elif path == "/api/survey/clear":
                self._send_json(engine.survey_clear())
            elif path == "/api/config":
                self._send_json(engine.update_config(body))
            elif path == "/api/click":
                u, v = _finite(body.get("u", 0.5)), _finite(body.get("v", 0.5))
                if u is None or v is None or not (0 <= u <= 1 and 0 <= v <= 1):
                    self._send_json({"ok": False, "error": "u, v must be 0..1"}, 400)
                else:
                    self._send_json(engine.click_video(u, v, body.get("mode", "record")))
            elif path == "/api/calib/fit":
                self._send_json(engine.fit_and_save())
            elif path == "/api/calib/reset":
                self._send_json(engine.reset_calibration(bool(body.get("clear_saved", False))))
            elif path == "/api/clip/toggle":
                self._send_json(engine.toggle_clip_record())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="SonicCam-64 Pro Live Web UI")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--camera", default="/dev/video0")
    ap.add_argument("--rp-port", default="/dev/ttyACM0")
    ap.add_argument("--url", default="ftdi://0x0403:0x6014/1")
    ap.add_argument("--replay", help="play a raw .npz recording instead of using the hardware")
    ap.add_argument("--token", help="access token for non-localhost --host (random if omitted)")
    args = ap.parse_args()

    token = None if args.host in LOCAL_HOSTS else (args.token or secrets.token_urlsafe(16))
    engine = SonicCamEngine(camera_dev=args.camera, rp_port=args.rp_port, ftdi_url=args.url, replay=args.replay)
    engine.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(engine, token))
    print(f"[web] SonicCam-64 Pro UI running at http://{args.host}:{args.port}/" + (f"?token={token}" if token else ""))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        engine.stop()
        server.server_close()


if __name__ == "__main__":
    main()
