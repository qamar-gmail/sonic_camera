import json
import math
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import dsp  # noqa: E402

C = dsp.load_mic_coords()
TX = np.linspace(-1.05, 1.05, 57)
TY = np.linspace(0.78, -0.78, 41)
FR = np.fft.rfftfreq(dsp.NFFT, 1 / dsp.FS)


def point(ax, ay, z=1.0):
    return (z * math.tan(math.radians(ax)), z * math.tan(math.radians(ay)), z)


def spectra(pcm, lo, hi, n=8):
    bins = np.where((FR >= lo) & (FR <= hi))[0]
    bins = bins[np.linspace(0, len(bins) - 1, n, dtype=int)]
    return dsp.csm(dsp.snapshots(pcm)[:, bins, :]), FR[bins]


def angle(j):
    iy, ix = divmod(int(j), len(TX))
    return math.degrees(math.atan(TX[ix])), math.degrees(math.atan(TY[iy]))


def beam(S, f, nu=1.0, z=1.0):
    return dsp.beamform(S, dsp.steering(C, dsp.grid(TX, TY, z), f, 343.0), nu)


@pytest.mark.parametrize("ax,ay", [(0, 0), (10, 0), (-20, 12), (25, -18)])
@pytest.mark.parametrize("nu", [1.0, 6.0])
def test_peak_direction(ax, ay, nu):
    S, f = spectra(dsp.synth(C, point(ax, ay), noise=300.0), 8000, 42000)
    got = angle(np.argmax(beam(S, f, nu)))
    assert abs(got[0] - ax) < 2.5 and abs(got[1] - ay) < 2.5, got


def test_swapped_pairs_regression():
    """Swapping the two mics of every PDM pair must wreck an off-axis 40 kHz map (issue #2)."""
    pcm = dsp.synth(C, point(10, 0), band=(39000.0, 41000.0))
    good = beam(*spectra(pcm, 39200, 40800))
    bad = beam(*spectra(pcm[:, np.arange(64) ^ 1], 39200, 40800))
    assert abs(angle(np.argmax(good))[0] - 10) < 2.5
    assert 10 * math.log10(good.max() / bad.max()) > 5  # coherent gain is lost


def test_level_is_independent_of_nu():
    S, f = spectra(dsp.synth(C, point(0, 0)), 8000, 30000)
    a, b = (10 * math.log10(beam(S, f, nu).max()) for nu in (1.0, 6.0))
    per_mic = 10 * math.log10(np.real(np.trace(S, axis1=1, axis2=2)).sum() / 64)
    assert abs(a - per_mic) < 1.5 and abs(b - per_mic) < 1.5


def test_droop_gain():
    db = 20 * np.log10(dsp.droop_gain([0.0, 20000.0, 40000.0]))
    assert np.allclose(db, [0.0, 1.9, 7.9], atol=0.15)


def test_auto_focus():
    S, f = spectra(dsp.synth(C, (0.05, 0.0, 0.5)), 20000, 42000)
    assert abs(dsp.auto_focus(S, f, C, 343.0, TX, TY) - 0.5) < 0.1


def test_clean_sc_resolves_two_sources():
    a = dsp.synth(C, point(-12, 0), seed=1, amp=3000)
    b = dsp.synth(C, point(14, 8), seed=2, amp=1200)
    S, f = spectra(a + b, 10000, 40000)
    q = dsp.clean_sc(S, dsp.steering(C, dsp.grid(TX, TY, 1.0), f, 343.0))
    for ax, ay in ((-12, 0), (14, 8)):
        near = sum(q[j] for j in np.nonzero(q)[0] if math.hypot(angle(j)[0] - ax, angle(j)[1] - ay) < 5)
        assert near > 0.05 * q.sum()


def test_recording_round_trip(tmp_path):
    pcm = dsp.synth(C, point(0, 0), n=1024)
    dsp.save_recording(tmp_path / "r.npz", pcm, c_ms=340.0)
    r = dsp.load_recording(tmp_path / "r.npz")
    assert np.array_equal(r["pcm"], pcm) and float(r["c_ms"]) == 340.0 and r["coords"].shape == (64, 3)
    try:
        import h5py
    except ImportError:
        return
    dsp.export_h5(tmp_path / "r.npz", tmp_path / "r.h5")
    with h5py.File(tmp_path / "r.h5") as h:
        assert h["time_data"].shape == pcm.shape and h["time_data"].attrs["sample_freq"] == 96000.0


def test_replay_engine_and_http_guards(tmp_path):
    web = pytest.importorskip("soniccam_web")
    web.CALIB_PATH = tmp_path / "none.json"
    dsp.save_recording(tmp_path / "r.npz", dsp.synth(C, point(15, -8, 1.2), n=8192), c_ms=343.0)
    engine = web.SonicCamEngine(camera_dev="/dev/does-not-exist", replay=tmp_path / "r.npz")
    servers = []
    try:
        engine.update_config({"f_lo": 8000, "f_hi": 40000, "z_dist": "nan", "squelch_db": 0})
        assert engine.z_dist == 1.2
        engine.start()
        for _ in range(100):
            if engine.last_csm is not None and engine.peak_snr_db:
                break
            time.sleep(0.1)
        st = engine.get_state()
        assert abs(st["peak_ang_x"] - 15) < 3 and abs(st["peak_ang_y"] + 8) < 3, st
        top = engine.analyse()["sources"][0]
        assert abs(top["ang_x"] - 15) < 3 and abs(top["ang_y"] + 8) < 3
        assert engine.auto_focus()["ok"] and engine.render_jpeg()

        def status(token, path="/api/state", headers=None, data=None):
            srv = ThreadingHTTPServer(("127.0.0.1", 0), web.make_handler(engine, token))
            servers.append(srv)
            threading.Thread(target=srv.serve_forever, daemon=True).start()
            req = urllib.request.Request(f"http://127.0.0.1:{srv.server_port}{path}", data=data, headers=headers or {})
            try:
                return urllib.request.urlopen(req, timeout=5).status
            except urllib.error.HTTPError as e:
                return e.code

        post = json.dumps({}).encode()
        assert status(None) == 200
        assert status(None, headers={"Host": "evil.example"}) == 403
        assert status(None, "/api/config", {"Origin": "http://evil.example"}, post) == 403
        assert status("s3cret") == 403
        assert status("s3cret", "/api/state?token=s3cret") == 200
        assert status("s3cret", headers={"Cookie": "sc_token=s3cret"}) == 200
    finally:
        engine.stop()
        engine.running = False
        for srv in servers:
            srv.shutdown()
            srv.server_close()
