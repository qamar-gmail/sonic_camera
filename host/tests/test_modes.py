import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import dsp  # noqa: E402
import modes  # noqa: E402

C = dsp.load_mic_coords()
P = np.array([0.2, -0.1, 1.0])
FS = dsp.FS
T = np.arange(int(FS * 1.5)) / FS


def capture(src, noise=30.0):
    """(n, 64) int16: mono source at P with per-mic delays."""
    f = np.fft.rfftfreq(len(src), 1 / FS)
    d = np.linalg.norm(C - P, axis=1)
    x = np.fft.irfft(np.fft.rfft(src)[:, None] * np.exp(-2j * np.pi * f[:, None] * d / 343.0), n=len(src), axis=0)
    x += noise * np.random.default_rng(1).standard_normal(x.shape)
    return x.astype(np.int16)


def env(src):
    return modes.beam_envelope(capture(src), C, P, 343.0, 20e3, 44e3)


def test_prpd_finds_mains_and_two_clusters():
    rng = np.random.default_rng(0)
    src = np.zeros(len(T))
    for phase in (0.2, 0.7):  # cycles of a 60.07 Hz grid, half a period apart
        for t0 in (np.arange(1, 88) + phase) / 60.07:
            i = int(t0 * FS)
            src[i : i + 40] += 8000 * np.sin(2 * np.pi * 32e3 * T[:40]) * np.hanning(40) * rng.uniform(0.5, 1.0)
    r = modes.prpd(env(src))
    assert r["periodic"] and r["mains_hz"] == 60 and abs(r["f0_hz"] - 60.07) < 0.03
    # phase is measured at the array: add propagation delay and the 20-sample pulse centre
    shift = 360 * 60.07 * (np.linalg.norm(P) / 343.0 + 20 / FS)
    for want in (72 + shift, 252 + shift):
        near = np.abs((r["phase_deg"] - want + 180) % 360 - 180) < 12
        assert near.sum() > 70
    assert len(r["phase_deg"]) < 200 and r["hist"].sum() == len(r["phase_deg"])


def test_noise_is_not_periodic():
    e = env(1000 * np.random.default_rng(2).standard_normal(len(T)))
    assert not modes.prpd(e)["periodic"]
    assert not modes.envelope_spectrum(e)["peaks"]


def test_envelope_spectrum_finds_modulation():
    noise = np.random.default_rng(3).standard_normal(len(T))
    r = modes.envelope_spectrum(env(2000 * noise * (1 + 0.6 * np.sin(2 * np.pi * 87 * T))))
    assert abs(r["peaks"][0]["hz"] - 87) < 1.0


def test_panorama_follows_pan():
    rng = np.random.default_rng(4)
    world = cv2.resize(rng.integers(0, 255, (100, 240, 3), np.uint8), (1920, 800), interpolation=cv2.INTER_CUBIC)
    w, h, fov = 640, 480, 70.0
    f = w / 2 / math.tan(math.radians(fov / 2))
    K = np.array([[f, 0, w / 2 - 0.5], [0, f, h / 2 - 0.5], [0, 0, 1]])
    Kw = np.array([[f, 0, 959.5], [0, f, 399.5], [0, 0, 1]])
    pano = modes.Panorama(fov_x_deg=fov)
    yaws = range(-20, 21, 5)
    for yaw in yaws:
        a = math.radians(yaw)
        R = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
        M = Kw @ R @ np.linalg.inv(K)  # camera pixel -> world pixel
        frame = cv2.warpPerspective(world, M, (w, h), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR)
        # the same sound source (world centre, yaw 0) as each frame sees it
        sx = f * math.tan(-a) + w / 2 - 0.5
        xx, yy = np.meshgrid(np.arange(w), np.arange(h))
        assert pano.add(frame, np.exp(-((xx - sx) ** 2 + (yy - h / 2) ** 2) / 200.0))
    assert abs(pano.prev[2] - f * math.radians(yaws[-1] - yaws[0])) < 6 and abs(pano.prev[3]) < 4
    hot = np.nonzero(pano.heat > 0.5)[1]
    assert hot.max() - hot.min() < 35  # one spot, not one per frame
    out = pano.render()
    assert 850 < out.shape[1] < 900 and out.dtype == np.uint8
    assert not pano.add(np.zeros((h, w, 3), np.uint8))
