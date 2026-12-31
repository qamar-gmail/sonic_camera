"""Extra analysis modes: discharge phase pattern (PRPD), rotating-machine envelope spectrum, acoustic panorama."""
import math

import cv2
import numpy as np
from scipy.signal import find_peaks

import dsp

LIMITS = {
    "prpd": "Phase is relative to the start of the capture, not to the mains voltage. A screening aid only: "
            "not a safety or certification tool. Never approach live equipment on the strength of this display.",
    "bearing": "Envelope peaks show how the sound repeats, not what is broken. Screening, not diagnosis: "
               "compare with a healthy machine at the same speed, band and distance.",
    "panorama": "Stitched for a camera turning on the spot. Positions are approximate and drift over long sweeps; "
                "each heat patch is the loudest value seen while panning, not a simultaneous measurement.",
}
ENV_FS = 4000.0  # envelope rate for spectra
LINE_SNR = 6.0  # envelope line / median floor that counts as periodic


def beam_envelope(pcm, coords, point, c_ms, f_lo, f_hi, fs=dsp.FS):
    """Envelope of the band-limited delay-and-sum signal toward point (x, y, z) metres."""
    n = len(pcm)
    f = np.fft.rfftfreq(n, 1.0 / fs)
    band = (f >= f_lo) & (f <= f_hi)
    delay = (np.linalg.norm(coords - point, axis=1) - np.linalg.norm(point)) / c_ms
    spec = np.zeros(n, complex)  # one-sided x2: the inverse is the analytic signal
    for m in range(dsp.N):  # one mic at a time keeps memory at a few MB per second of audio
        x = pcm[:, m].astype(np.float64)
        spec[: len(f)][band] += np.fft.rfft(x - x.mean())[band] * np.exp(2j * np.pi * f[band] * delay[m])
    return np.abs(np.fft.ifft(spec * (2.0 / dsp.N)))


def _spectrum(env, fs, f_max=1000.0):
    """(freqs, amplitude, median floor, decimated envelope, its rate); zero-padded 4x."""
    q = max(1, int(fs // ENV_FS))
    e = env[: len(env) // q * q].reshape(-1, q).mean(axis=1)
    e = e - e.mean()
    w = np.hanning(len(e))
    nfft = 4 * len(e)
    f = np.fft.rfftfreq(nfft, q / fs)
    a = np.abs(np.fft.rfft(e * w, nfft)) * 2.0 / w.sum()
    keep = f <= f_max
    f, a = f[keep], a[keep]
    return f, a, float(np.median(a[f >= 5.0])) + 1e-12, e, fs / q


def envelope_spectrum(env, fs=dsp.FS, f_min=5.0, f_max=1000.0, n_peaks=5):
    """Bearing / rotating mode. Needs >= 1 s of envelope for about 1 Hz resolution."""
    f, a, floor, _, _ = _spectrum(env, fs, f_max)
    bin_hz = f[1]
    i, _ = find_peaks(a, height=LINE_SNR * floor, distance=max(1, int(2.0 / bin_hz)))
    i = i[f[i] >= f_min]
    i = i[np.argsort(a[i])[::-1][:n_peaks]]
    mean = float(env.mean()) + 1e-12
    return {"freqs": f, "amp": a, "floor": floor,
            "peaks": [{"hz": float(f[j]), "depth": float(a[j] / mean), "snr": float(a[j] / floor)} for j in i],
            "limit": LIMITS["bearing"]}


def prpd(env, fs=dsp.FS, mains=None, k=6.0, bins=(72, 32)):
    """Pulse amplitude against mains phase. mains: 50, 60 or None to choose from the envelope."""
    f, a, floor, e, efs = _spectrum(env, fs)
    line = lambda hz: a[np.abs(f - hz) <= 1.0].max()
    if mains is None:
        mains = max((50.0, 60.0), key=lambda m: line(m) + line(2 * m))
    periodic = max(line(mains), line(2 * mains)) > LINE_SNR * floor
    # refine the actual grid frequency: phase error would otherwise smear the pattern over a long capture
    h = 2 if line(2 * mains) >= line(mains) else 1
    t = np.arange(len(e)) / efs
    cand = np.linspace(mains - 0.3, mains + 0.3, 121)
    f0 = float(cand[np.argmax([abs(np.dot(e, np.exp(-2j * np.pi * h * c * t))) for c in cand])]) if periodic else float(mains)
    med = np.median(env)
    mad = 1.4826 * np.median(np.abs(env - med))
    idx, _ = find_peaks(env, height=med + k * mad, distance=int(0.5e-3 * fs))
    phase = (idx / fs * f0 % 1.0) * 360.0
    amp = env[idx]
    hist = np.histogram2d(phase, amp, bins=bins, range=((0, 360), (0, float(amp.max(initial=1.0)))))[0]
    return {"mains_hz": float(mains), "f0_hz": f0, "periodic": bool(periodic), "phase_deg": phase, "amp": amp,
            "hist": hist, "limit": LIMITS["prpd"]}


class Panorama:
    """Feed camera frames (BGR) and the matching heat overlay (HxW, 0..1, frame pixels) while panning."""

    # ponytail: translation-only chaining on a cylinder, no loop closure or blending; use cv2 bundle
    # adjustment if drift or seams matter.
    def __init__(self, fov_x_deg=76.0, max_size=8000, min_matches=15):
        self.fov = math.radians(fov_x_deg)
        self.max_size, self.min_matches = max_size, min_matches
        self.orb = cv2.ORB_create(1000)
        self.img = self.heat = self.mask = None
        self.prev = None  # (keypoints, descriptors, canvas x, canvas y)
        self.maps = None

    def _cylinder(self, shape):
        h, w = shape[:2]
        f = w / 2.0 / math.tan(self.fov / 2.0)
        cw = int(2 * f * self.fov / 2.0)
        th = (np.arange(cw) - (cw - 1) / 2.0) / f
        v = np.arange(h) - (h - 1) / 2.0
        mx = np.tile(f * np.tan(th) + (w - 1) / 2.0, (h, 1)).astype(np.float32)
        my = (v[:, None] / np.cos(th)[None, :] + (h - 1) / 2.0).astype(np.float32)
        return mx, my

    def add(self, frame, heat=None):
        """False if the frame could not be placed (too little texture, or moved too far)."""
        if self.maps is None:
            self.shape = frame.shape[:2]
            self.maps = self._cylinder(frame.shape)
        if frame.shape[:2] != self.shape:
            raise ValueError("frame size changed")
        warp = lambda im: cv2.remap(im, *self.maps, cv2.INTER_LINEAR)
        cyl = warp(frame)
        valid = warp(np.full(self.shape, 255, np.uint8)) == 255
        ht = warp(np.zeros(self.shape, np.float32) if heat is None else heat.astype(np.float32))
        kp, des = self.orb.detectAndCompute(cv2.cvtColor(cyl, cv2.COLOR_BGR2GRAY), valid.astype(np.uint8) * 255)
        if des is None or len(kp) < self.min_matches:
            return False
        x = y = 0
        if self.prev is not None:
            pkp, pdes, px, py = self.prev
            m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(pdes, des)
            if len(m) < self.min_matches:
                return False
            d = np.array([np.subtract(kp[i.trainIdx].pt, pkp[i.queryIdx].pt) for i in m])
            good = np.linalg.norm(d - np.median(d, axis=0), axis=1) < 4.0
            if good.sum() < self.min_matches:
                return False
            dx, dy = d[good].mean(axis=0)
            x, y = px - dx, py - dy
        return self._paste(cyl, ht, valid, x, y, kp, des)

    def _paste(self, cyl, ht, valid, x, y, kp, des):
        h, w = valid.shape
        if self.img is None:
            self.ox = self.oy = 0  # canvas index of world (0, 0)
            self.img, self.heat, self.mask = np.zeros_like(cyl), np.zeros_like(ht), np.zeros_like(valid)
        ix, iy = int(round(x)) + self.ox, int(round(y)) + self.oy
        H, W = self.mask.shape
        left, top = max(0, -ix), max(0, -iy)
        right, bottom = max(0, ix + w - W), max(0, iy + h - H)
        if W + left + right > self.max_size or H + top + bottom > self.max_size:
            return False
        if left or right or top or bottom:
            pad = ((top, bottom), (left, right))
            self.img = np.pad(self.img, pad + ((0, 0),))
            self.heat, self.mask = np.pad(self.heat, pad), np.pad(self.mask, pad)
            self.ox, self.oy, ix, iy = self.ox + left, self.oy + top, ix + left, iy + top
        roi = np.s_[iy:iy + h, ix:ix + w]
        self.img[roi][valid] = cyl[valid]
        self.heat[roi] = np.maximum(self.heat[roi], np.where(valid, ht, 0))
        self.mask[roi] |= valid
        self.prev = (kp, des, x, y)
        return True

    def render(self, alpha=0.5, threshold=0.05):
        """BGR panorama with the max-hold heat blended in, or None before the first frame."""
        if self.img is None:
            return None
        col = cv2.applyColorMap((np.clip(self.heat, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_JET)
        a = (alpha * (self.heat > threshold))[..., None]
        return (self.img * (1 - a) + col * a).astype(np.uint8)
