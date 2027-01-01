"""Pure helpers for the web app: health hints, auto band, listen mode, leak grade, survey report."""
import base64
import csv
import html
import io
import math
import struct

import numpy as np

import dsp

GRADES = ("small", "medium", "large")
FIELDS = ("time", "label", "location", "note", "grade", "level_1m_db", "f_lo", "f_hi", "ang_x", "ang_y", "z_m", "temp_c")


def channel_health(pcm):
    """Dead (silent or far below the median) and clipping mics, 1-based."""
    rms = np.std(pcm.astype(np.float32), axis=0)
    dead = np.nonzero((rms < 1.0) | (rms < 0.05 * np.median(rms)))[0] + 1
    clip = np.nonzero(np.mean(np.abs(pcm.astype(np.int32)) >= 32760, axis=0) > 0.001)[0] + 1
    return dead.tolist(), clip.tolist()


def hints(dead, clip, gaps, overruns, temp_c, cam_ok, audio_age_s, last_err, replay=False):
    h = []
    if audio_age_s is None or audio_age_s > 2.0:
        h.append("No microphone data: check the USB-C cable, that the FT232H is not claimed by ftdi_sio, and that the FPGA loaded.")
    if len(dead) == 64:
        h.append("All mics silent: check the PDM clock buffer and FPGA configuration.")
    elif dead:
        h.append(f"Silent or weak mics {dead}: look for a blocked port hole or a bad solder joint.")
    if clip:
        h.append(f"Clipping on mics {clip}: lower the FPGA gain shift or move away from the source.")
    if gaps:
        h.append(f"{gaps} sequence gaps: USB is dropping frames; use a direct port and close other programs.")
    if overruns:
        h.append(f"{overruns} FPGA FIFO overruns: the PC is not reading fast enough.")
    if temp_c is None and not replay:
        h.append("No temperature reading: the speed of sound is a default value.")
    if not cam_ok:
        h.append("Camera not open: check the camera connector or pass --camera.")
    if last_err:
        h.append(f"Last error: {last_err}")
    return h


def auto_band(pcm, fs=dsp.FS, f_min=1000.0, f_max=44000.0):
    """(f_lo, f_hi) around the strongest spatially coherent spectral peak."""
    X = dsp.snapshots(pcm)  # (blocks, bins, 64)
    f = np.fft.rfftfreq(dsp.NFFT, 1.0 / fs)
    idx = np.nonzero((f >= f_min) & (f <= f_max))[0]
    Y = X[:, idx, :]
    w = np.linalg.eigvalsh(np.einsum("afm,bfm->fab", Y, np.conj(Y)))
    level = np.maximum(w.sum(axis=1), 1e-12)
    score = w[:, -1] / level * np.log10(1.0 + level / np.median(level))
    p = lo = hi = int(np.argmax(score))
    while lo > 0 and score[lo - 1] > 0.5 * score[p]:
        lo -= 1
    while hi < len(idx) - 1 and score[hi + 1] > 0.5 * score[p]:
        hi += 1
    return (float(max(f_min, min(f[idx[lo]], f[idx[p]] - 1000.0))),
            float(min(f_max, max(f[idx[hi]], f[idx[p]] + 1000.0))))


class Listen:
    """Delay-and-sum toward a point, ultrasound shifted down to audible. int16 mono at fs/2."""

    PAD = 1024  # block-edge margin; output lags by PAD/2 samples

    def __init__(self):
        self.tail = np.zeros((self.PAD, dsp.N), np.float32)
        self.n = 0  # samples consumed, keeps the mixer phase continuous
        self.gain = 0.0

    def block(self, pcm, coords, point, c_ms, f_lo, f_hi, fs=dsp.FS):
        x = np.concatenate([self.tail, pcm.astype(np.float32) - pcm.mean(axis=0, dtype=np.float32)])
        self.tail = x[-self.PAD:]
        m = len(x)
        f = np.fft.rfftfreq(m, 1.0 / fs)
        shift = f_lo - 500.0 if f_lo >= 16000.0 else 0.0
        band = (f >= f_lo) & (f <= min(f_hi, shift + 22000.0))  # stays under fs/4 after the shift
        delay = (np.linalg.norm(coords - point, axis=1) - np.linalg.norm(point)) / c_ms
        full = np.zeros(m, complex)
        full[: len(f)][band] = 2.0 * np.mean(np.fft.rfft(x, axis=0)[band] * np.exp(2j * np.pi * f[band, None] * delay), axis=1)
        t = (self.n - self.PAD + np.arange(m)) / fs
        y = np.real(np.fft.ifft(full) * np.exp(-2j * np.pi * shift * t))
        y = y[self.PAD // 2 : self.PAD // 2 + len(pcm)][self.n & 1 :: 2]
        self.n += len(pcm)
        target = 16000.0 / max(float(np.abs(y).max(initial=0.0)), 1.0)
        self.gain = target if not self.gain else min(target, 0.9 * self.gain + 0.1 * target)
        return np.clip(y * self.gain, -32768, 32767).astype("<i2").tobytes()


def wav_header(rate=48000):
    """Endless mono int16 WAV header."""
    n = 0x7FFFFF00
    return struct.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", n + 36, b"WAVE", b"fmt ", 16, 1, 1, rate, rate * 2, 2, 16, b"data", n)


def leak_grade(peak_db, z_m, gain_shift, ref_db):
    """(level referred to 1 m and gain shift 2, small/medium/large). Uncalibrated and relative."""
    level = peak_db + 20.0 * math.log10(max(z_m, 0.05)) - 6.02 * (gain_shift - 2)
    return level, GRADES[int(level >= ref_db) + int(level >= ref_db + 10.0)]


def report_csv(entries):
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(FIELDS)
    for e in entries:
        row = []
        for k in FIELDS:
            v = e.get(k, "")
            if isinstance(v, str) and v.startswith(("=", "+", "-", "@", "\t", "\r")):
                v = "'" + v  # spreadsheet formula injection
            row.append(v)
        w.writerow(row)
    return out.getvalue()


def report_html(entries):
    esc = lambda v: html.escape(str(v), quote=True)
    cards = []
    for i, e in enumerate(entries, 1):
        sp = e.get("spectrum") or [0]
        pts = " ".join(f"{j * 4},{max(0, min(80, 80 - (float(v) - 35)))}" for j, v in enumerate(sp))
        rows = "".join(f"<tr><th>{k}</th><td>{esc(e.get(k, ''))}</td></tr>" for k in FIELDS)
        img = base64.b64encode(base64.b64decode(e.get("jpg", ""))).decode()
        cards.append(f'<section><h2>{i}. {esc(e.get("label", ""))}</h2><img src="data:image/jpeg;base64,{img}" alt="acoustic map">'
                     f'<table>{rows}</table><svg viewBox="0 0 380 80" width="380" height="80"><polyline fill="none" stroke="#1a7f37" points="{pts}"/></svg>'
                     "<p>Spectrum 0-48 kHz</p></section>")
    return ('<!DOCTYPE html><meta charset="utf-8"><title>SonicCam survey</title>'
            "<style>body{font-family:system-ui;max-width:800px;margin:auto}img{max-width:100%}th{text-align:left;padding-right:12px}section{break-inside:avoid}</style>"
            f"<h1>SonicCam-64 survey ({len(entries)} entries)</h1>"
            "<p>Grades and levels are uncalibrated and relative: compare only readings taken with the same band and setup. Not a leak rate.</p>"
            + "".join(cards))
