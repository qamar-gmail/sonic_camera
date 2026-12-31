#!/usr/bin/env python3
"""Shared SonicCam-64 DSP (numpy only, no hardware imports).

`python dsp.py rec.npz rec.h5` exports a recording to Acoular TimeSamples HDF5 (needs h5py).
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

MIC_XML = Path(__file__).resolve().parent.parent / "docs/soniccam64_acoular_micgeom.xml"
FS = 96000.0
NFFT = 512
F_PDM = 3.072e6
N = 64


def load_mic_coords():
    """(64, 3) mic positions in metres."""
    return np.array([[float(p.attrib[k]) for k in "xyz"] for p in ET.parse(MIC_XML).findall(".//pos")])


# CIC decimation of the loaded bitstream in 96 kS/s mode: 32 = original, 16 = CIC + half-band FIR.
cic_r = 32


def detect_cic(run, port=None):
    """Read it from FPGA register 0x0C; old bitstreams answer 0xDEAD."""
    global cic_r
    cic_r = 16 if run("main.handle_cmd('fpga_read 0x0C')", port).get("dec") == 16 else 32
    return cic_r


def droop_gain(freqs, fs=FS):
    """Inverse of the FPGA's 3rd-order CIC magnitude (the half-band after it is flat)."""
    f = np.asarray(freqs, float) / F_PDM
    r = cic_r * round(FS / fs)
    return np.abs(np.sinc(f) / np.sinc(f * r)) ** 3


def snapshots(pcm, nfft=NFFT):
    """Hann-windowed, 50 % overlapped spectra of all of pcm (samples, 64) -> (blocks, bins, 64)."""
    x = pcm.astype(np.float32) - pcm.mean(axis=0, dtype=np.float32)
    blk = np.lib.stride_tricks.sliding_window_view(x, nfft, axis=0)[:: nfft // 2]  # (B, 64, nfft)
    return np.fft.rfft(blk * np.hanning(nfft).astype(np.float32), axis=2).transpose(0, 2, 1)


def csm(X):
    """Cross-spectral matrices (bins, 64, 64) from snapshots (blocks, bins, 64)."""
    return np.einsum("bfm,bfn->fmn", X, np.conj(X), optimize=True) / X.shape[0]


def grid(tx, ty, z):
    """Focus points (P, 3) on the plane at distance z for tangent-plane axes tx, ty."""
    TX, TY = np.meshgrid(tx, ty)
    return np.stack([TX.ravel() * z, TY.ravel() * z, np.full(TX.size, z)], axis=1)


def steering(coords, points, freqs, c_ms):
    """(F, P, 64) conjugate steering e^{+jk(d_pm - |p|)} / 64."""
    rel = np.linalg.norm(points[:, None, :] - coords[None, :, :], axis=2) - np.linalg.norm(points, axis=1)[:, None]
    A = np.empty((len(freqs),) + rel.shape, np.complex64)
    for i, f in enumerate(freqs):
        A[i] = np.exp(2j * math.pi * f / c_ms * rel) / N
    return A


def _no_diag(S):
    return S * (1.0 - np.eye(N))


def beamform(S, A, nu=1.0, bins=None, k=8):
    """Functional beamforming (nu=1: DAS) with diagonal removal, summed over bins.

    S: (F, 64, 64); A: steering(); bins: index into A for each S (default 0..F-1).
    Returns linear power per grid point, scaled as the source's per-mic bin power.
    """
    w, U = np.linalg.eigh(_no_diag(S))  # negative eigenvalues come from removing the diagonal
    V = U[:, :, -k:] * (np.maximum(w[:, -k:], 0.0) ** (0.5 / nu))[:, None, :]
    power = 0.0
    for i, b in enumerate(range(len(S)) if bins is None else bins):
        B = A[b] @ V[i].astype(np.complex64)
        pf = np.sum(B.real**2 + B.imag**2, axis=1, dtype=np.float64) * N
        power = power + pf**nu / N
    return power


def clean_sc(S, A, bins=None, max_iter=8):
    """CLEAN-SC (Sijtsma) with diagonal removal -> source power per grid point."""
    clean = np.zeros(A.shape[1])
    norm = N * (N - 1)
    for i, b in enumerate(range(len(S)) if bins is None else bins):
        E = A[b] * N  # rows are g^H
        D = _no_diag(S[i]).astype(np.complex128)
        dirty = np.real(np.sum((E @ D.astype(np.complex64)) * np.conj(E), axis=1)) / norm
        left = np.abs(D).sum()
        for _ in range(max_iter):
            j = int(np.argmax(dirty))
            p = dirty[j]
            if p <= 0:
                break
            g = np.conj(E[j]).astype(np.complex128)
            w = g / math.sqrt(norm)
            v = D @ w / p
            h = g
            for _ in range(10):
                Hw = np.abs(h) ** 2 * w
                h = (v + Hw) / np.sqrt(1.0 + np.real(np.vdot(w, Hw)))
            D2 = D - p * _no_diag(np.outer(h, np.conj(h)))
            if np.abs(D2).sum() >= left:
                break
            D, left = D2, np.abs(D2).sum()
            clean[j] += p
            dirty -= p * (np.abs(E @ h.astype(np.complex64)) ** 2 - np.sum(np.abs(h) ** 2)) / norm
    return clean


def auto_focus(S, freqs, coords, c_ms, tx, ty, distances=None):
    """Distance whose DAS map has the highest peak (sweep)."""
    if distances is None:
        distances = np.geomspace(0.25, 4.0, 25)
    peaks = [beamform(S, steering(coords, grid(tx, ty, z), freqs, c_ms)).max() for z in distances]
    return float(distances[int(np.argmax(peaks))])


def synth(coords, source, fs=FS, n=NFFT * 8, c_ms=343.0, band=(2000.0, 44000.0), amp=3000.0, noise=0.0, seed=0):
    """int16 (n, 64) capture of a band-limited random point source at source=(x, y, z) metres."""
    rng = np.random.default_rng(seed)
    f = np.fft.rfftfreq(n, 1.0 / fs)
    spec = np.where((f >= band[0]) & (f <= band[1]), np.exp(2j * np.pi * rng.random(len(f))), 0)
    d = np.linalg.norm(coords - np.asarray(source, float), axis=1)
    x = np.fft.irfft(spec[:, None] * np.exp(-2j * np.pi * f[:, None] * d[None, :] / c_ms), n=n, axis=0)
    x = x * amp / x.std() + noise * rng.standard_normal(x.shape)
    return np.clip(x, -32768, 32767).astype(np.int16)


def save_recording(path, pcm, fs=FS, c_ms=343.0, gain=2, coords=None):
    np.savez_compressed(path, pcm=pcm, fs=fs, c_ms=c_ms, gain=gain, coords=load_mic_coords() if coords is None else coords, cic_r=cic_r)


def load_recording(path):
    with np.load(path, allow_pickle=False) as d:
        r = {k: d[k] for k in d.files}
    if r["pcm"].ndim != 2 or r["pcm"].shape[1] != N or len(r["pcm"]) < NFFT:
        raise ValueError(f"{path}: need pcm of shape (>={NFFT}, {N})")
    global cic_r
    cic_r = int(r.get("cic_r", 32))  # droop correction must match the bitstream that recorded it
    return r


def export_h5(npz, h5):
    import h5py

    r = load_recording(npz)
    with h5py.File(h5, "w") as f:
        f.create_dataset("time_data", data=r["pcm"].astype(np.float32)).attrs["sample_freq"] = float(r["fs"])


if __name__ == "__main__":
    export_h5(sys.argv[1], sys.argv[2])
