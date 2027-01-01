#!/usr/bin/env python3
"""Per-mic complex gain calibration from recordings of one source at known positions.

  python host/calib.py solve a.npz@0,0,1 b.npz@0.3,0,1 c.npz@0,0.25,1 -o mic_cal.json
  python host/calib.py push cal.json | pull cal.json | clear   [--port /dev/ttyACM0]

Positions are x,y,z metres in the array frame and only need to be good to a few cm:
each is refined from the data. ponytail: that refinement absorbs any array-wide linear
phase tilt, so overall pointing is left to camera alignment.
"""
import argparse
import json

import numpy as np
from scipy.optimize import minimize

import dsp
from soniccam_link import rp2040_exec

BAND_HZ = 4000.0          # band width; apply() interpolates dB and phase between band centres
F_LO, F_HI = 2000.0, 46000.0
CAL_MAX = 16384           # same limit as fw/rp2040/main.py


def _refine(v, freqs, coords, pos, c_ms):
    """Source position near pos that makes the measured phases v (bins, 64) most coherent."""
    u = v / np.maximum(np.abs(v), 1e-12)

    def cost(p, use):
        rel = np.linalg.norm(coords - p, axis=1) - np.linalg.norm(p)
        return -np.abs(np.sum(u[use] * np.exp(2j * np.pi / c_ms * freqs[use, None] * rel), axis=1)).mean()

    p = np.asarray(pos, float)
    for fmax in (15e3, 30e3, F_HI):  # coarse to fine, so a few cm of error cannot land on a side lobe
        use = freqs <= fmax
        if use.any():
            p = minimize(cost, p, args=(use,), method="Nelder-Mead",
                         options={"initial_simplex": p + np.vstack([np.zeros(3), 0.01 * np.eye(3)]),
                                  "xatol": 1e-5, "fatol": 1e-9, "maxiter": 600}).x
    return p


def solve(captures, coords=None, c_ms=343.0, fs=dsp.FS):
    """captures: [(pcm (samples, 64) int16, (x, y, z) source metres), ...] -> calibration dict."""
    coords = dsp.load_mic_coords() if coords is None else np.asarray(coords, float)
    freqs = np.fft.rfftfreq(dsp.NFFT, 1.0 / fs)
    band = np.flatnonzero((freqs >= F_LO) & (freqs < F_HI))
    csms = [dsp.csm(dsp.snapshots(pcm[: int(fs)])[:, band, :]) for pcm, _ in captures]
    power = np.median([np.real(np.einsum("fmm->m", R)) for R in csms], axis=0)
    bad = power < np.median(power) / 100.0  # 20 dB down: dead or blocked
    if (~bad).sum() < 48:
        raise ValueError(f"only {(~bad).sum()} working mics: check the array before calibrating")
    good = np.flatnonzero(~bad)

    est, wgt, f_est = [], [], []
    for R, (_, pos) in zip(csms, captures):
        R = R[:, good][:, :, good]
        lam, U = np.linalg.eigh(R)
        share = lam[:, -1] / np.maximum(np.einsum("fmm->f", R).real, 1e-30)
        use = (share > 0.5) & (share > 0)  # bins where one source dominates
        if not use.any():
            raise ValueError(f"no usable signal in the capture at {tuple(pos)}")
        f, v = freqs[band][use], U[use, :, -1]
        p = _refine(v, f, coords[good], pos, c_ms)
        rel = np.linalg.norm(coords[good] - p, axis=1) - np.linalg.norm(p)
        e = v * np.exp(2j * np.pi / c_ms * f[:, None] * rel)  # propagation removed: e ~ mic response
        ref = np.exp(1j * np.angle(np.sum(e / np.abs(e), axis=1))) * np.median(np.abs(e), axis=1)
        est.append(e / ref[:, None])
        wgt.append(share[use])
        f_est.append(f)
    est, wgt, f_est = np.concatenate(est), np.concatenate(wgt), np.concatenate(f_est)

    centres, gain, spread = [], [], []
    for lo in np.arange(F_LO, F_HI, BAND_HZ):
        sel = (f_est >= lo) & (f_est < lo + BAND_HZ)
        if not sel.any():
            continue
        g = np.average(est[sel], axis=0, weights=wgt[sel])
        centres.append(float(np.average(f_est[sel], weights=wgt[sel])))
        gain.append(g)
        spread.append(np.average(np.abs(np.angle(est[sel] * np.conj(g))), axis=0, weights=wgt[sel]))
    gain, spread = np.array(gain), np.degrees(np.median(spread, axis=0))

    # implausible mics: inconsistent between captures, or far off in level
    odd = (spread > 45.0) | (np.abs(20 * np.log10(np.median(np.abs(gain), axis=0))) > 12.0)
    bad[good[odd]] = True
    full = np.ones((len(gain), dsp.N), complex)
    full[:, good] = gain
    full[:, bad] = 1.0
    return {"version": 1, "f": [round(f) for f in centres],
            "db": np.round(20 * np.log10(np.abs(full)), 2).tolist(),
            "deg": np.round(np.degrees(np.angle(full)), 1).tolist(),
            "bad": np.flatnonzero(bad).tolist(),
            "spread_deg": round(float(np.median(spread[~odd])), 1)}


def mic_gain(cal, freqs):
    """Measured complex response (len(freqs), 64), interpolated in dB and unwrapped phase."""
    f, db = np.array(cal["f"], float), np.array(cal["db"], float)
    ph = np.unwrap(np.radians(cal["deg"]), axis=0)
    if cal.get("version") != 1 or db.shape != (len(f), dsp.N) or ph.shape != db.shape:
        raise ValueError("not a version-1 SonicCam calibration")
    amp = 10 ** (np.stack([np.interp(freqs, f, db[:, m]) for m in range(dsp.N)], 1) / 20)
    return amp * np.exp(1j * np.stack([np.interp(freqs, f, ph[:, m]) for m in range(dsp.N)], 1))


def apply(X, freqs, cal):
    """Corrected copy of spectra X (blocks, bins, 64). Bad mics are zeroed, the rest rescaled."""
    w = 1.0 / mic_gain(cal, np.asarray(freqs, float))
    bad = cal.get("bad", [])
    w[:, bad] = 0
    return X * (w * (dsp.N / (dsp.N - len(bad)))).astype(np.complex64)[None]


def save(path, cal):
    with open(path, "w") as f:
        json.dump(cal, f, separators=(",", ":"))


def load(path):
    with open(path) as f:
        cal = json.load(f)
    mic_gain(cal, [F_LO])  # validate
    return cal


def push(cal, port=None, run=rp2040_exec):
    """Store on the RP2040."""
    text = json.dumps(cal, separators=(",", ":"))
    if len(text) > CAL_MAX:
        raise ValueError(f"calibration is {len(text)} bytes, RP2040 limit is {CAL_MAX}")
    res = run(f"main.handle_cmd('cal_set {text}')", port)
    if not res.get("ok"):
        raise RuntimeError(f"cal_set failed: {res}")
    return res


def pull(port=None, run=rp2040_exec):
    """Calibration stored on the RP2040, or None."""
    cal = run("main.handle_cmd('cal_get')", port).get("cal")
    if cal is not None:
        mic_gain(cal, [F_LO])
    return cal


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["solve", "push", "pull", "clear"])
    ap.add_argument("files", nargs="*", help="solve: rec.npz@x,y,z ...; push/pull: cal.json")
    ap.add_argument("-o", "--out", default="mic_cal.json")  # not calibration.json: the web app owns that
    ap.add_argument("--port")
    args = ap.parse_args(argv)
    if args.action == "clear":
        print(rp2040_exec("main.handle_cmd('cal_clear')", args.port))
        return
    if not args.files:
        ap.error(f"{args.action} needs a file")
    if args.action == "push":
        print(push(load(args.files[0]), args.port))
    elif args.action == "pull":
        cal = pull(args.port)
        if cal is None:
            raise SystemExit("no calibration stored on the RP2040")
        save(args.files[0], cal)
    else:
        caps, meta = [], None
        for item in args.files:
            path, sep, xyz = item.rpartition("@")
            pos = [float(v) for v in xyz.split(",")] if sep else []
            if len(pos) != 3 or pos[2] <= 0:
                ap.error(f"expected rec.npz@x,y,z with z > 0, got {item}")
            meta = dsp.load_recording(path)
            caps.append((meta["pcm"], pos))
        if len(caps) < 3:
            print("warning: use at least 3 positions so reflections and position errors average out")
        cal = solve(caps, meta["coords"], float(meta["c_ms"]), float(meta["fs"]))
        save(args.out, cal)
        print(f"wrote {args.out}: {len(cal['f'])} bands, bad mics {[m + 1 for m in cal['bad']]}, "
              f"spread {cal['spread_deg']} deg")


if __name__ == "__main__":
    main()
