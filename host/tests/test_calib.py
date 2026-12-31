import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
pytest.importorskip("scipy")
pytest.importorskip("serial")
import calib  # noqa: E402
import dsp  # noqa: E402

C = dsp.load_mic_coords()
FR = np.fft.rfftfreq(dsp.NFFT, 1 / dsp.FS)
POS = [(0.0, 0.0, 1.0), (0.35, 0.05, 1.0), (-0.2, 0.25, 0.9), (0.1, -0.3, 1.1)]
DEAD = 17


def distort(pcm, db, delay):
    x = np.fft.rfft(pcm.astype(float), axis=0)
    f = np.fft.rfftfreq(len(pcm), 1 / dsp.FS)
    x *= 10 ** (db / 20) * np.exp(-2j * np.pi * f[:, None] * delay[None, :])
    y = np.fft.irfft(x, n=len(pcm), axis=0)
    y[:, DEAD] = np.random.default_rng(1).standard_normal(len(pcm))
    return np.clip(y, -32768, 32767).astype(np.int16)


def test_recovers_random_gain_and_phase(tmp_path):
    rng = np.random.default_rng(3)
    db, delay = rng.uniform(-3, 3, 64), rng.uniform(-2e-6, 2e-6, 64)  # +-29 deg at 40 kHz
    caps = []
    for i, p in enumerate(POS):
        pcm = distort(dsp.synth(C, p, noise=200.0, seed=i), db, delay)
        caps.append((pcm, np.add(p, rng.uniform(-0.01, 0.01, 3))))  # tape-measure error: +-1 cm
    cal = calib.solve(caps, C)
    assert cal["bad"] == [DEAD]

    good = np.arange(64) != DEAD
    truth = 10 ** (db / 20) * np.exp(-2j * np.pi * 40e3 * delay)
    err = (calib.mic_gain(cal, [40e3])[0] / truth)[good]
    err /= np.mean(err / np.abs(err)) * np.median(np.abs(err))  # common gain/phase is arbitrary
    assert np.degrees(np.abs(np.angle(err))).max() < 10
    assert np.abs(20 * np.log10(np.abs(err))).max() < 0.5

    # end to end: the corrected 40 kHz map of a new direction regains its coherent gain
    pcm = distort(dsp.synth(C, (0.2, 0.1, 1.0), seed=9), db, delay)
    bins = np.flatnonzero((FR > 39e3) & (FR < 41e3))
    X = dsp.snapshots(pcm)[:, bins, :]
    A = dsp.steering(C, np.array([(0.2, 0.1, 1.0)]), FR[bins], 343.0)
    coherence = lambda S: dsp.beamform(S, A)[0] / np.real(np.einsum("fmm->", S)) * 64
    assert coherence(dsp.csm(calib.apply(X, FR[bins], cal))) > 0.95 > coherence(dsp.csm(X))

    # storage: fits the firmware limit and survives both round trips
    path = tmp_path / "cal.json"
    calib.save(path, cal)
    assert calib.load(path) == cal
    store = {}

    def run(expr, port):
        if "cal_set" in expr:
            store["cal"] = json.loads(expr[len("main.handle_cmd('cal_set "):-2])
        return {"ok": True, "cal": store.get("cal")}

    assert calib.push(cal, run=run)["ok"]
    assert calib.pull(run=run) == cal
    assert len(json.dumps(cal, separators=(",", ":"))) < calib.CAL_MAX
