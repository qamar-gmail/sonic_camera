#!/usr/bin/env python3
"""Capture and compare PDM mic samples. See ../MIC_TEST_PLAN.md.

  mic_analyze.py capture LM4H_1_quiet            (also LM4H_1_25, _32, _40, _40a45)
  mic_analyze.py capture LU4H_1_40 --lu4h
  mic_analyze.py report captures/*.bin
  mic_analyze.py selftest
"""
import base64
import subprocess
import sys
from pathlib import Path

import numpy as np

FS = 3_072_000
BAND = (20_000, 45_000)
HERE = Path(__file__).resolve().parent


def capture(name, lu4h):
    out = subprocess.run(
        ["mpremote", "exec", f"LU4H={lu4h}", "run", str(HERE / "pico_capture.py")],
        check=True, capture_output=True, text=True, timeout=300,
    ).stdout.split()
    raw = base64.b64decode("".join(out[out.index("BEGIN") + 1:out.index("END")]))
    assert len(raw) == 32768 * 4, f"short capture: {len(raw)} bytes"
    path = HERE / "captures" / f"{name}.bin"
    path.parent.mkdir(exist_ok=True)
    path.write_bytes(raw)
    ones = np.unpackbits(np.frombuffer(raw, np.uint8)).mean()
    print(f"{path}: ones {ones:.1%}")
    assert 0.2 < ones < 0.8, "data line looks stuck: check wiring and power"


def bits(raw):
    # little-endian words, first bit in the MSB
    return np.unpackbits(np.frombuffer(raw, "<u4").astype(">u4").view(np.uint8)) * 2.0 - 1.0


def spectrum(x):
    """Power per bin; a full-scale sine sums to 0.5 over its bins."""
    w = np.hanning(len(x))
    p = np.abs(np.fft.rfft((x - x.mean()) * w)) ** 2 * 2 / (len(x) * np.sum(w * w))
    return np.fft.rfftfreq(len(x), 1 / FS), p


def db(p):
    return 10 * np.log10(p + 1e-30)


def measure(x, tone_hz=None):
    """(noise dBFS in BAND, tone dBFS or None). Tone bins are left out of the noise."""
    f, p = spectrum(x)
    band = (f >= BAND[0]) & (f <= BAND[1])
    tone = None
    if tone_hz:
        near = np.flatnonzero(np.abs(f - tone_hz) <= 1000)
        k = near[np.argmax(p[near])]
        tone = db(p[k - 5:k + 6].sum())
        band[k - 5:k + 6] = False
    return db(p[band].sum()), tone


def report(paths):
    # PART_SAMPLE_CONDITION[_anything].bin; SNR = tone minus that sample's quiet noise
    runs = {}
    for path in map(Path, paths):
        part, sample, cond = path.stem.split("_")[:3]
        runs.setdefault((part, sample), {}).setdefault(cond, []).append(path)
    snr = {}
    for (part, sample), conds in sorted(runs.items()):
        assert "quiet" in conds, f"{part}_{sample}: no quiet capture"
        noise = measure(bits(conds["quiet"][0].read_bytes()))[0]
        print(f"{part}_{sample} noise {BAND[0] // 1000}-{BAND[1] // 1000} kHz: {noise:.1f} dBFS")
        for cond in sorted(set(conds) - {"quiet"}):
            for path in conds[cond]:  # repeats show the refit error
                tone = measure(bits(path.read_bytes()), int(cond.split("a")[0]) * 1000)[1]
                print(f"  {path.stem}: tone {tone:.1f} dBFS, SNR {tone - noise:.1f} dB")
            snr.setdefault((part, cond), []).append(
                measure(bits(conds[cond][0].read_bytes()), int(cond.split("a")[0]) * 1000)[1] - noise)
    verdict(snr)


def verdict(snr):
    need = ["25", "32", "40"]
    if any(len(snr.get((p, c), [])) < 3 for p in ("LM4H", "LU4H") for c in need):
        print("No verdict: need 25, 32 and 40 kHz for three samples of each part.")
        return
    keep = True
    for c in need:
        lm, lu = np.array(snr["LM4H", c]), np.array(snr["LU4H", c])
        print(f"{c} kHz: LM4H {lm.mean():.1f} (spread {np.ptp(lm):.1f}), LU4H {lu.mean():.1f} dB")
        keep &= lm.mean() >= lu.mean() - 6 and np.ptp(lm) <= 3
    if max(np.mean(snr["LM4H", "40"]), np.mean(snr["LU4H", "40"])) < 20:
        print("Neither reaches 20 dB at 40 kHz: check the source and jig first.")
    else:
        print("Verdict:", "keep LM4H" if keep else "choose LU4H (check sourcing, footprint, clock start-up)")


def selftest():
    # second-order sigma-delta of a -6 dBFS 40 kHz tone, packed the way the Pico sends it
    s = 0.5 * np.sin(2 * np.pi * 40_000 / FS * np.arange(1 << 17))
    i1 = i2 = y = 0.0
    out = np.empty(len(s), np.uint8)
    for n, v in enumerate(s):
        i1 += v - y
        i2 += i1 - y
        y = 1.0 if i2 >= 0 else -1.0
        out[n] = y > 0
    raw = np.packbits(out).view(">u4").astype("<u4").tobytes()
    assert np.array_equal(bits(raw), out * 2.0 - 1.0)
    noise, tone = measure(bits(raw), 40_000)
    assert abs(tone - db(0.125)) < 0.5 and tone - noise > 30, (tone, noise)
    print(f"selftest ok: tone {tone:.1f} dBFS, noise {noise:.1f} dBFS")


if __name__ == "__main__":
    cmd, *args = sys.argv[1:] or ["help"]
    if cmd == "capture" and args:
        capture(args[0], "--lu4h" in args)
    elif cmd == "report" and args:
        report(args)
    elif cmd == "selftest":
        selftest()
    else:
        sys.exit(__doc__)
