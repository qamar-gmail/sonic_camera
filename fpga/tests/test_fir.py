"""Bit-exact check of CIC + half-band FIR: RTL (Icarus) against an integer model.
Run: python3 -m pytest fpga/tests   (needs iverilog and vvp on PATH, numpy)
"""
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

FPGA = Path(__file__).resolve().parents[1]
FRAMES, WARMUP = 150, 80


def coefficients():
    src = (FPGA / "soniccam_top.v").read_text()
    half = [int((sign or "") + v) for sign, v in re.findall(r"5'd\d+: coef_of = (-)?18'sd(\d+);", src)]
    assert len(half) == 16
    h = np.zeros(63, np.int64)
    h[0:31:2], h[32::2], h[31] = half, half[::-1], 1 << 16
    return h


def test_response():
    h = coefficients() / 2**17
    f = np.linspace(0, 0.5, 4001)
    db = 20 * np.log10(np.abs(np.exp(-2j * np.pi * np.outer(f, np.arange(63))) @ h) + 1e-12)
    assert h.sum() == 1.0
    assert np.abs(db[f <= 42 / 192]).max() < 0.02
    assert db[f >= 54 / 192].max() < -60


def stimulus(periods):
    """64 sigma-delta bitstreams, a different tone per channel; a few loud enough to clip."""
    t = np.arange(periods) / 3.072e6
    ch = np.arange(64)
    x = np.where(ch % 16 == 5, 0.9, 0.05 + 0.002 * ch) * np.sin(2 * np.pi * np.outer(t, 1000 + 700 * ch))
    bits, s1, s2, y = np.zeros(x.shape, np.uint8), 0.0, 0.0, np.ones(64)
    for n in range(periods):
        s1 = s1 + x[n] - y
        s2 = s2 + s1 - y
        y = np.where(s2 >= 0, 1.0, -1.0)
        bits[n] = y > 0
    return bits


def model(bits, r, gain):
    x = bits.astype(np.int64) * 2 - 1
    cic = np.cumsum(np.cumsum(np.cumsum(x, 0), 0), 0)[r - 1::r]
    cic = np.diff(cic, 3, axis=0, prepend=np.zeros((3, 64), np.int64))
    cic = np.minimum(cic * (32768 // r**3), 32767)
    h = coefficients()
    acc = np.stack([np.convolve(cic[:, c], h)[:len(cic)] for c in range(64)], 1)[1::2]
    return np.clip((acc + (1 << (16 - gain))) >> (17 - gain), -32768, 32767)


@pytest.mark.skipif(not shutil.which("iverilog"), reason="iverilog not installed")
@pytest.mark.parametrize("tb", ["fifo_tb", "pdm_order_tb"])
def test_testbench_passes(tmp_path, tb):
    exe = tmp_path / "tb.vvp"
    subprocess.run(["iverilog", "-g2012", "-s", tb, "-o", str(exe),
                    str(FPGA / "soniccam_top.v"), str(FPGA / "tests" / f"{tb}.sv")], check=True)
    assert "PASS" in subprocess.run(["vvp", str(exe)], check=True, capture_output=True, text=True).stdout


@pytest.mark.skipif(not shutil.which("iverilog"), reason="iverilog not installed")
@pytest.mark.parametrize("mode,r,gain", [(0, 16, 2), (1, 32, 0)])
def test_rtl_matches_model(tmp_path, mode, r, gain):
    bits = stimulus(FRAMES * 2 * r + 64)
    (tmp_path / "bits.hex").write_text("".join(f"{v:016x}\n" for v in np.packbits(bits, 1, "little").view("<u8")[:, 0]))
    exe = tmp_path / "fir.vvp"
    subprocess.run(["iverilog", "-g2012", "-s", "fir_tb", "-o", str(exe), f"-Pfir_tb.MODE={mode}",
                    f"-Pfir_tb.GAIN={gain}", f"-Pfir_tb.FRAMES={FRAMES}", f"-Pfir_tb.PERIODS={len(bits)}",
                    str(FPGA / "soniccam_top.v"), str(FPGA / "tests" / "fir_tb.sv")], check=True)
    out = subprocess.run(["vvp", str(exe)], cwd=tmp_path, check=True, capture_output=True, text=True).stdout
    assert "DONE overrun=0" in out, out
    raw = bytes.fromhex((tmp_path / "frames.hex").read_text().replace("\n", ""))
    frames = np.frombuffer(raw, np.uint8).reshape(FRAMES, 132)
    assert (frames[:, :2] == (0xAA, 0x55)).all()
    pcm = frames[:, 4:].copy().view("<i2")
    # The RTL's decimation phase relative to the first PDM sample depends on reset timing:
    # find the sample offset and frame lag, then require every settled value to be identical.
    match = [(off, d) for off in range(2 * r) for want in [model(bits[off:], r, gain)]
             for d in range(-3, 4) if np.array_equal(pcm[WARMUP:], want[WARMUP + d:FRAMES + d])]
    assert len(match) == 1, match
    assert (np.abs(pcm[WARMUP:]) >= 32767).any() or gain == 0
