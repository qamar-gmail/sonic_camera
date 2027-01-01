import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import dsp  # noqa: E402
import extras  # noqa: E402

C = dsp.load_mic_coords()


def test_channel_health():
    pcm = dsp.synth(C, (0, 0, 1.0))
    pcm[:, 4] = 0
    pcm[:, 9] = 32767
    pcm[::2, 9] = -32768
    dead, clip = extras.channel_health(pcm)
    assert dead == [5] and clip == [10]
    assert "[5]" in " ".join(extras.hints(dead, [], 0, 0, 20.0, True, 0.0, ""))


def test_auto_band_finds_tone():
    pcm = dsp.synth(C, (0.2, 0, 1.0), band=(39000.0, 41000.0), noise=200.0)
    lo, hi = extras.auto_band(pcm)
    assert 37000 < lo <= 40000 <= hi < 43000


def test_listen_shifts_ultrasound_and_stays_continuous():
    t = np.arange(3072 * 6) / dsp.FS
    point = np.array([0.0, 0.0, 1.0])
    d = np.linalg.norm(C - point, axis=1)
    pcm = (3000 * np.sin(2 * math.pi * 40000 * (t[:, None] - d / 343.0))).astype(np.int16)
    li = extras.Listen()
    y = np.concatenate([np.frombuffer(li.block(pcm[i : i + 3072], C, point, 343.0, 38000.0, 42000.0), "<i2") for i in range(0, len(pcm), 3072)])
    assert len(y) == len(pcm) // 2
    y = y[3072:].astype(float)
    peak = np.argmax(np.abs(np.fft.rfft(y * np.hanning(len(y))))) * 48000 / len(y)
    assert abs(peak - 2500) < 20  # 40 kHz - (38 kHz - 500)
    assert np.abs(np.diff(y)).max() < 1.2 * 2 * math.pi * 2500 / 48000 * np.abs(y).max()  # no clicks at block edges


def test_grade_distance_and_gain():
    near, g = extras.leak_grade(85.0, 1.0, 2, 80.0)
    far, _ = extras.leak_grade(85.0 - 6.02, 2.0, 2, 80.0)
    assert g == "medium" and abs(near - far) < 0.01
    assert extras.leak_grade(85.0, 1.0, 4, 80.0)[1] == "small"
    assert extras.leak_grade(95.0, 1.0, 2, 80.0)[1] == "large"


def test_report_escapes_user_text():
    e = [{"label": "<script>x</script>", "note": "=HYPERLINK(1)", "ang_x": -3.0, "jpg": "", "spectrum": [50.0]}]
    assert "<script>" not in extras.report_html(e)
    csv = extras.report_csv(e)
    assert "'=HYPERLINK" in csv and ",-3.0," in csv
