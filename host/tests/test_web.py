"""Web integration: listen aim under both camera mappings, degenerate click fit, wizard input checks."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import camera  # noqa: E402
import dsp  # noqa: E402
import soniccam_web as web  # noqa: E402


@pytest.fixture
def engine(tmp_path, monkeypatch):
    for name in ("CALIB_PATH", "MICCAL_PATH", "CAMERA_PATH"):
        monkeypatch.setattr(web, name, tmp_path / name)
    rec = tmp_path / "r.npz"
    dsp.save_recording(rec, np.zeros((dsp.NFFT, 64), np.int16))
    return web.SonicCamEngine("/dev/null", "none", "none", str(rec))


@pytest.mark.parametrize("model", [False, True])
def test_listen_aim_round_trip(engine, model):
    cam = camera.default_camera(engine.frame_w, engine.frame_h)
    engine.cam_model = cam if model else None
    px = engine._project_tan(0.2, -0.1, engine.H_tan_to_px, cam if model else None, engine.z_dist)
    engine.set_listen_aim({"u": px[0] / engine.frame_w, "v": px[1] / engine.frame_h})
    assert np.allclose(engine.listen_aim, (0.2, -0.1), atol=0.01)


def test_clicks_in_one_spot_leave_mapping_alone(engine):
    before = engine.H_tan_to_px.copy()
    engine.calib_points = [{"u": 0.5 + i / 100, "v": 0.5, "tx": 0.2, "ty": -0.1} for i in range(4)]
    assert not engine.fit_and_save()["ok"]
    assert np.array_equal(engine.H_tan_to_px, before)


@pytest.mark.parametrize("body", [
    {"action": "capture", "x": "nan", "y": 0, "z": 1},
    {"action": "capture", "x": 0, "y": 0, "z": 0},
    {"action": "solve"},
    {"action": "push"},
    {"action": "nope"},
])
def test_miccal_rejects(engine, body):
    with pytest.raises(ValueError):
        engine.miccal_action(body)
