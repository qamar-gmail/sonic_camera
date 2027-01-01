import cv2
import numpy as np
import pytest

import camera

W, H = 1280, 720
TRUE = {"K": np.array([[800.0, 0, 655], [0, 805, 348], [0, 0, 1]]), "dist": np.array([-0.30, 0.09, 0.001, -0.001, 0]),
        "size": (W, H), "rvec": np.radians([2.0, -3.0, 1.5]), "pos": np.array([0.01, -0.06, 0.0]), "flip_x": False}


def chessboard_view(rvec, tvec, cols=9, rows=6, sq=0.03):
    """Render the board through TRUE's lens by ray-plane intersection (2x supersampled)."""
    u, v = np.meshgrid((np.arange(2 * W) - 0.5) / 2, (np.arange(2 * H) - 0.5) / 2)
    n = cv2.undistortPoints(np.stack([u, v], -1).reshape(-1, 1, 2), TRUE["K"], TRUE["dist"]).reshape(-1, 2)
    R = cv2.Rodrigues(np.array(rvec, float))[0]
    ray = np.column_stack([n, np.ones(len(n))]) @ R
    o = -np.array(tvec) @ R
    s = -o[2] / ray[:, 2]
    x, y = (o[0] + s * ray[:, 0]) / sq + 1, (o[1] + s * ray[:, 1]) / sq + 1
    black = (x >= 0) & (x < cols + 1) & (y >= 0) & (y < rows + 1) & ((np.floor(x) + np.floor(y)) % 2 == 0)
    img = np.where(black, 20, 235).astype(np.uint8).reshape(2 * H, 2 * W)
    return cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)


def overlay_error_deg(est):
    """Angle between where est and TRUE put each direction, over the frame."""
    tx, ty = np.meshgrid(np.linspace(-0.7, 0.7, 29), np.linspace(-0.4, 0.4, 17))
    out = []
    for z in (0.7, 1.2, 3.0):
        a, b = camera.project(TRUE, tx, ty, z), camera.project(est, tx, ty, z)
        inside = np.isfinite(a).all(-1) & (a[..., 0] >= 0) & (a[..., 0] < W) & (a[..., 1] >= 0) & (a[..., 1] < H)
        assert inside.sum() > 200 and np.isfinite(b[inside]).all()
        ray = lambda p: cv2.undistortPoints(p[inside].reshape(-1, 1, 2), TRUE["K"], TRUE["dist"]).reshape(-1, 2)
        unit = lambda n: (h := np.column_stack([n, np.ones(len(n))])) / np.linalg.norm(h, axis=1)[:, None]
        out.append(np.degrees(np.arccos(np.clip((unit(ray(a)) * unit(ray(b))).sum(1), -1, 1))).max())
    return max(out)


def clicks(n, z=1.2, noise=4.0, truth=TRUE):
    rng = np.random.default_rng(1)
    tx, ty = rng.uniform(-0.5, 0.5, n), rng.uniform(-0.3, 0.3, n)
    px = camera.project(truth, tx, ty, z) + rng.normal(0, noise, (n, 2))
    return [{"u": p[0] / W, "v": p[1] / H, "tx": a, "ty": b, "z": z} for p, a, b in zip(px, tx, ty)]


def test_chessboard_then_pose_gives_under_2_degrees(tmp_path):
    views = [chessboard_view(np.radians(r), t) for r, t in [
        ((0, 0, 0), (-0.12, -0.08, 0.45)), ((25, 0, 0), (-0.25, -0.1, 0.5)), ((-25, 5, 3), (0.0, -0.15, 0.5)),
        ((0, 30, 0), (-0.3, 0.0, 0.55)), ((0, -30, -4), (0.05, -0.02, 0.55)), ((15, 15, 8), (-0.1, -0.1, 0.4)),
        ((-15, -20, -8), (-0.2, 0.0, 0.5)), ((10, -10, 0), (0.05, -0.18, 0.55))]]
    cam = camera.calibrate(views, square_m=0.03)
    assert cam["rms_px"] < 0.5
    cam = camera.solve_pose(cam, clicks(8), offset=(0, 0.06, 0))  # TRUE is 6 cm above the array
    camera.save(tmp_path / "c.json", cam)
    cam = camera.load(tmp_path / "c.json")
    assert cam["pose_rms_px"] < 10 and overlay_error_deg(cam) < 2.0


def test_three_points_and_mirrored_axis():
    assert overlay_error_deg(camera.solve_pose({**TRUE, "rvec": np.zeros(3), "pos": np.zeros(3)},
                                               clicks(3), offset=(0.01, 0.06, 0))) < 2.0
    mirrored = {**TRUE, "flip_x": True}
    got = camera.solve_pose(camera.default_camera(), clicks(10, truth=mirrored, noise=2.0))
    assert got["flip_x"] and got["pose_rms_px"] < 25  # lens distortion left unmodelled here


def test_grid_maps_invert_projection():
    mx, my = camera.grid_maps(TRUE, 1.2, 0.8, 0.5, 56, 42)
    for tx, ty in [(0.0, 0.0), (0.4, 0.2), (-0.5, -0.3)]:
        u, v = np.round(camera.project(TRUE, tx, ty, 1.2)).astype(int)
        assert abs(mx[v, u] - (tx + 0.8) / 1.6 * 55) < 0.1 and abs(my[v, u] - (0.5 - ty) / 1.0 * 41) < 0.1


def test_rejects_bad_input(tmp_path):
    with pytest.raises(ValueError):
        camera.solve_pose(TRUE, clicks(2))
    with pytest.raises(ValueError):
        camera.calibrate([np.zeros((H, W), np.uint8)] * 6)
    camera.save(tmp_path / "c.json", TRUE)
    assert camera.load(tmp_path / "c.json", (640, 360))["K"][0, 0] == 400
    with pytest.raises(ValueError):
        camera.load(tmp_path / "c.json", (640, 480))
