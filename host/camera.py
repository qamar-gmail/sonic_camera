"""Camera model and camera-to-array pose for the acoustic overlay (plan 2.7).

Directions are the beamformer's tangent-plane (tx, ty) = (x/z, y/z) on the focus plane at z metres.
Pixels are those of the frame as displayed (calibrate on frames after any cam_rotate).

  python3 camera.py intrinsics board*.jpg --cols 9 --rows 6 --square 0.025 -o cam.json
  python3 camera.py pose ~/.soniccam_calib.json --camera cam.json --offset 0 0.06 0 -o cam.json
"""
import argparse
import json

import cv2
import numpy as np
from scipy.optimize import least_squares

FOV_X_DEG = 76.0


def default_camera(w=1280, h=720, fov_x_deg=FOV_X_DEG):
    """Centred, undistorted pinhole at the array: the same mapping as the web app's default_homography."""
    f = (w / 2) / np.tan(np.radians(fov_x_deg / 2))
    return {"K": np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]]), "dist": np.zeros(5), "size": (w, h),
            "rvec": np.zeros(3), "pos": np.zeros(3), "flip_x": False}


def calibrate(images, cols=9, rows=6, square_m=0.025, camera=None):
    """Intrinsics from chessboard views (paths or arrays); cols x rows are INNER corners."""
    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square_m
    found, size = [], None
    for im in images:
        g = cv2.imread(str(im), cv2.IMREAD_GRAYSCALE) if not isinstance(im, np.ndarray) else im
        if g is None:
            raise ValueError(f"cannot read image {im}")
        if g.ndim == 3:
            g = cv2.cvtColor(g, cv2.COLOR_BGR2GRAY)
        if size and size != g.shape[::-1]:
            raise ValueError("all chessboard images must have the same size")
        size = g.shape[::-1]
        ok, c = cv2.findChessboardCornersSB(g, (cols, rows))
        if ok:
            found.append(c)
    if len(found) < 5:
        raise ValueError(f"chessboard found in only {len(found)} images; need at least 5 varied views")
    rms, K, dist, _, _ = cv2.calibrateCamera([obj] * len(found), found, size, None, None)
    cam = camera or default_camera(*size)
    return {**cam, "K": K, "dist": dist.ravel()[:5], "size": size, "rms_px": float(rms), "views": len(found)}


def _to_cam(cam, pts):
    """Array-frame points (x right, y up, z forward) -> OpenCV camera frame."""
    p = pts * [-1.0 if cam["flip_x"] else 1.0, -1.0, 1.0]
    return (p - cam["pos"]) @ cv2.Rodrigues(np.asarray(cam["rvec"], float))[0].T


def _max_radius(cam):
    """Normalised radius slightly beyond the frame corners; the distortion polynomial folds back further out."""
    w, h = cam["size"]
    corners = np.array([[[0, 0]], [[w, 0]], [[0, h]], [[w, h]]], np.float64)
    return 1.15 * np.linalg.norm(cv2.undistortPoints(corners, cam["K"], cam["dist"]), axis=2).max()


def project(cam, tx, ty, z):
    """Pixels (..., 2) for directions (tx, ty) focused at z metres; NaN where the camera cannot see."""
    tx, ty, z = np.broadcast_arrays(np.asarray(tx, float), np.asarray(ty, float), np.asarray(z, float))
    pc = _to_cam(cam, np.stack([tx * z, ty * z, z], -1).reshape(-1, 3))
    px = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), cam["K"], cam["dist"])[0].reshape(-1, 2)
    with np.errstate(all="ignore"):
        seen = (pc[:, 2] > 0) & (np.hypot(pc[:, 0], pc[:, 1]) / pc[:, 2] <= _max_radius(cam))
    px[~seen] = np.nan
    return px.reshape(tx.shape + (2,))


def grid_maps(cam, z, tx_max, ty_max, nx, ny):
    """cv2.remap maps (frame-sized) that draw a (ny, nx) heat grid (row 0 = +ty_max) onto the frame.

    Recompute only when the camera, z or frame size changes.
    """
    w, h = cam["size"]
    pix = np.stack(np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64)), -1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pix, cam["K"], cam["dist"]).reshape(-1, 2)
    R = cv2.Rodrigues(np.asarray(cam["rvec"], float))[0]
    flip = np.array([-1.0 if cam["flip_x"] else 1.0, -1.0, 1.0])
    d = (np.column_stack([n, np.ones(len(n))]) @ R) * flip  # pixel rays in the array frame
    origin = np.asarray(cam["pos"], float) * flip
    with np.errstate(all="ignore"):
        s = (z - origin[2]) / d[:, 2]
        tx, ty = (origin[0] + s * d[:, 0]) / z, (origin[1] + s * d[:, 1]) / z
    gx = (tx + tx_max) / (2 * tx_max) * (nx - 1)
    gy = (ty_max - ty) / (2 * ty_max) * (ny - 1)
    bad = ~(s > 0) | (np.hypot(n[:, 0], n[:, 1]) > _max_radius(cam))
    gx[bad] = gy[bad] = -10  # outside the grid: remap fills the border value
    return gx.reshape(h, w).astype(np.float32), gy.reshape(h, w).astype(np.float32)


def solve_pose(cam, points, offset=(0.0, 0.0, 0.0), z=1.2, pos_sigma=0.03, px_sigma=5.0):
    """Camera rotation and position from >= 3 correspondences.

    points: dicts with u, v (0..1 of the frame), tx, ty and optionally z (metres).
    offset: measured camera position relative to the array centre (x right, y up, z forward), metres;
    used as a prior with pos_sigma, so a few points suffice. Also detects a mirrored x axis.
    """
    if len(points) < 3:
        raise ValueError(f"need at least 3 points (have {len(points)})")
    w, h = cam["size"]
    px = np.array([[p["u"] * w, p["v"] * h] for p in points], float)
    tx, ty, zz = (np.array([p.get(k, z) for p in points], float) for k in ("tx", "ty", "z"))
    obj = np.stack([tx * zz, ty * zz, zz], 1)
    best = None
    for flip_x in (False, True):
        prior = np.array(offset, float) * [-1.0 if flip_x else 1.0, -1.0, 1.0]
        for roll in (0, np.pi / 2, np.pi, -np.pi / 2):
            def res(q):
                c = {**cam, "rvec": q[:3], "pos": q[3:], "flip_x": flip_x}
                got = cv2.projectPoints(_to_cam(c, obj), np.zeros(3), np.zeros(3), c["K"], c["dist"])[0].reshape(-1, 2)
                return np.concatenate([(got - px).ravel() / px_sigma, (q[3:] - prior) / pos_sigma])

            fit = least_squares(res, np.r_[0, 0, roll, prior], loss="soft_l1", f_scale=3.0)
            if best is None or fit.cost < best[0].cost:
                best = fit, flip_x
    fit, flip_x = best
    out = {**cam, "rvec": fit.x[:3], "pos": fit.x[3:], "flip_x": flip_x}
    err = np.linalg.norm(project(out, tx, ty, zz) - px, axis=1)
    out["pose_rms_px"] = float(np.sqrt(np.mean(err**2))) if np.isfinite(err).all() else float("inf")
    return out


def save(path, cam):
    with open(path, "w") as f:
        json.dump({k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in cam.items()}, f, indent=2)


def load(path, size=None):
    """Load a camera file; size=(w, h) rescales the intrinsics to the live frame."""
    with open(path) as f:
        d = json.load(f)
    cam = {**d, "flip_x": bool(d["flip_x"]), "size": tuple(int(v) for v in d["size"])}
    for key, shape in (("K", (3, 3)), ("dist", (5,)), ("rvec", (3,)), ("pos", (3,))):
        cam[key] = np.array(d[key], float)
        if cam[key].shape != shape or not np.isfinite(cam[key]).all():
            raise ValueError(f"{path}: bad {key}")
    if size and tuple(size) != cam["size"]:
        sx, sy = size[0] / cam["size"][0], size[1] / cam["size"][1]
        if abs(sx / sy - 1) > 0.01:
            raise ValueError(f"{path}: calibrated at {cam['size']}, frame is {tuple(size)} (different aspect ratio)")
        cam["K"] = np.diag([sx, sy, 1.0]) @ cam["K"]
        cam["size"] = tuple(size)
    return cam


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("intrinsics")
    a.add_argument("images", nargs="+")
    a.add_argument("--cols", type=int, default=9)
    a.add_argument("--rows", type=int, default=6)
    a.add_argument("--square", type=float, default=0.025, help="square size, m")
    a.add_argument("-o", "--out", required=True)
    b = sub.add_parser("pose")
    b.add_argument("points", help="web calibration file, or a JSON list of {u, v, tx, ty[, z]}")
    b.add_argument("--camera", help="file from 'intrinsics' (default: 76 deg pinhole)")
    b.add_argument("--offset", type=float, nargs=3, default=(0, 0, 0), metavar=("X", "Y", "Z"))
    b.add_argument("--z", type=float, default=1.2, help="distance for points without z, m")
    b.add_argument("-o", "--out", required=True)
    args = ap.parse_args()
    if args.cmd == "intrinsics":
        cam = calibrate(args.images, args.cols, args.rows, args.square)
        print(f"views={cam['views']} rms={cam['rms_px']:.2f} px")
    else:
        with open(args.points) as f:
            d = json.load(f)
        pts = d if isinstance(d, list) else d["points"]
        size = (d["frame_w"], d["frame_h"]) if isinstance(d, dict) and "frame_w" in d else (1280, 720)
        cam = load(args.camera, size) if args.camera else default_camera(*size)
        cam = solve_pose(cam, pts, args.offset, args.z)
        print(f"rms={cam['pose_rms_px']:.1f} px, camera at {np.round(cam['pos'], 3)} m, mirrored={cam['flip_x']}")
    save(args.out, cam)


if __name__ == "__main__":
    main()
