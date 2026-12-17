"""转轴标定（修正版 v3）

相对 v2 的改动
--------------
1. 轴方向符号归一：SVD 的 axis_dir 正负任意，先按“净转角为正”翻转轴与角度，
   再做步长校验，避免方向为负时把正常数据误判成失败。
2. --angles-file 真正参与判定：按成功图像的索引对齐预期角度，
   偏差并入 angle_ok；部分图失败时不再出现长度错位。
3. 径向与离面残差都加 p95 门槛，避免少数严重偏离被中位数掩盖。
4. 覆盖度仍只作质量提示（--require-span 才作为硬条件）。

坐标系与单位
------------
相机系（X 右、Y 下、Z 前，OpenCV 约定）；长度单位 mm；axis_dir 为单位向量。
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import cv2
import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--img-dir", required=True)
    ap.add_argument("--cam", required=True)
    ap.add_argument("--pattern", default="4x6")
    ap.add_argument("--square", type=float, default=15.0)
    ap.add_argument("--step-deg", type=float, default=10.0)
    ap.add_argument("--step-tol-deg", type=float, default=2.0)
    ap.add_argument("--angles-file", default="")
    ap.add_argument("--angles-tol-deg", type=float, default=3.0)
    ap.add_argument("--expected-count", type=int, default=0)
    ap.add_argument("--min-span-deg", type=float, default=0.0)
    ap.add_argument("--require-span", action="store_true")
    ap.add_argument("--max-radial-mm", type=float, default=1.0)
    ap.add_argument("--max-radial-p95-mm", type=float, default=2.0)
    ap.add_argument("--max-plane-mm", type=float, default=1.0)
    ap.add_argument("--max-plane-p95-mm", type=float, default=2.0)
    ap.add_argument("--save-candidate", action="store_true")
    ap.add_argument("--out", required=True)
    return ap.parse_args()


def load_cam(path):
    d = np.load(path)
    return d["mtx"], d["dist"]


def board_pose(gray, pattern, square, K, dist):
    cols, rows = pattern
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    ok, corners = cv2.findChessboardCorners(
        gray, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    ok, rvec, tvec = cv2.solvePnP(objp, corners, K, dist)
    if not ok:
        return None
    return tvec.ravel()


def fit_axis(points):
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    n = vt[-1] / np.linalg.norm(vt[-1])

    seed = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(n, seed)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)

    x = (points - centroid) @ e1
    y = (points - centroid) @ e2
    A = np.column_stack([2 * x, 2 * y, np.ones(len(x))])
    b = x ** 2 + y ** 2
    (cx, cy, k), *_ = np.linalg.lstsq(A, b, rcond=None)
    r = float(np.sqrt(k + cx ** 2 + cy ** 2))

    center = centroid + cx * e1 + cy * e2
    radial = np.hypot(x - cx, y - cy) - r
    height = (points - centroid) @ n

    ang = np.degrees(np.arctan2(y - cy, x - cx))
    ang_sorted = np.sort(ang % 360.0)
    gaps = np.diff(np.r_[ang_sorted, ang_sorted[0] + 360.0])
    span = 360.0 - float(gaps.max())

    order = np.degrees(np.unwrap(np.radians(ang)))
    order = order - order[0]

    # SVD 的轴正负任意：统一成“净转角为正”，并同步翻转轴方向
    flipped = False
    if len(order) >= 2 and order[-1] < 0:
        order = -order
        n = -n
        flipped = True

    return dict(axis_dir=n, axis_center=center, radius=r, radial=radial, height=height,
                span=span, angles_ordered=order, centroid=centroid, flipped=flipped)


def main():
    a = parse_args()
    K, dist = load_cam(a.cam)
    with np.load(a.cam) as camera:
        size = tuple(camera["image_size"])
    pattern = tuple(int(v) for v in a.pattern.lower().split("x"))

    files = sorted(f for f in os.listdir(a.img_dir) if f.lower().endswith((".jpg", ".png")))
    print("image dir : %s" % a.img_dir)
    print("found     : %d images, expected step %.1f deg" % (len(files), a.step_deg))
    expected_count = int(a.expected_count or 0)
    count_ok = not expected_count or len(files) == expected_count
    if not count_ok:
        print("[FAIL] image count %d != expected %d" % (len(files), expected_count))

    expected_angles = None
    if a.angles_file:
        with open(a.angles_file, "r", encoding="utf-8-sig") as fh:
            expected_angles = [float(v) for v in json.load(fh)]
        if len(expected_angles) != len(files):
            raise SystemExit("angles file has %d entries but %d image files"
                             % (len(expected_angles), len(files)))

    pts, used, used_idx, failed = [], [], [], []
    for i, f in enumerate(files):
        img = cv2.imdecode(np.fromfile(os.path.join(a.img_dir, f), np.uint8), cv2.IMREAD_COLOR)
        if img is not None and img.shape[1::-1] != size:
            raise SystemExit(f"{f} 尺寸与相机标定不一致")
        if img is None:
            failed.append((f, "unreadable"))
            continue
        t = board_pose(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), pattern, a.square, K, dist)
        if t is None:
            failed.append((f, "corner/pose failed"))
            continue
        pts.append(t)
        used.append(f)
        used_idx.append(i)

    print("used %d, failed %d" % (len(used), len(failed)))
    for f, why in failed:
        print("  FAIL %s (%s)" % (f, why))
    if len(pts) < 3:
        raise SystemExit("fewer than 3 valid poses")

    pts = np.asarray(pts)
    res = fit_axis(pts)
    ang = res["angles_ordered"]
    if res["flipped"]:
        print("note: SVD axis sign flipped so that net rotation is positive")

    print("\n%-20s %10s %10s" % ("image", "angle_deg", "step_deg"))
    for i, f in enumerate(used):
        step = "%.1f" % (ang[i] - ang[i - 1]) if i else "-"
        print("  %-18s %10.1f %10s" % (f, ang[i], step))

    steps = np.diff(ang)
    step_dev = np.abs(np.abs(steps) - a.step_deg) if len(steps) else np.array([99.0])
    step_ok = bool(step_dev.max() <= a.step_tol_deg)
    print("\nstep: median %.1f, range %.1f..%.1f, expected %.1f, max deviation %.1f (tol %.1f)"
          % (np.median(steps) if len(steps) else 0.0,
             steps.min() if len(steps) else 0.0,
             steps.max() if len(steps) else 0.0,
             a.step_deg, step_dev.max(), a.step_tol_deg))

    # 没有角度文件时，额外要求单调转动：任何一步反向都判失败
    mono_ok = True
    if expected_angles is None:
        mono_ok = bool(len(steps) > 0 and np.all(steps > 0))
        if not mono_ok:
            print("[FAIL] non-monotonic rotation: min step %.1f deg (all steps must be > 0)"
                  % (steps.min() if len(steps) else float("nan")))
        else:
            print("monotonic rotation: min step %.1f deg" % steps.min())

    angles_ok = True
    if expected_angles is not None:
        exp = np.array([expected_angles[i] for i in used_idx], dtype=float)
        exp = exp - exp[0]
        dev = np.abs(exp - ang)
        angles_ok = bool(dev.max() <= a.angles_tol_deg)
        print("angles file: max deviation %.1f deg (tol %.1f) -> %s"
              % (dev.max(), a.angles_tol_deg, "ok" if angles_ok else "FAIL"))
    used_ok = len(used) == len(files)
    angles_count_ok = expected_angles is None or len(expected_angles) == len(files)
    if expected_count:
        used_ok = used_ok and len(used) == expected_count
        angles_count_ok = angles_count_ok and (expected_angles is None or len(expected_angles) == expected_count)
    if len(used) != len(files):
        print("[FAIL] valid poses %d != image files %d" % (len(used), len(files)))
    if not angles_count_ok:
        print("[FAIL] angles entries %d != expected %d"
              % (len(expected_angles), expected_count or len(files)))

    rad_med = float(np.median(np.abs(res["radial"])))
    rad_p95 = float(np.percentile(np.abs(res["radial"]), 95))
    rad_max = float(np.abs(res["radial"]).max())
    h_med = float(np.median(np.abs(res["height"])))
    h_p95 = float(np.percentile(np.abs(res["height"]), 95))
    h_max = float(np.abs(res["height"]).max())
    span = res["span"]

    print("\n==== axis calibration (camera frame, mm) ====")
    print("axis_dir    = %s (unit vector)" % np.round(res["axis_dir"], 4))
    print("axis_center = %s (mm)" % np.round(res["axis_center"], 2))
    print("radius      = %.2f mm" % res["radius"])
    print("radial res  = median %.2f, p95 %.2f, max %.2f, rms %.2f mm"
          % (rad_med, rad_p95, rad_max, float(np.sqrt((res["radial"] ** 2).mean()))))
    print("out-of-plane= median %.2f, p95 %.2f, max %.2f mm" % (h_med, h_p95, h_max))
    print("angle span  = %.1f deg" % span)
    print("centroid to fitted center = %.2f mm"
          % np.linalg.norm(res["axis_center"] - res["centroid"]))

    radial_ok = (rad_med <= a.max_radial_mm) and (rad_p95 <= a.max_radial_p95_mm)
    plane_ok = (h_med <= a.max_plane_mm) and (h_p95 <= a.max_plane_p95_mm)
    span_ok = True if not a.require_span else (span >= a.min_span_deg)

    if not step_ok:
        print("[FAIL] step deviation %.1f deg > %.1f" % (step_dev.max(), a.step_tol_deg))
    if not angles_ok:
        print("[FAIL] angles file deviation > %.1f deg" % a.angles_tol_deg)
    if not radial_ok:
        print("[FAIL] radial: median %.2f (max %.2f) / p95 %.2f (max %.2f) mm"
              % (rad_med, a.max_radial_mm, rad_p95, a.max_radial_p95_mm))
    if not plane_ok:
        print("[FAIL] out-of-plane: median %.2f (max %.2f) / p95 %.2f (max %.2f) mm"
              % (h_med, a.max_plane_mm, h_p95, a.max_plane_p95_mm))
    if a.require_span and not span_ok:
        print("[FAIL] span %.1f deg < required %.1f deg" % (span, a.min_span_deg))
    elif span < 270.0:
        print("[WARN] span %.1f deg < 270: quality note, not a geometric impossibility" % span)

    if not mono_ok:
        print("[FAIL] rotation is not monotonic")
    valid = bool(step_ok and angles_ok and mono_ok and radial_ok and plane_ok and span_ok
                 and count_ok and used_ok and angles_count_ok)
    print("\nvalid = %s" % valid)

    payload = dict(radius_mm=res["radius"], radial_res_mm=res["radial"],
                   height_res_mm=res["height"], span_deg=span, angles_deg=ang,
                   radial_median_mm=rad_med, radial_p95_mm=rad_p95, radial_max_mm=rad_max,
                   height_median_mm=h_med, height_p95_mm=h_p95, height_max_mm=h_max,
                   step_max_dev_deg=float(step_dev.max()), monotonic_ok=bool(mono_ok),
                   axis_sign_flipped=bool(res["flipped"]),
                   expected_count=expected_count, actual_count=len(files),
                   valid_count=len(used), angle_count=len(expected_angles) if expected_angles is not None else 0,
                   count_ok=bool(count_ok),
                   frame="camera", unit="mm", valid=valid)
    if valid or a.save_candidate:
        payload.update(axis_dir=res["axis_dir"], axis_center=res["axis_center"])
    else:
        print("parameters omitted from npz (use --save-candidate to keep the rejected candidate)")

    np.savez(a.out, **payload)
    print("saved: %s (frame=camera, unit=mm, valid=%s)" % (a.out, valid))


if __name__ == "__main__":
    main()
