"""相机内参标定（无界面版）

只做三件事：检角点、跑 calibrateCamera、把每张的重投影误差列出来。
不弹窗、不依赖固定路径，中文路径也能读。

用法
----
    python camera_calib_fixed.py --img-dir data/camera --pattern 10x7 --square 24

输出
----
    <out>.npz : mtx, dist, rms, per_image_rms, n_images, valid, frame, unit
    末尾打印 valid，不达标时退出码为 1。

坐标系与单位：内参无量纲/像素；棋盘方格尺寸单位 mm（只影响外参尺度，不影响 K）。
"""
from __future__ import annotations

import argparse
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
    ap.add_argument("--pattern", default="10x7", help="内角点 colsxrows")
    ap.add_argument("--square", type=float, default=24.0, help="方格边长 mm")
    ap.add_argument("--min-images", type=int, default=12)
    ap.add_argument("--max-rms", type=float, default=0.5)
    ap.add_argument("--out", default="")
    return ap.parse_args()


def main():
    a = parse_args()
    cols, rows = (int(v) for v in a.pattern.lower().split("x"))
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square

    files = sorted(f for f in os.listdir(a.img_dir) if f.lower().endswith((".jpg", ".png")))
    print("image dir: %s (%d files)" % (a.img_dir, len(files)))

    obj_points, img_points, used, failed = [], [], [], []
    shape = None
    for f in files:
        img = cv2.imdecode(np.fromfile(os.path.join(a.img_dir, f), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            failed.append((f, "unreadable"))
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if shape and shape != gray.shape[::-1]:
            raise SystemExit("相机标定照片尺寸不一致")
        shape = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(
            gray, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            failed.append((f, "corner not found"))
            continue
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        obj_points.append(objp)
        img_points.append(corners)
        used.append(f)

    print("detected %d, failed %d" % (len(used), len(failed)))
    for f, why in failed:
        print("  FAIL %s (%s)" % (f, why))
    if len(used) < 3:
        raise SystemExit("fewer than 3 usable images")

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, shape, None, None)

    per_image = []
    for i in range(len(obj_points)):
        proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], K, dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_points[i].reshape(-1, 2)) ** 2, axis=1))))
        per_image.append(err)

    order = np.argsort(per_image)[::-1]
    print("\n%-30s %8s" % ("worst images", "rms_px"))
    for i in order[:5]:
        print("  %-28s %8.3f" % (used[i], per_image[i]))

    print("\n==== camera intrinsics ====")
    print("image size : %d x %d" % shape)
    print("fx=%.3f  fy=%.3f  cx=%.3f  cy=%.3f" % (K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
    print("dist       : %s" % np.round(dist.ravel(), 5))
    print("overall RMS: %.3f px (threshold %.2f)" % (rms, a.max_rms))
    print("per-image  : median %.3f, max %.3f px"
          % (float(np.median(per_image)), float(np.max(per_image))))

    valid = bool(rms <= a.max_rms and len(used) >= a.min_images)
    if rms > a.max_rms:
        print("[FAIL] rms %.3f > %.3f px" % (rms, a.max_rms))
    if len(used) < a.min_images:
        print("[FAIL] images %d < %d" % (len(used), a.min_images))
    print("valid = %s" % valid)

    out = a.out or os.path.join(a.img_dir, "cam_calib_result.npz")
    np.savez(out, mtx=K, dist=dist, rms=float(rms),
             per_image_rms=np.array(per_image), image_names=np.array(used),
             image_size=np.array(shape), n_images=len(used),
             square_mm=a.square, pattern=np.array([cols, rows]),
             frame="camera", unit="mm", valid=valid)
    print("saved: %s" % out)
    print("note: 后续脚本要读取其中的 mtx / dist；valid=False 时不要用于标定其他参数。")
    sys.exit(0 if valid else 1)


if __name__ == "__main__":
    main()
