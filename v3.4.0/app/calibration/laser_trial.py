"""全图光条提取。用已知棋盘姿态拟合光平面，另记录内角点凸包内的求交支持数。

坐标系与单位
------------
点在相机系（X 右、Y 下、Z 前），长度单位 mm。
输出 plane      = (a,b,c,d0) 表示 a·x+b·y+c·z+d0 = 0
     plane_recon= (n,d)      表示 n·X = d（n 单位向量，重建端直接用）
     d_recon = -d0 / |(a,b,c)|
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys

import cv2
import numpy as np
import laser_settings as ls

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
    ap.add_argument("--out", required=True)
    ap.add_argument("--check-dir", default="")
    ap.add_argument("--max-res-mm", type=float, default=2.0)
    ap.add_argument("--max-res-p95-mm", type=float, default=4.5)
    ap.add_argument("--min-points", type=int, default=200)
    ap.add_argument("--min-images", type=int, default=5)
    ap.add_argument("--max-sv-ratio", type=float, default=0.20)
    ap.add_argument("--min-cos", "--min_cos", dest="min_cos", type=float, default=None)
    ap.add_argument("--depth-min-mm", type=float, default=None)
    ap.add_argument("--depth-max-mm", type=float, default=None)
    ap.add_argument("--relaxed", action="store_true")
    ap.add_argument("--save-candidate", action="store_true")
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
        return None, None, None
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    ok, rvec, tvec = cv2.solvePnP(objp, corners, K, dist)
    if not ok:
        return None, None, None
    return cv2.Rodrigues(rvec)[0], tvec.ravel(), corners


def row_segments(mask_row):
    xs = np.where(mask_row)[0]
    if xs.size == 0:
        return []
    splits = np.where(np.diff(xs) > 1)[0]
    return np.split(xs, splits + 1)


def threshold_stats(gray, thr):
    mask = gray > thr
    cov = float(mask.mean() * 100)
    widths, hit = [], 0
    for y in range(mask.shape[0]):
        segs = row_segments(mask[y])
        if not segs or max(map(len, segs)) < 2:
            continue
        hit += 1
        widths.append(max(len(s) for s in segs))
    if not widths:
        return cov, 0.0, 0, 0
    return cov, float(np.median(widths)), int(max(widths)), hit


def pick_threshold(gray, roi_height):
    """覆盖率 <2%、命中行 >30%、中位线宽 1~20 px、最大线宽 <=30 px。"""
    best = (0., 0., 0, 0)
    for thr in range(120, 241, 10):
        cov, med, mx, hit = threshold_stats(gray, thr)
        if hit > best[3]:
            best = (cov, med, mx, hit)
        if cov < 2.0 and hit > 0.3 * roi_height and 1.0 <= med <= 20.0 and mx <= 30:
            return thr, cov, med, mx, hit
    return (None, *best)


def extract_centers(gray, thr):
    mask = gray > thr
    pts, widths = [], []
    for y in range(mask.shape[0]):
        segs = row_segments(mask[y])
        if not segs:
            continue
        seg = max(segs, key=len)
        if len(seg) < 2:
            continue
        w = gray[y, seg].astype(np.float64)
        pts.append([float((seg * w).sum() / w.sum()), float(y)])
        widths.append(len(seg))
    return np.array(pts, np.float32), widths


def main():
    a = parse_args()
    try:
        a.min_cos, depth_bounds = ls.validate(a.min_cos, a.depth_min_mm, a.depth_max_mm)
    except ValueError as exc:
        raise SystemExit(f"invalid laser settings: {exc}")
    relaxed = ls.is_relaxed(a.min_cos, depth_bounds, a.relaxed)
    depth_text = "%g-%g mm" % depth_bounds if depth_bounds is not None else "unlimited"
    print("laser settings: min_cos=%.6g, camera Z depth=%s%s" %
          (a.min_cos, depth_text, " (relaxed candidate)" if relaxed else ""))
    K, dist = load_cam(a.cam)
    with np.load(a.cam) as camera:
        size = tuple(camera["image_size"])
    pattern = tuple(int(v) for v in a.pattern.lower().split("x"))
    files = sorted(f for f in os.listdir(a.img_dir) if f.lower().endswith((".jpg", ".png")))
    if a.check_dir:
        os.makedirs(a.check_dir, exist_ok=True)

    print("image dir: %s (%d images)" % (a.img_dir, len(files)))
    print("%-34s %4s %5s %6s %6s %6s %7s %6s %8s" %
          ("file", "thr", "pts", "w_med", "w_max", "cov%", "depth", "skip", "board_gap"))

    all_pts, fit_pts, report, seen = [], [], [], {}
    board_flags=[]
    for f in files:
        img = cv2.imdecode(np.fromfile(os.path.join(a.img_dir, f), np.uint8), cv2.IMREAD_COLOR)
        if img is not None and img.shape[1::-1] != size:
            raise SystemExit(f"{f} 尺寸与相机标定不一致")
        if img is None:
            report.append(dict(file=f, status="unreadable"))
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        digest = hashlib.sha256(gray.tobytes()).digest()
        if digest in seen:
            report.append(dict(file=f, status="duplicate", original=seen[digest]))
            continue
        seen[digest] = f
        R, t, corners = board_pose(gray, pattern, a.square, K, dist)
        if R is None:
            report.append(dict(file=f, status="corner_failed"))
            continue

        n = R[:, 2]
        d = float(n @ t)
        # Corners and laser pixels are both in the original, distorted image.
        board_hull = cv2.convexHull(np.rint(corners).astype(np.int32))
        board_mask = np.zeros_like(gray)
        cv2.fillConvexPoly(board_mask, board_hull, 255)
        board_gray = gray
        roi_height = len(gray)
        thr, cov, med_w, max_w, hit = pick_threshold(board_gray, roi_height)
        if thr is None:
            report.append(dict(file=f, status="no_clean_threshold",
                               cov=cov, w_med=med_w, w_max=max_w, rows=hit))
            continue

        uv, widths = extract_centers(board_gray, thr)
        if len(uv) < 20:
            report.append(dict(file=f, status="too_few_points", thr=thr, n=len(uv)))
            continue

        uv_u = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist, None, K).reshape(-1, 2)
        rays = np.column_stack([uv_u, np.ones(len(uv_u))]) @ np.linalg.inv(K).T
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        denom = rays @ n
        good = np.abs(denom) > 1e-3
        skipped = int((~good).sum())
        s = d / denom[good]
        front = s > 0
        X = rays[good][front] * s[front, None]
        if len(X) < 20:
            report.append(dict(file=f, status="too_few_intersections", thr=thr))
            continue

        gap = float(np.abs(X @ n - d).max())
        depth = float(np.median(s[front]))
        xi,yi=np.rint(uv[good][front]).astype(int).T
        inside = board_mask[yi,xi]>0
        board_flags.append(inside)
        eff = ls.effective_mask(X, n, d, a.min_cos, depth_bounds)
        if ls.is_relaxed(a.min_cos, depth_bounds) or a.min_cos != ls.DEFAULT_MIN_COS:
            chosen = X[eff]
        else:
            chosen = X
        if len(chosen):
            fit_pts.append(chosen)
        all_pts.append(X)
        report.append(dict(file=f, status="ok", thr=thr, n=int(len(X)),
                           w_med=float(np.median(widths)), w_max=int(max(widths)),
                           cov=cov, rows=hit, depth=depth, skipped=skipped, gap=gap,
                           effective_points=int(eff.sum())))
        print("%-34s %4d %5d %6.0f %6d %6.1f %7.1f %6d %8.4f"
              % (f, thr, len(X), np.median(widths), max(widths), cov, depth, skipped, gap))

        if a.check_dir:
            undist = cv2.undistort(img, K, dist, None, K)
            vis = undist.copy()
            # 角点也必须去畸变，否则和激光点不在同一坐标系
            boundary, _ = cv2.findContours(board_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            outline = cv2.undistortPoints(boundary[0].astype(np.float32), K, dist, None, K)
            cv2.polylines(vis, [np.rint(outline).astype(np.int32)], True, (0, 200, 255), 1)
            corners_u = cv2.undistortPoints(corners.reshape(-1, 1, 2), K, dist, None, K)
            cv2.drawChessboardCorners(vis, pattern, corners_u.reshape(-1, 1, 2), True)
            for u, v in uv_u:
                cv2.circle(vis, (int(round(u)), int(round(v))), 1, (0, 255, 0), -1)
            ok_img, buf = cv2.imencode(".jpg", vis)
            if ok_img:
                buf.tofile(os.path.join(a.check_dir, os.path.splitext(f)[0] + "_check.jpg"))

    for r in report:
        if r.get("status") != "ok":
            print("%-34s skipped: %s" % (r["file"], r["status"]))

    ok_imgs = [r for r in report if r.get("status") == "ok"]
    print("\nusable images: %d / %d" % (len(ok_imgs), len(files)))
    if not all_pts:
        with open(a.out + ".report.json", "w", encoding="utf-8") as fh:
            json.dump(dict(valid=False, reasons=["no valid points"],
                           summary=dict(standard_points=0, standard_images=0,
                                        effective_points=0, effective_images=0,
                                        min_cos=float(a.min_cos),
                                        depth_limited=bool(depth_bounds is not None),
                                        **({"depth_min_mm": float(depth_bounds[0]),
                                            "depth_max_mm": float(depth_bounds[1])} if depth_bounds else {}),
                                        relaxed=bool(relaxed),
                                        n_points=0, usable_images=0), per_image=report),
                      fh, ensure_ascii=False, indent=2)
        raise SystemExit("no valid points; check images/pattern")

    if not fit_pts:
        reasons = ["no effective intersections under current laser settings"]
        with open(a.out + ".report.json", "w", encoding="utf-8") as fh:
            json.dump(dict(valid=False, reasons=reasons,
                           summary=dict(standard_points=0, standard_images=0,
                                        effective_points=0, effective_images=0,
                                        min_cos=float(a.min_cos),
                                        depth_limited=bool(depth_bounds is not None),
                                        **({"depth_min_mm": float(depth_bounds[0]),
                                            "depth_max_mm": float(depth_bounds[1])} if depth_bounds else {}),
                                        relaxed=bool(relaxed),
                                        n_points=0, usable_images=len(all_pts)),
                           per_image=report), fh, ensure_ascii=False, indent=2)
        raise SystemExit("no effective intersections under current laser settings")

    extracted_pts = np.vstack(all_pts)
    pts = np.vstack(fit_pts)
    centroid = pts.mean(axis=0)
    _, sv, vt = np.linalg.svd(pts - centroid, full_matrices=False)
    n_p = vt[-1] / np.linalg.norm(vt[-1])
    d_p = float(n_p @ centroid)
    resid = np.abs(pts @ n_p - d_p)

    denom_axis = float(n_p @ np.array([0.0, 0.0, 1.0]))
    z_axis = d_p / denom_axis if abs(denom_axis) > 1e-9 else float("nan")

    res_med = float(np.median(resid))
    res_p95 = float(np.percentile(resid, 95))
    res_max = float(resid.max())

    print("\n==== laser plane fit (camera frame, mm) ====")
    print("n = %s, d_recon = %.3f mm (n.X = d)" % (np.round(n_p, 5), d_p))
    print("residual: median %.3f, p95 %.3f, max %.3f mm" % (res_med, res_p95, res_max))
    print("optical-axis intersection z = %.1f mm (%s)"
          % (z_axis, "in front" if z_axis > 0 else "behind camera"))
    print("singular values %s (s3/s1 = %.5f)" % (np.round(sv, 1), sv[-1] / sv[0]))

    sv_ratio = float(sv[-1] / sv[0])
    reasons = []
    if res_med > a.max_res_mm:
        reasons.append("median residual %.2f > %.2f mm" % (res_med, a.max_res_mm))
    if res_p95 > a.max_res_p95_mm:
        reasons.append("p95 residual %.2f > %.2f mm" % (res_p95, a.max_res_p95_mm))
    if not (z_axis > 0):
        reasons.append("plane is behind the camera (z=%.1f mm)" % z_axis)
    if len(pts) < a.min_points:
        reasons.append("only %d points (< %d)" % (len(pts), a.min_points))
    if len(ok_imgs) < a.min_images:
        reasons.append("only %d usable images (< %d)" % (len(ok_imgs), a.min_images))
    if sv_ratio > a.max_sv_ratio:
        reasons.append("planarity sv_ratio %.3f > %.3f" % (sv_ratio, a.max_sv_ratio))
    # Keep standard statistics, and also count effective intersections under current settings.
    standard_points = standard_images = effective_points = effective_images = 0
    board_hits=0
    within_effective=0
    for item, X, inside in zip(ok_imgs, all_pts, board_flags):
        standard = ls.effective_mask(X, n_p, d_p, ls.DEFAULT_MIN_COS, None)
        effective = ls.effective_mask(X, n_p, d_p, a.min_cos, depth_bounds)
        scount, ecount = int(standard.sum()), int(effective.sum())
        item['within_board_standard_points']=int((standard & inside).sum())
        board_hits+=item['within_board_standard_points']
        within_effective+=int((effective & inside).sum())
        standard_points += scount
        standard_images += int(scount >= 20)
        effective_points += ecount
        effective_images += int(ecount >= 20)
        unit = X / np.linalg.norm(X, axis=1, keepdims=True)
        cosine = unit @ n_p
        rr = np.abs(X @ n_p - d_p)
        item.update(plane_p95_mm=float(np.percentile(rr, 95)),
                    standard_points=scount, effective_points=ecount,
                    median_abs_cos=float(np.median(np.abs(cosine))))
    print(f"Standard intersections: {standard_points}/{len(extracted_pts)}, frames with >=20: {standard_images}/{len(ok_imgs)}")
    print(f"Effective intersections (min_cos=%.6g, Z depth=%s): %d/%d, frames with >=20: %d/%d" %
          (a.min_cos, depth_text, effective_points, len(extracted_pts), effective_images, len(ok_imgs)))
    default_settings = (not relaxed and a.min_cos == ls.DEFAULT_MIN_COS and depth_bounds is None)
    if effective_images < a.min_images or effective_points < a.min_points:
        if default_settings:
            reasons.append("insufficient intersections under standard reconstruction settings")
        else:
            reasons.append("insufficient intersections under current laser settings")
    elif not default_settings and (standard_images < a.min_images or standard_points < a.min_points):
        reasons.append("insufficient intersections under standard reconstruction settings")
    if relaxed:
        reasons.append("relaxed laser settings or mode (min_cos=%.6g, Z depth=%s): candidate only" %
                       (a.min_cos, depth_text))
    valid = not reasons
    for r in reasons:
        print("[FAIL] " + r)
    print("valid = %s" % valid)

    payload = dict(standard_points=standard_points, standard_images=standard_images,
                   within_board_standard_points=board_hits,
                   effective_points=effective_points, effective_images=effective_images,
                   within_board_effective_points=within_effective,
                   min_cos=float(a.min_cos), depth_limited=bool(depth_bounds is not None),
                   relaxed=bool(relaxed),
                   res_median_mm=res_med, res_p95_mm=res_p95, res_max_mm=res_max,
                   axis_intersect_mm=float(z_axis), n_points=int(len(extracted_pts)),
                   usable_images=int(len(ok_imgs)), sv_ratio=float(sv[-1] / sv[0]),
                   frame="camera", unit="mm", valid=valid)
    if depth_bounds is not None:
        payload["depth_min_mm"] = float(depth_bounds[0])
        payload["depth_max_mm"] = float(depth_bounds[1])
    if valid or a.save_candidate:
        payload["plane"] = np.array([n_p[0], n_p[1], n_p[2], -d_p])
        payload["plane_recon"] = np.r_[n_p, d_p]
    else:
        print("plane parameters not written (use --save-candidate to keep the rejected candidate)")

    np.savez(a.out, **payload)
    with open(a.out + ".report.json", "w", encoding="utf-8") as fh:
        json.dump(dict(valid=valid, reasons=reasons, summary=dict(
            standard_points=standard_points, standard_images=standard_images, within_board_standard_points=board_hits,
            effective_points=effective_points, effective_images=effective_images,
            within_board_effective_points=within_effective,
            min_cos=float(a.min_cos), depth_limited=bool(depth_bounds is not None),
            **({"depth_min_mm": float(depth_bounds[0]),
                "depth_max_mm": float(depth_bounds[1])} if depth_bounds else {}),
            relaxed=bool(relaxed),
            res_median_mm=res_med, res_p95_mm=res_p95, res_max_mm=res_max,
            axis_intersect_mm=float(z_axis), n_points=int(len(extracted_pts)),
            usable_images=int(len(ok_imgs)), sv_ratio=float(sv[-1] / sv[0])),
            per_image=report), fh, ensure_ascii=False, indent=2)

    print("saved: %s (+ .report.json)" % a.out)


if __name__ == "__main__":
    main()
