"""激光扫描批处理：图像 -> 点云 PLY（带颜色）。

用法
----
    python pipeline_laser.py params.json D:/scan/x_axis out/x_axis.ply

单位：全程毫米（与标定数据一致）。参数文件里的长度都按毫米写。

坐标系
------
1. 三角化在相机系里做（光平面 n、d 也是相机系）。
2. 若参数里有 turntable.axis_dir / axis_point，就用它们构造转台系：
   原点在轴上，z 轴沿轴；点云变换到转台系后再绕 z 转 -angle，得到物体系。
3. 若没有 turntable 段，点云留在相机系（等价于把相机系当世界系）。
"""
from __future__ import annotations

import argparse, json
import os
import sys

import numpy as np

from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "calibration"))
import laser_settings as ls

from dataio import (camera_matrix, center, distortion, imread, list_images, load_params,
                    rotation, table_pose, undistort_points, world_from_camera, write_ply,
                    inside_image)
from extract_laser import channel_diff, detect_centers, intensity, variance_mask
from fuse import rotate_z, statistical_outlier_mask, voxel_downsample_with_colors
from triangulate import filter_volume, laser_points


def scene_pose(params):
    """返回相机在世界系下的 (R, C)。"""
    tt = params.get("turntable")
    if tt and tt.get("axis_dir") is not None and tt.get("axis_point") is not None:
        R, C = table_pose(tt["axis_dir"], tt["axis_point"])
        print("[pose] 使用转台轴构造世界系：axis_dir=%s" % np.round(tt["axis_dir"], 4))
        return R, C
    cam = params["camera"]
    print("[pose] 没有转台轴，点云留在相机系")
    return rotation(cam), center(cam)


def main(params_path, image_dir, out_path, color="red", stride=5, angles_file=None):
    try:
        import cv2  # noqa: F401
    except ImportError:
        raise SystemExit("需要 opencv-python：pip install opencv-python")

    p = load_params(params_path)
    color = p.get("laser_color", color)          # "red" / "green" / "blue" / "mono"
    max_width = float(p.get("laser_max_width", 4.0))

    cam = p["camera"]
    K = camera_matrix(cam)
    dist = distortion(cam)
    R_wc, C_w = scene_pose(p)

    plane = p["laser_plane"]
    n = np.asarray(plane["n"], dtype=float)
    d = float(plane["d"])
    raw_depth = p.get("depth_mm")
    try:
        min_cos, depth_bounds = ls.validate(
            p.get("min_cos"),
            raw_depth[0] if raw_depth is not None else None,
            raw_depth[1] if raw_depth is not None else None,
        )
    except (TypeError, ValueError, IndexError) as exc:
        raise SystemExit(f"激光求交参数无效：{exc}")

    files = list_images(image_dir)
    if not files:
        raise SystemExit(f"{image_dir} 里没有图像")

    angles = p.get("angles_deg")
    if angles_file:
        with open(angles_file, encoding="utf-8-sig") as fh:
            angles = json.load(fh)
    if not isinstance(angles, list) or not angles:
        raise SystemExit("请提供 --angles angles_scan.json 或有效的 angles_deg 数组")
    if not all(type(a) in (int,float) and np.isfinite(float(a)) for a in angles):
        raise SystemExit("扫描角度必须为有限数字，单位为度")
    if len(angles) != len(files):
        raise SystemExit(f"角度数 {len(angles)} 与图像数 {len(files)} 不一致，先对齐再跑")
    angles = [float(a) for a in angles]

    # 背景掩膜：少于两张图时方差恒为 0，会误判成全是背景
    def read_frame(path):
        img = imread(path)
        if img is None:
            raise SystemExit(f"无法读取 {path}")
        if list(img.shape[1::-1]) != p["image_size"]:
            raise SystemExit(f"{path} 分辨率与标定参数不一致")
        return img
    sample = [read_frame(f) for f in files[::max(stride, 1)]]
    sample = [im for im in sample if im is not None]
    mask = variance_mask(sample) if len(sample) >= 2 else None

    all_points, all_colors = [], []
    for idx, (path, angle) in enumerate(zip(files, angles)):
        img = read_frame(path)

        idiff = intensity(img) if color == "mono" else channel_diff(img, color)
        u, v, ok = detect_centers(idiff, max_width=max_width)

        if mask is not None and mask.shape == img.shape[:2]:
            h, w = mask.shape
            vi = np.clip(np.nan_to_num(v, nan=0).astype(int), 0, h - 1)
            ui = np.clip(np.nan_to_num(u, nan=0).astype(int), 0, w - 1)
            ok &= mask[vi, ui]

        # 先去掉畸变，再三角化；K 保持不变
        if not ok.any():
            continue
        raw = np.column_stack([u[ok], v[ok]])
        uv = undistort_points(raw, K, dist)
        h, w = img.shape[:2]
        keep_px = inside_image(uv, w, h)
        uv = uv[keep_px]
        # 光平面是相机系的，所以三角化必须在相机系做（R=I, C=0）
        pts, valid = laser_points(uv[:, 0], uv[:, 1], K, np.eye(3), np.zeros(3), n, d, min_cos=min_cos)
        if depth_bounds is not None:
            valid = valid & (pts[:, 2] >= depth_bounds[0]) & (pts[:, 2] <= depth_bounds[1])
        pts, uv = pts[valid], raw[keep_px][valid]  # 原图取色用畸变校正前的坐标
        if len(pts) == 0:
            continue

        # 相机系 -> 世界系（转台系），再按角度回到物体系
        pts = world_from_camera(pts, R_wc, C_w)
        if "volume" in p:
            pts, keep_vol = filter_volume(pts, np.ones(len(pts), bool), p["volume"])
            pts, uv = pts[keep_vol], uv[keep_vol]
        if not len(pts):
            continue
        pts = rotate_z(pts, -angle, p.get("turntable_center_xy", (0.0, 0.0)))

        ui = np.clip(np.round(uv[:, 0]).astype(int), 0, img.shape[1] - 1)
        vi = np.clip(np.round(uv[:, 1]).astype(int), 0, img.shape[0] - 1)
        colors = img[vi, ui][:, ::-1]           # BGR -> RGB

        all_points.append(pts)
        all_colors.append(colors)
        if idx % 20 == 0:
            print(f"  {idx + 1}/{len(files)}  {len(pts)} 点")

    if not all_points:
        raise SystemExit("没有重建出任何点：先检查光平面是否在相机前方（n·C 与 d 的符号）、以及掩膜")

    points = np.vstack(all_points)
    colors = np.vstack(all_colors)
    print(f"合计 {len(points)} 点")

    voxel = float(p.get("voxel_mm", 1.0))       # 毫米
    if voxel > 0:
        points, colors = voxel_downsample_with_colors(points, colors, voxel)
        keep = statistical_outlier_mask(points, k=20, std_ratio=2.0)
        points, colors = points[keep], colors[keep]
        print(f"体素 {voxel} mm 降采样 + 去离群后 {len(points)} 点")

    os.makedirs(os.path.dirname(os.path.abspath(out_path)) or ".", exist_ok=True)
    write_ply(out_path, points, colors=colors)
    print(f"写出 {out_path}（带颜色）")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="线激光点云重建")
    parser.add_argument("params")
    parser.add_argument("scan")
    parser.add_argument("output")
    parser.add_argument("--angles",help="扫描角度 JSON 数组，优先于 params 内的 angles_deg")
    args = parser.parse_args()
    main(args.params,args.scan,args.output,angles_file=args.angles)
