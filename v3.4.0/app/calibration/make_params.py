"""把三个标定 npz 合成重建用的 params.json。

只接受 valid=True 的结果；任何一项无效就中止，不会生成“能跑但没意义”的参数。

用法
----
    python make_params.py --cam cam_calib_result.npz \
                          --axis axis_calib_result.npz \
                          --laser laser_plane_calib.npz \
                          --angles angles_scan.json \
                          --out params.json --voxel-mm 1.0
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
import laser_settings as ls


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", required=True)
    ap.add_argument("--axis", required=True)
    ap.add_argument("--laser", required=True)
    ap.add_argument("--angles", default="", help="扫描角度 JSON 数组，单位为度")
    ap.add_argument("--out", default="params.json")
    ap.add_argument("--voxel-mm", type=float, default=1.0)
    ap.add_argument("--image-size", default="", help="可选：1280x720，默认从 cam npz 读取")
    return ap.parse_args()


def load_checked(path, what):
    d = np.load(path, allow_pickle=False)
    valid = bool(d["valid"]) if "valid" in d.files else False
    if not valid:
        raise SystemExit("%s 未通过校验（valid=False）：%s" % (what, path))
    return d


def main():
    a = parse_args()
    cam = load_checked(a.cam, "相机内参")
    axis = load_checked(a.axis, "转轴")
    laser = load_checked(a.laser, "光平面")

    if "plane_recon" not in laser.files:
        raise SystemExit("光平面 npz 缺少 plane_recon（无效结果不会写入该字段）")
    n = np.asarray(laser["plane_recon"][:3], float)
    d = float(laser["plane_recon"][3])
    raw_min = float(laser["min_cos"]) if "min_cos" in laser.files else ls.DEFAULT_MIN_COS
    if "depth_limited" in laser.files and bool(laser["depth_limited"]):
        dz_min = float(laser["depth_min_mm"]) if "depth_min_mm" in laser.files else None
        dz_max = float(laser["depth_max_mm"]) if "depth_max_mm" in laser.files else None
    else:
        dz_min = dz_max = None
    try:
        min_cos, depth = ls.validate(raw_min, dz_min, dz_max)
    except ValueError as exc:
        raise SystemExit(f"激光求交参数无效：{exc}")
    if ("relaxed" in laser.files and bool(laser["relaxed"])) or ls.is_relaxed(min_cos, depth):
        raise SystemExit("宽松激光标定结果不能导出为正式参数，请导出候选参数")

    if "image_size" in cam.files:
        w, h = (int(v) for v in np.asarray(cam["image_size"]).ravel()[:2])
    else:
        w, h = 1280, 720
    if a.image_size:
        w, h = (int(v) for v in a.image_size.lower().split("x"))

    angles = []
    if a.angles:
        with open(a.angles, "r", encoding="utf-8-sig") as fh:
            angles = [float(v) for v in json.load(fh)]
        if not angles:
            raise SystemExit("角度文件为空")

    params = {
        "_note": "长度单位 mm。plane 来自通过校验的光平面；turntable 为相机系下的转轴。",
        "units": "mm",
        "image_size": [w, h],
        "camera": {
            "fx": float(cam["mtx"][0, 0]), "fy": float(cam["mtx"][1, 1]),
            "cx": float(cam["mtx"][0, 2]), "cy": float(cam["mtx"][1, 2]),
            "dist": [float(v) for v in np.asarray(cam["dist"]).ravel()],
            "R": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            "C": [0.0, 0.0, 0.0],
        },
        "laser_plane": {"n": [float(v) for v in n], "d": d},
        "turntable": {
            "axis_dir": [float(v) for v in axis["axis_dir"]],
            "axis_point": [float(v) for v in axis["axis_center"]],
        },
        "laser_color": "mono",
        "laser_max_width": 12.0,
        "turntable_center_xy": [0.0, 0.0],
        "angles_deg": angles,
        "voxel_mm": a.voxel_mm,
        "min_cos": float(min_cos),
        "depth_mm": [float(depth[0]), float(depth[1])] if depth is not None else None,
    }

    with open(a.out, "w", encoding="utf-8") as fh:
        json.dump(params, fh, indent=2, ensure_ascii=False)
    print("written:", a.out)
    print("  plane n=%s d=%.2f mm" % (np.round(n, 4), d))
    print("  axis  dir=%s center=%s" % (np.round(axis["axis_dir"], 4),
                                        np.round(axis["axis_center"], 2)))
    print("  angles: %d entries" % len(angles))
    print("  扫描角度可在重建时通过 --angles 提供。")


if __name__ == "__main__":
    main()
