"""三角化：把像素对应变成相机系/世界系的三维点。

两种模式
--------
laser_points     单相机 + 光平面（激光方案）
structured_points 相机 + 投影仪列平面（结构光方案）

输入像素坐标是 (u, v) = (列, 行)，与 OpenCV 一致；无效点用 nan 或 ok=False 标出。
"""
from __future__ import annotations

import numpy as np

from dataio import undistort_points
from geometry import backproject, ray_plane


def _norm(v, axis=-1):
    return v / np.maximum(np.linalg.norm(v, axis=axis, keepdims=True), 1e-12)


def laser_points(u, v, K, R, C, n, d, min_cos=0.1, require_front=True):
    """射线与光平面求交。

    返回 points (N,3) world、ok (N,) bool。
    """
    u = np.asarray(u, dtype=float)
    v = np.asarray(v, dtype=float)
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    C = np.asarray(C, dtype=float)

    good = np.isfinite(u) & np.isfinite(v)
    uv = np.column_stack([np.where(good, u, 0.0), np.where(good, v, 0.0)])
    dirs_cam = backproject(K, uv)
    dirs = dirs_cam @ np.asarray(R, dtype=float).T

    # 射线必须朝相机前方（+z），畸变模型在画面外翻车时会给出反向射线
    forward = dirs_cam[:, 2] > 1e-6
    cos = dirs @ n
    t = (d - float(n @ C)) / np.where(np.abs(cos) < 1e-12, 1e-12, cos)
    points = C[None, :] + t[:, None] * dirs

    ok = good & (np.abs(cos) >= min_cos) & forward
    if require_front:
        ok &= t > 0
    ok &= np.all(np.isfinite(points), axis=1)
    return points, ok


def projector_column_planes(columns, Kp, Rp, Cp, dist_p=None):
    """每个列号对应一个过投影仪光心的平面，返回 (n, d) 各 (N,3)/(N,)。

    投影仪若带畸变，先把它自己的采样像素 (u,0)、(u,1) 校正到理想模型，
    否则算出来的平面是歪的。
    """
    columns = np.asarray(columns, dtype=float).reshape(-1, 1)
    uv0 = np.hstack([columns, np.zeros_like(columns)])
    uv1 = np.hstack([columns, np.ones_like(columns)])
    if dist_p is not None:
        uv0 = undistort_points(uv0, Kp, dist_p)
        uv1 = undistort_points(uv1, Kp, dist_p)
    d0 = backproject(Kp, uv0)
    d1 = backproject(Kp, uv1)
    n_cam = np.cross(d0, d1)
    n_world = _norm(n_cam @ np.asarray(Rp, dtype=float).T)
    Cp = np.asarray(Cp, dtype=float)
    D = n_world @ Cp
    return n_world, D


def structured_points(uv, columns, K, R, C, Kp, Rp, Cp, min_cos=0.05, dist_p=None):
    """相机射线 × 投影仪列平面。columns 是解码出的列号（OpenCV 像素中心在整数坐标）。

    传入的 uv 必须已经去畸变（用 dataio.undistort_points）。
    """
    uv = np.asarray(uv, dtype=float)
    columns = np.asarray(columns, dtype=float)

    good = np.all(np.isfinite(uv), axis=1) & np.isfinite(columns) & (columns >= 0)
    dirs_cam = _norm(backproject(K, np.where(good[:, None], uv, 0.0)))
    forward = (dirs_cam @ np.array([0.0, 0.0, 1.0])) > 1e-6
    dirs = dirs_cam @ np.asarray(R, dtype=float).T
    n, D = projector_column_planes(np.where(good, columns, 0.0), Kp, Rp, Cp, dist_p=dist_p)

    cos = np.einsum("ij,ij->i", dirs, n)
    t = (D - np.einsum("ij,ij->i", n, np.broadcast_to(np.asarray(C, float), n.shape))) / np.where(
        np.abs(cos) < 1e-12, 1e-12, cos)
    points = np.asarray(C, float)[None, :] + t[:, None] * dirs

    ok = good & forward & (np.abs(cos) >= min_cos) & (t > 0) & np.all(np.isfinite(points), axis=1)
    return points, ok


def filter_volume(points, ok, box):
    """保留扫描体积内的点。box = {'min': [x,y,z], 'max': [x,y,z]}。"""
    lo = np.asarray(box["min"], dtype=float)
    hi = np.asarray(box["max"], dtype=float)
    inside = np.all((points >= lo) & (points <= hi), axis=1)
    return points, ok & inside
