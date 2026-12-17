"""参数文件读写、图像列表、PLY 读写、常用坐标变换。

参数文件由标定端 make_params.py 生成。

坐标约定（全库统一）
------------------
相机外参存 R、C 两个量，满足
    Xc = R^T (Xw - C)
即 R 的每一列是相机 x/y/z 轴在世界系里的方向，C 是光心在世界系的位置。

OpenCV 的 solvePnP 给出的是 Xc = R Xw + t，所以
    R_ours = R_cv
    C      = -R_cv^T t
用 opencv_to_RC() 转换。
"""
from __future__ import annotations

import glob
import json
import os

import numpy as np


# ---------------------------------------------------------------- 参数
def load_params(path):
    with open(path, "r", encoding="utf-8-sig") as fh:
        return json.load(fh)


def save_params(params, path):
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(params, fh, indent=2, ensure_ascii=False)


def camera_matrix(section):
    """{'fx','fy','cx','cy'} -> 3x3 K."""
    return np.array([[section["fx"], 0.0, section["cx"]],
                     [0.0, section["fy"], section["cy"]],
                     [0.0, 0.0, 1.0]], dtype=float)


def rotation(section):
    return np.asarray(section["R"], dtype=float).reshape(3, 3)


def center(section):
    return np.asarray(section["C"], dtype=float).reshape(3)


def distortion(section):
    return np.asarray(section.get("dist", [0, 0, 0, 0, 0]), dtype=float)


def opencv_to_RC(R_cv, t_cv):
    """OpenCV 的 (R, t)（满足 Xc = R Xw + t）转成本库的 (R, C)。

    本库约定 Xc = R^T (Xw - C)，所以 R = R_cv^T、C = -R_cv^T t。
    """
    R_cv = np.asarray(R_cv, dtype=float).reshape(3, 3)
    t = np.asarray(t_cv, dtype=float).reshape(3)
    R = R_cv.T
    return R, -R @ t


def rot_z(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# ---------------------------------------------------------------- 文件
def list_images(folder, exts=(".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff")):
    files = []
    for ext in exts:
        files.extend(glob.glob(os.path.join(folder, "*" + ext)))
        files.extend(glob.glob(os.path.join(folder, "*" + ext.upper())))
    return sorted(set(files))


def imread(path, color=True):
    """读图，支持中文路径。

    cv2.imread 在 Windows 上用窄字符 API，路径里有中文会直接返回 None，
    所以这里统一走 np.fromfile + cv2.imdecode。
    """
    import cv2

    data = np.fromfile(path, dtype=np.uint8)
    if data.size == 0:
        return None
    flag = cv2.IMREAD_COLOR if color else cv2.IMREAD_GRAYSCALE
    return cv2.imdecode(data, flag)


def write_ply(path, points, colors=None, normals=None):
    """ASCII PLY；colors 取 0-255 的 uint8，normals 为单位向量。"""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    n = len(points)
    header = ["ply", "format ascii 1.0", f"element vertex {n}",
              "property float x", "property float y", "property float z"]
    if normals is not None:
        header += ["property float nx", "property float ny", "property float nz"]
    if colors is not None:
        header += ["property uchar red", "property uchar green", "property uchar blue"]
    header.append("end_header")

    cols = [points]
    if normals is not None:
        cols.append(np.asarray(normals, dtype=float).reshape(-1, 3))
    if colors is not None:
        cols.append(np.asarray(colors).reshape(-1, 3).astype(int))

    body = np.hstack(cols)
    fmt = "%.6f %.6f %.6f"
    if normals is not None:
        fmt += " %.6f %.6f %.6f"
    if colors is not None:
        fmt += " %d %d %d"
    with open(path, "w", encoding="ascii") as fh:
        fh.write("\n".join(header) + "\n")
        np.savetxt(fh, body, fmt=fmt)


def read_ply(path):
    """只读本库写出的 ASCII PLY。返回 (points, colors or None, normals or None)。"""
    with open(path, "r", encoding="ascii") as fh:
        lines = fh.read().splitlines()
    try:
        start = lines.index("end_header") + 1
    except ValueError:
        raise ValueError("不是合法的 PLY：缺少 end_header")
    props = [l for l in lines[:start] if l.startswith("property")]
    data = np.loadtxt(lines[start:], ndmin=2)
    if data.size == 0:
        return np.zeros((0, 3)), None, None

    points = data[:, :3]
    idx = 3
    normals = None
    colors = None
    names = []
    for pr in props:
        parts = pr.split()
        names.append(parts[-1])
    if "nx" in names:
        normals = data[:, idx:idx + 3]
        idx += 3
    if "red" in names:
        colors = data[:, idx:idx + 3].astype(np.uint8)
    return points, colors, normals


def undistort_points(uv, K, dist):
    """把带畸变的像素坐标校正到理想针孔模型，输出仍在同一 K 的像素坐标下。

    cv2.undistortPoints 传 P=K 时，输出就是“用同一个内参矩阵描述的、无畸变”的像素坐标，
    所以后面直接配原来的 K 用，不需要换内参。
    """
    import cv2

    uv = np.asarray(uv, dtype=float).reshape(-1, 2)
    if dist is None:
        return uv.copy()
    dist = np.asarray(dist, dtype=float).ravel()
    if dist.size == 0 or not np.any(dist):
        return uv.copy()
    und = cv2.undistortPoints(uv.reshape(-1, 1, 2), np.asarray(K, float), dist, None, np.asarray(K, float))
    return und.reshape(-1, 2)


def world_from_camera(points, R, C):
    """相机系 -> 世界系。与 geometry.project 互逆：Xw = R @ Xc + C。"""
    return np.asarray(points, dtype=float) @ np.asarray(R, dtype=float).T + np.asarray(C, dtype=float)


def camera_from_world(points, R, C):
    """世界系 -> 相机系：Xc = R^T (Xw - C)。"""
    return (np.asarray(points, dtype=float) - np.asarray(C, dtype=float)) @ np.asarray(R, dtype=float)


def table_pose(axis_dir, axis_point):
    """由相机系下的转轴，构造“转台坐标系”的相机位姿。

    约定：世界系原点落在轴上的 axis_point，z 轴沿 axis_dir，
    于是转台转动就是绕世界 z 轴转，回位只需 rotate_z(-angle)。

    返回 (R, C)，满足 Xw = R @ Xc + C，且 R 的列是相机轴在世界系里的方向。
    """
    n = np.asarray(axis_dir, dtype=float)
    n = n / np.linalg.norm(n)
    q = np.asarray(axis_point, dtype=float)

    seed = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(n, seed)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)

    M = np.column_stack([e1, e2, n])      # 世界轴在相机系里的方向
    R = M.T                              # 相机轴在世界系里的方向
    C = -R @ q                           # 相机中心在世界系里的坐标
    return R, C


def inside_image(uv, width, height, margin=2.0):
    """去畸变后仍应落在画面附近；超出的点说明畸变模型在边缘外推失效，要丢掉。"""
    uv = np.asarray(uv, dtype=float).reshape(-1, 2)
    return ((uv[:, 0] >= -margin) & (uv[:, 0] < width + margin) &
            (uv[:, 1] >= -margin) & (uv[:, 1] < height + margin))
