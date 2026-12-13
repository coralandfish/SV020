"""点云后处理：体素降采样、离群剔除、法向估计、着色、转台回位。

不依赖 open3d，只用 numpy；有 scipy 时用 cKDTree 加速，没有则退化为分块暴力搜索。
"""
from __future__ import annotations

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


def voxel_downsample(points, voxel):
    """体素降采样：每个体素内的点取均值。"""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(points) == 0:
        return points.copy()
    keys = np.floor(points / float(voxel)).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    n = inverse.max() + 1
    out = np.zeros((n, 3))
    counts = np.zeros(n)
    np.add.at(out, inverse, points)
    np.add.at(counts, inverse, 1.0)
    return out / counts[:, None]


def voxel_downsample_with_colors(points, colors, voxel):
    """体素降采样，同时对颜色取平均。返回 (points, colors uint8)。"""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    colors = np.asarray(colors)
    if len(points) == 0:
        return points.copy(), colors.reshape(-1, 3).astype(np.uint8)
    if len(colors) != len(points):
        raise ValueError("points 与 colors 数量不一致：%d vs %d" % (len(points), len(colors)))
    colors = colors.reshape(-1, 3).astype(np.float64)

    keys = np.floor(points / float(voxel)).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    n = inverse.max() + 1
    acc = np.zeros((n, 3))
    acc_c = np.zeros((n, 3))
    counts = np.zeros(n)
    np.add.at(acc, inverse, points)
    np.add.at(acc_c, inverse, colors)
    np.add.at(counts, inverse, 1.0)
    return acc / counts[:, None], np.clip(acc_c / counts[:, None], 0, 255).astype(np.uint8)


def _neighbors(points, k):
    """返回每个点的 k 个最近邻索引，(N,k)。"""
    if cKDTree is not None:
        tree = cKDTree(points)
        _, idx = tree.query(points, k=k)
        return np.atleast_2d(idx)
    # 退化实现：分块暴力
    n = len(points)
    k = min(k, n)
    out = np.empty((n, k), dtype=np.int64)
    block = max(1, int(2e7 // max(n, 1)))
    for i in range(0, n, block):
        chunk = points[i:i + block]
        d2 = ((chunk[:, None, :] - points[None, :, :]) ** 2).sum(-1)
        out[i:i + block] = np.argsort(d2, axis=1)[:, :k]
    return out


def statistical_outlier_mask(points, k=20, std_ratio=2.0):
    """统计离群：邻域平均距离超过 全局均值+std_ratio*标准差 的判为离群。"""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(points) < k + 1:
        return np.ones(len(points), dtype=bool)
    idx = _neighbors(points, k + 1)[:, 1:]          # 去掉自身
    d = np.linalg.norm(points[idx] - points[:, None, :], axis=2)
    mean_d = d.mean(axis=1)
    thr = mean_d.mean() + std_ratio * mean_d.std()
    return mean_d <= thr


def estimate_normals(points, k=30):
    """邻域 PCA 求法向，返回单位向量 (N,3)，方向未统一。"""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    k = min(k, len(points))
    idx = _neighbors(points, k)
    nb = points[idx]                                # (N,k,3)
    centered = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", centered, centered) / max(k, 1)
    _, vecs = np.linalg.eigh(cov)                   # 升序特征值
    return vecs[:, :, 0]


def orient_normals_outward(points, normals, center=None):
    """按“由物体中心指向该点”统一朝向。"""
    points = np.asarray(points, dtype=float)
    c = points.mean(axis=0) if center is None else np.asarray(center, dtype=float)
    d = points - c
    sign = np.einsum("ij,ij->i", normals, d)
    out = normals.copy()
    out[sign < 0] *= -1.0
    return out


def rotate_z(points, deg, center_xy=(0.0, 0.0)):
    """绕世界 z 轴旋转；转台回位用 -alpha。"""
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    p = np.asarray(points, dtype=float).copy()
    p[:, :2] -= np.asarray(center_xy, dtype=float)
    x = p[:, 0] * c - p[:, 1] * s
    y = p[:, 0] * s + p[:, 1] * c
    p[:, 0] = x
    p[:, 1] = y
    p[:, :2] += np.asarray(center_xy, dtype=float)
    return p


def colorize(points, image, K, R, C, default=(200, 200, 200)):
    """把三维点投回图像取颜色。image: HxWx3 BGR。"""
    from geometry import project

    points = np.asarray(points, dtype=float)
    uv, depth = project(K, R, C, points)
    h, w = image.shape[:2]
    ui = np.round(uv[:, 0]).astype(int)
    vi = np.round(uv[:, 1]).astype(int)
    inside = (depth > 0) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)

    colors = np.tile(np.asarray(default, dtype=np.uint8), (len(points), 1))
    if inside.any():
        patch = image[vi[inside], ui[inside]][:, ::-1]   # BGR -> RGB
        colors[inside] = patch
    return colors
