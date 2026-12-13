"""激光线提取：通道差、平滑、逐行亚像素中心、背景掩膜。

用法
----
    idiff = channel_diff(img, "red")
    u, v, ok = detect_centers(idiff, min_ratio=0.15, max_width=4.0)
    mask = variance_mask(images)          # 可选，先排除不动的背景

像素坐标约定：u 是列（x），v 是行（y），与 OpenCV 一致。
"""
from __future__ import annotations

import numpy as np

try:
    import cv2
except ImportError:  # 允许在没装 opencv 的环境里 import 本模块
    cv2 = None


def _split(img):
    if img.ndim == 2:
        raise ValueError("需要彩色图（BGR）；灰度图请直接构造通道差")
    return img[:, :, 0], img[:, :, 1], img[:, :, 2]  # B, G, R


def channel_diff(img, color="red"):
    """I = 该通道 - 另外两通道均值。红激光用 'red'，绿激光改 'green'。"""
    b, g, r = _split(img)
    b = b.astype(np.float32)
    g = g.astype(np.float32)
    r = r.astype(np.float32)
    if color == "red":
        return r - 0.5 * (g + b)
    if color == "green":
        return g - 0.5 * (r + b)
    if color == "blue":
        return b - 0.5 * (r + g)
    raise ValueError("color 只能是 red / green / blue")


def intensity(img):
    """灰度强度。彩色图先转灰度；本来就是灰度图就直接用。

    摄像头以黑白模式采集时用这个：这时通道差恒为 0，红激光和白色物体在
    亮度上一样，只能靠“激光是最亮的一条线”来分离。
    """
    img = np.asarray(img)
    if img.ndim == 2:
        return img.astype(np.float32)
    if cv2 is None:
        raise ImportError("需要 opencv-python：pip install opencv-python")
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)


def smooth_rows(idiff, sigma=1.5):
    """高斯平滑，sigmaY 为零时 OpenCV 沿用 sigmaX。"""
    if cv2 is None:
        raise ImportError("需要 opencv-python：pip install opencv-python")
    return cv2.GaussianBlur(idiff, (0, 0), sigmaX=sigma, sigmaY=0.0, borderType=cv2.BORDER_REPLICATE)


def detect_centers(idiff, min_ratio=0.15, max_width=4.0, half_window=3, do_smooth=True, sigma=1.5):
    """逐行找激光中心。

    返回
    ----
    u : (H,) float，无效行为 nan
    v : (H,) float，行号（整数）
    ok: (H,) bool
    """
    if do_smooth:
        idiff = smooth_rows(idiff, sigma)
    idiff = np.asarray(idiff, dtype=np.float32)
    h, w = idiff.shape

    peak = idiff.max(axis=1)
    k = idiff.argmax(axis=1)

    global_max = float(idiff.max()) if idiff.size else 0.0
    ok = peak > max(min_ratio * global_max, 1e-6)

    offsets = np.arange(-half_window, half_window + 1)
    idx = k[:, None] + offsets[None, :]
    inside = (idx >= 0) & (idx < w)
    idx_c = np.clip(idx, 0, w - 1)
    vals = np.take_along_axis(idiff, idx_c, axis=1)
    # 只取峰高一半以上的像素做加权质心
    weight = np.where(inside & (vals > 0.5 * peak[:, None]), vals, 0.0)

    num = (weight * idx_c).sum(axis=1)
    den = weight.sum(axis=1)
    u = np.where(den > 0, num / np.maximum(den, 1e-9), np.nan)

    # 半高宽估计：半高以上的像素个数，过宽说明过曝或不是单根线
    width = (weight > 0).sum(axis=1)
    ok &= (width <= max_width) & (den > 0) & np.isfinite(u)
    v = np.arange(h, dtype=float)
    return u, v, ok


def variance_mask(images, threshold=4.0):
    """整组图逐像素求方差，方差小的视为静止背景。images: list[H,W] 或 list[H,W,3]。"""
    if not images:
        raise ValueError("images 为空")
    stack = np.stack([im.astype(np.float32) for im in images], axis=0)
    if stack.ndim == 4:
        stack = stack.mean(axis=3)
    var = stack.var(axis=0)
    return var > threshold


def remove_background(u, v, mask):
    """按掩膜筛掉落在背景上的中心点。"""
    h, w = mask.shape
    vi = np.clip(v.astype(int), 0, h - 1)
    ui = np.clip(np.nan_to_num(u, nan=0).astype(int), 0, w - 1)
    keep = mask[vi, ui] & np.isfinite(u)
    return u, v, keep
