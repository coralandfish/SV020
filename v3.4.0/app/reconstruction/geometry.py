"""Geometry core for triangulation-based 3D reconstruction (numpy only)."""
import numpy as np


def intrinsics(fx, fy, cx, cy, skew=0.0):
    return np.array([[fx, skew, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


def look_at(eye, target, up=(0.0, 0.0, 1.0)):
    """Camera pose with OpenCV convention: x right, y down, z forward.

    Returns Rw whose columns are the camera axes in world coordinates, so that
        Xc = Rw.T @ (Xw - eye)
    and Xc[2] > 0 for points in front of the camera.
    """
    eye = np.asarray(eye, float)
    target = np.asarray(target, float)
    z = target - eye
    z /= np.linalg.norm(z)
    up = np.asarray(up, float)
    x = np.cross(z, up)                  # right
    x /= np.linalg.norm(x)
    y = np.cross(z, x)                   # down
    Rw = np.column_stack([x, y, z])      # camera axes expressed in world
    return Rw, eye                       # Xc = Rw.T @ (Xw - eye)


def project(K, Rw, eye, X):
    """World points (N,3) -> pixels (N,2), depth."""
    X = np.atleast_2d(X)
    Xc = (X - eye) @ Rw
    x = Xc @ K.T
    return x[:, :2] / x[:, 2:3], Xc[:, 2]


def backproject(K, uv):
    """Pixels (N,2) -> unit ray directions in camera frame."""
    uv = np.atleast_2d(uv)
    homo = np.hstack([uv, np.ones((len(uv), 1))])
    d = np.linalg.solve(K, homo.T).T
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def ray_plane(origin, dirs, n, d):
    """Intersect rays origin + t*dir with plane n.X = d."""
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    denom = dirs @ n
    t = (d - float(n @ origin)) / denom
    return origin + t[:, None] * dirs, t


def ray_ray(p1, d1, p2, d2):
    """Closest points between two ray bundles; returns midpoint and distance."""
    w0 = p1 - p2
    a = (d1 * d1).sum(1)
    b = (d1 * d2).sum(1)
    c = (d2 * d2).sum(1)
    d_ = (d1 * w0).sum(1)
    e = (d2 * w0).sum(1)
    denom = a * c - b * b
    s = (b * e - c * d_) / denom
    t = (a * e - b * d_) / denom
    X1 = p1 + s[:, None] * d1
    X2 = p2 + t[:, None] * d2
    return 0.5 * (X1 + X2), np.linalg.norm(X1 - X2, axis=1)


def column_plane(Kp, Rp, Cp, u):
    """Plane swept by all projector rays through column u (world coords)."""
    d0 = backproject(Kp, np.array([[u, 0.0]]))[0]
    d1 = backproject(Kp, np.array([[u, 1.0]]))[0]
    n_cam = np.cross(d0, d1)
    n_world = Rp @ n_cam
    n_world /= np.linalg.norm(n_world)
    return n_world, float(n_world @ Cp)


def umeyama(src, dst):
    """Least-squares rigid transform mapping src to dst."""
    mu_s = src.mean(0)
    mu_d = dst.mean(0)
    S = src - mu_s
    D = dst - mu_d
    M = D.T @ S / len(src)
    U, _, Vt = np.linalg.svd(M)
    Sm = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        Sm[2, 2] = -1.0
    R = U @ Sm @ Vt
    return R, mu_d - R @ mu_s


def icp(src, dst, R0=None, t0=None, iters=60, tol=1e-10):
    """Point-to-point ICP by brute-force nearest neighbour."""
    R = np.eye(3) if R0 is None else R0
    t = np.zeros(3) if t0 is None else t0
    prev = np.inf
    for _ in range(iters):
        P = src @ R.T + t
        d2 = ((P[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
        idx = d2.argmin(1)
        err = np.sqrt(d2.min(1).mean())
        R, t = umeyama(src, dst[idx])
        if abs(prev - err) < tol:
            break
        prev = err
    return R, t, err
