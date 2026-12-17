"""Shared laser intersection settings (V3.3.3).

min_cos: cosine lower limit for laser ray / light-plane intersection.
depth: optional camera-Z range in mm (None means unlimited).
All helpers reject non-finite or out-of-order values.
"""
from __future__ import annotations

import math
import numpy as np

DEFAULT_MIN_COS = 0.1
RELAXED_MIN_COS = 0.003
RELAXED_DEPTH_MM = (100.0, 600.0)


def _number(value, name):
    if isinstance(value, (bool, np.bool_)) or value is None:
        raise ValueError(f"{name} must be a finite number")
    try:
        v = float(value)
    except (TypeError, ValueError, OverflowError):
        raise ValueError(f"{name} must be a finite number")
    if not math.isfinite(v):
        raise ValueError(f"{name} must be a finite number")
    return v


def parse_min_cos(value, default=DEFAULT_MIN_COS):
    if value is None or (isinstance(value, str) and value.strip() == ""):
        v = float(default)
    else:
        v = _number(value, "min_cos")
    if not math.isfinite(v) or not (0.0 < v <= 1.0):
        raise ValueError("min_cos must satisfy 0 < min_cos <= 1")
    return v


def parse_depth(zmin, zmax):
    empty_min = zmin is None or (isinstance(zmin, str) and zmin.strip() == "")
    empty_max = zmax is None or (isinstance(zmax, str) and zmax.strip() == "")
    if empty_min and empty_max:
        return None
    if empty_min or empty_max:
        raise ValueError("camera Z depth limits need both lower and upper bounds")
    lo = _number(zmin, "depth lower bound")
    hi = _number(zmax, "depth upper bound")
    if not (math.isfinite(lo) and math.isfinite(hi) and lo > 0.0 and hi > lo):
        raise ValueError("camera Z depth limits must satisfy 0 < lower < upper")
    return (lo, hi)


def validate(min_cos=None, zmin=None, zmax=None):
    return parse_min_cos(min_cos), parse_depth(zmin, zmax)


def is_relaxed(min_cos, depth, relaxed_mode=False):
    return bool(relaxed_mode or float(min_cos) < DEFAULT_MIN_COS - 1e-12 or depth is not None)


def effective_mask(points, n, d, min_cos, depth=None):
    """Points accepted by the same ray/plane tests used by engine reconstruction."""
    X = np.asarray(points, float)
    if len(X) == 0:
        return np.zeros((0,), bool)
    n = np.asarray(n, float)
    n_norm = float(np.linalg.norm(n))
    if not math.isfinite(n_norm) or n_norm <= 1e-12:
        return np.zeros((len(X),), bool)
    finite = np.isfinite(X).all(axis=1)
    norms = np.linalg.norm(X, axis=1)
    unit = np.divide(X, norms[:, None], out=np.zeros_like(X), where=norms[:, None] > 1e-12)
    cosine = (unit @ n) / n_norm
    good = (finite & (norms > 1e-12) & (np.abs(cosine) >= float(min_cos)) &
            (cosine * float(d) > 0) & (X[:, 2] > 1e-6))
    if depth is not None:
        lo, hi = depth
        # Input X lies on the board. Use depth at the requested plane intersection.
        den = unit @ n
        z = np.divide(float(d)*unit[:, 2], den, out=np.zeros_like(den),
                      where=np.abs(den)>1e-12*n_norm)
        good &= np.isfinite(z) & (z >= float(lo)) & (z <= float(hi))
    return good
