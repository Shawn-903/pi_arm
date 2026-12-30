"""Truncated least squares for estimable combinations and grouped validation."""

import numpy as np


def finite(values, ndim):
    a = np.asarray(values, dtype=float)
    if a.ndim != ndim or a.size == 0 or not np.isfinite(a).all():
        raise ValueError(f"Expected nonempty finite {ndim}-D array")
    return a


def decomposition(X, rtol, scale=None):
    X = finite(X, 2)
    if not 0 < rtol < 1:
        raise ValueError("Relative cutoff must lie in (0, 1)")
    if scale is None:
        norm = np.linalg.norm(X, axis=0) / np.sqrt(len(X))
        # Avoid amplifying near-zero columns caused by rounded URDF rotations.
        scale = np.where(norm > 1e-5, norm, 1.)
    scale = finite(scale, 1)
    if len(scale) != X.shape[1] or np.any(scale <= 0):
        raise ValueError("Invalid column scale")
    u, s, vt = np.linalg.svd(X / scale, full_matrices=False)
    r = int(np.sum(s > s[0] * rtol))
    if not r:
        raise ValueError("No excited columns")
    return u[:, :r], s[:r], vt[:r], scale


class Fit:
    """A prediction model, not unique link masses or a control law."""

    def __init__(self, X, y, rtol=1e-6, scale=None):
        y = finite(y, 1)
        u, s, vt, scale = decomposition(X, rtol, scale)
        if len(y) != len(u):
            raise ValueError("Misaligned observations")
        self.coefficients = vt.T @ ((u.T @ y) / s) / scale
        self.rank = len(s)
        self.condition = float(s[0] / s[-1])
        self.basis = vt
        self.scale = scale

    def predict(self, X):
        return finite(X, 2) @ self.coefficients

    def unsupported(self, X):
        """Maximum fraction of a row outside the retained training subspace."""
        A = finite(X, 2) / self.scale
        missing = A - (A @ self.basis.T) @ self.basis
        return float(np.max(np.linalg.norm(missing, axis=1) /
                            np.maximum(np.linalg.norm(A, axis=1), 1e-12)))


def metrics(error):
    error = finite(error, 2)
    return {"rmse": np.sqrt(np.mean(error ** 2, axis=0)).tolist(),
            "p95_abs": np.percentile(abs(error), 95, axis=0).tolist(),
            "bias": error.mean(axis=0).tolist()}


def grouped_fit(X, y, groups, holdout, rtol=1e-6, noise=None):
    """Split by complete pose/trajectory before fitting. No random frame split."""
    X, y = finite(X, 3), finite(y, 2)
    groups = np.asarray(groups)
    labels = set(holdout)
    if (X.shape[:2] != y.shape or groups.shape != (len(y),) or not labels
            or not labels < set(groups.tolist())):
        raise ValueError("Need aligned samples and disjoint complete groups")
    test = np.isin(groups, list(labels))
    noise = np.ones(y.shape[1]) if noise is None else finite(noise, 1)
    if noise.shape != (y.shape[1],) or np.any(noise <= 0):
        raise ValueError("Expected positive per-channel training noise scales")
    A = (X[~test] / noise[None, :, None]).reshape(-1, X.shape[-1])
    b = (y[~test] / noise).ravel()
    model = Fit(A, b, rtol)
    V = X[test].reshape(-1, X.shape[-1])
    pred = model.predict(V).reshape(-1, y.shape[1])
    scores = {"rank": model.rank, "condition": model.condition,
              "train_samples": int(sum(~test)), "test_samples": int(sum(test)),
              "unsupported": model.unsupported(V),
              "baseline": metrics(y[~test].mean(axis=0) - y[test]),
              "validation": metrics(pred - y[test])}
    return model, scores
