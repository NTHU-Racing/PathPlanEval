"""Optional 2-panel diagnostic figure (requires matplotlib)."""
from __future__ import annotations

import numpy as np

from .models import ConeColor, EvalReport

_CONE_STYLE = {ConeColor.BLUE: "#1f5fd1", ConeColor.YELLOW: "#e0b000", ConeColor.ORANGE_SMALL: "#ff7f0e",
               ConeColor.ORANGE_BIG: "#d62728", ConeColor.UNKNOWN: "#7f7f7f"}

# Gates whose failing_indices refer to path points (cone_intrusion refers to cones).
_PATH_INDEXED = {"sanity_monotonicity", "cone_clearance", "boundary_containment", "max_curvature",
                 "heading_continuity", "closed_loop_seam", "width_plausibility", "normal_folding"}


def plot_report(report: EvalReport, out_path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = report.diagnostics
    if not d:
        raise ValueError("report has no diagnostics (evaluation aborted early)")
    xy, s = d["xy"], d["s"]
    fig = plt.figure(figsize=(15, 8), constrained_layout=True)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.25, 1])
    ax = fig.add_subplot(gs[:, 0])

    # --- top-down view
    tr = d.get("track")
    if tr is not None:
        for P, c in ((tr.left, _CONE_STYLE[ConeColor.BLUE]), (tr.right, _CONE_STYLE[ConeColor.YELLOW])):
            Q = np.vstack([P, P[:1]]) if tr.closed else P
            ax.plot(Q[:, 0], Q[:, 1], "-", color=c, lw=0.8, alpha=0.5)
    cones, colors = d["cones"], d["cone_colors"]
    for col in np.unique(colors) if len(cones) else []:
        m = colors == col
        ax.scatter(cones[m, 0], cones[m, 1], s=18, color=_CONE_STYLE.get(ConeColor(int(col)), "#7f7f7f"),
                   edgecolors="k", linewidths=0.3, zorder=3)
    close = (lambda P: np.vstack([P, P[:1]])) if d["closed"] else (lambda P: P)
    ax.plot(*close(d["p_left"]).T, "--", color="#1f5fd1", lw=1, label="implied left $p_L$")
    ax.plot(*close(d["p_right"]).T, "--", color="#c99a00", lw=1, label="implied right $p_R$")
    ax.plot(*close(xy).T, "-", color="k", lw=1.6, label="planned path")
    ax.plot(*xy[0], "o", color="k", ms=5)

    first, n_lab = True, 0
    for g in report.gates:
        if g.passed or not g.failing_indices:
            continue
        idx = np.asarray(g.failing_indices)
        pts = cones[idx] if g.name == "cone_intrusion" else xy[idx] if g.name in _PATH_INDEXED else None
        if pts is None:
            continue
        ax.scatter(pts[:, 0], pts[:, 1], s=70, facecolors="none", edgecolors="red", linewidths=1.5, zorder=5,
                   label="gate violation" if first else None)
        ax.annotate(g.name, pts[0], xytext=(8, 8 + 11 * n_lab), textcoords="offset points", color="red",
                    fontsize=8)
        first, n_lab = False, n_lab + 1
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.legend(loc="best", fontsize=8)
    verdict = "PASS" if report.passed else "FAIL"
    ax.set_title(f"{verdict} - score {report.score:.1f} ({report.profile})",
                 color="green" if report.passed else "red")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")

    # --- profiles vs s
    a1 = fig.add_subplot(gs[0, 1])
    a1.plot(s, d["kappa"], color="k")
    a1.set_ylabel(r"$\kappa$ [1/m]")
    a1.grid(alpha=0.3)

    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    a2.plot(s, d["v_profile"], label="profiled v")
    if np.any(d["v_planned"]):
        a2.plot(s, d["v_planned"], alpha=0.6, label="planned v")
    a2.set_ylabel("v [m/s]")
    a2.legend(fontsize=8)
    a2.grid(alpha=0.3)

    a3 = fig.add_subplot(gs[2, 1], sharex=a1)
    nan_inv = lambda w: np.where(np.isclose(w, -1.0), np.nan, w)
    a3.plot(s, nan_inv(d["w_left"]), color="#1f5fd1", label=r"$w_{left}$")
    a3.plot(s, nan_inv(d["w_right"]), color="#c99a00", label=r"$w_{right}$")
    a3.plot(s, d["w_left_true"], ":", color="#1f5fd1", label=r"$w^*_{left}$")
    a3.plot(s, d["w_right_true"], ":", color="#c99a00", label=r"$w^*_{right}$")
    a3.set_ylabel("width [m]")
    a3.set_xlabel("s [m]")
    a3.legend(fontsize=8, ncol=2)
    a3.grid(alpha=0.3)

    fig.savefig(out_path, dpi=130)
    plt.close(fig)
