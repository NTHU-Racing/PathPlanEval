"""Diagnostic plot for one closed-loop planner run: map, driven trace, and the worst frame's
trajectory with its implied corridor and failing points."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from fsg_eval import EvalConfig, evaluate  # noqa: E402
from fsg_eval import geometry as geo  # noqa: E402


def plot_map_result(tm, res, out_path):
    fig, axes = plt.subplots(1, 2, figsize=(16, 7.5), constrained_layout=True)
    xy, col = tm.cones.xy(), tm.cones.colors()
    colors = {1: "#1f5fd1", 2: "#e0b000", 3: "#ff7f0e", 4: "#d62728"}
    for ax in axes:
        for c, h in colors.items():
            m = col == c
            ax.scatter(xy[m, 0], xy[m, 1], s=14, color=h, edgecolors="k", linewidths=0.3, zorder=3)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)

    ax = axes[0]
    tr = res.trace
    ax.plot(tr[:, 0], tr[:, 1], "-", color="k", lw=1.4, label="driven trace")
    ax.plot(*tm.start[:2], "go", ms=8, label="start")
    if res.outcome != "lap_complete":
        ax.plot(*tr[-1], "rx", ms=12, mew=2, label=res.outcome)
    if res.worst_frame:
        ax.plot(*res.worst_frame["pose"][:2], "s", color="magenta", ms=8, label=f"worst frame {res.worst_frame['frame']}")
    lap = res.lap
    lap_txt = (f"lap {'PASS' if lap.get('passed') else 'FAIL'} score {lap.get('score', 0):.1f}, "
               f"T_lap {lap.get('t_lap', float('nan')):.1f}s / T_ref {lap.get('t_ref', float('nan')):.1f}s") if lap else ""
    ax.set_title(f"{tm.name}\n{res.outcome}, progress {100 * res.progress:.0f}%, frames pass "
                 f"{res.frame_pass}/{res.frames}  {lap_txt}", fontsize=9)
    ax.legend(fontsize=8, loc="best")

    ax = axes[1]
    wf = res.worst_frame
    if wf:
        t = wf["traj"]
        rep = evaluate(t, tm.cones, EvalConfig(ray_length=10.0), track=tm.track)
        d = rep.diagnostics
        ax.plot(*d["xy"].T, "k-", lw=1.6, label="planned trajectory")
        ax.plot(*d["p_left"].T, "--", color="#1f5fd1", lw=1, label="implied left (planner boundary)")
        ax.plot(*d["p_right"].T, "--", color="#c99a00", lw=1, label="implied right (planner boundary)")
        ax.plot(*wf["pose"][:2], "s", color="magenta", ms=8)
        for g in rep.gates:
            if g.passed or not g.failing_indices:
                continue
            idx = np.asarray(g.failing_indices)
            pts = xy[idx] if g.name == "cone_intrusion" else d["xy"][idx]
            ax.scatter(pts[:, 0], pts[:, 1], s=60, facecolors="none", edgecolors="red", linewidths=1.4, zorder=5)
            ax.annotate(g.name, pts[0], xytext=(6, 6), textcoords="offset points", color="red", fontsize=8)
        pad = 8
        ax.set_xlim(d["xy"][:, 0].min() - pad, d["xy"][:, 0].max() + pad)
        ax.set_ylim(d["xy"][:, 1].min() - pad, d["xy"][:, 1].max() + pad)
        ax.set_title(f"worst frame {wf['frame']} ({wf['src']}): failed {', '.join(wf['failed'])}", fontsize=9)
        ax.legend(fontsize=8, loc="best")
    else:
        ax.set_title("no failing frame")
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
