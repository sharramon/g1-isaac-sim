"""Score an odometry trajectory against the sim's true pose (both TUM: t x y z qx qy qz qw).

Aligns the estimate's start to the truth's start (rigid, first pose), then reports
position error over time, final drift, and drift per metre travelled.
Odometry has its own world frame, so we compare relative motion from the start.

    python3 evaluate.py truth.tum estimate.tum [--name fastlio] [--plot out.png]
"""

import argparse
import json

import numpy as np


def load(path):
    a = np.loadtxt(path, ndmin=2)
    return a[np.argsort(a[:, 0])]


def rot(q):  # qx qy qz qw -> 3x3
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(R):
    return np.degrees(np.arctan2(R[1, 0], R[0, 0]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("truth"); ap.add_argument("est")
    ap.add_argument("--name", default="estimate"); ap.add_argument("--plot")
    a = ap.parse_args()
    gt, es = load(a.truth), load(a.est)
    t0 = max(gt[0, 0], es[0, 0]); t1 = min(gt[-1, 0], es[-1, 0])
    es = es[(es[:, 0] >= t0) & (es[:, 0] <= t1)]
    # truth interpolated at the estimate's times (positions linear; rotation nearest)
    gpos = np.stack([np.interp(es[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)], axis=1)
    gidx = np.clip(np.searchsorted(gt[:, 0], es[:, 0]), 0, len(gt) - 1)
    G0, E0 = rot(gt[gidx[0], 4:8]), rot(es[0, 4:8])
    # express both relative to their first pose, in the truth's world frame
    g_rel = (gpos - gpos[0])
    e_rel = (G0 @ E0.T @ (es[:, 1:4] - es[0, 1:4]).T).T
    err = np.linalg.norm(e_rel - g_rel, axis=1)
    travelled = float(np.sum(np.linalg.norm(np.diff(gpos, axis=0), axis=1)))
    yaw_err = [abs(((yaw_of(G0 @ E0.T @ rot(q)) - yaw_of(rot(gt[i, 4:8]))) + 180) % 360 - 180)
               for q, i in zip(es[:, 4:8], gidx)]
    res = {"name": a.name, "duration_s": round(float(es[-1, 0] - es[0, 0]), 2), "poses": len(es),
           "travelled_m": round(travelled, 3),
           "final_error_m": round(float(err[-1]), 4), "max_error_m": round(float(err.max()), 4),
           "rmse_m": round(float(np.sqrt(np.mean(err ** 2))), 4),
           "drift_pct": round(100 * float(err[-1]) / travelled, 2) if travelled > 0.05 else None,
           "final_yaw_error_deg": round(float(yaw_err[-1]), 2), "max_yaw_error_deg": round(float(max(yaw_err)), 2)}
    print(json.dumps(res))
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
        ax[0].plot(g_rel[:, 0], g_rel[:, 1], "k-", label="true pose")
        ax[0].plot(e_rel[:, 0], e_rel[:, 1], "r--", label=a.name)
        ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("path from start (m)")
        ax[1].plot(es[:, 0] - es[0, 0], err); ax[1].set_xlabel("s"); ax[1].set_ylabel("position error (m)")
        ax[1].set_title(f"{a.name}: final {res['final_error_m']} m over {res['travelled_m']} m")
        fig.tight_layout(); fig.savefig(a.plot, dpi=90)


if __name__ == "__main__":
    main()
