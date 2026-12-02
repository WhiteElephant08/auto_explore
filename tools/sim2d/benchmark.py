"""Compare frontier strategies in the 2-D simulator.

    python benchmark.py --seeds 3 --out results

Writes results/runs.csv, results/summary.md and results/coverage_<world>.png.
"""
import argparse
import csv
import os
import time
from multiprocessing import Pool

import numpy as np

import sim
import worlds

METHODS = {
    "nearest": {"strategy": "nearest"},
    "greedy(explore_lite)": {"strategy": "greedy"},
    "utility-no-hyst": {"strategy": "utility", "hysteresis": 1.0},
    "utility": {"strategy": "utility"},
    "tour(FUEL-style)": {"strategy": "tour"},
}
FIELDS = ["world", "seed", "method", "final_coverage", "t90", "t95", "d90",
          "d95", "explore_time", "total_time", "distance", "goals",
          "failed_goals", "finish_reason", "returned_home", "home_error",
          "collisions", "wall_s"]


def job(args):
    world_name, seed, method = args
    w = worlds.BUILDERS[world_name](seed)
    t = time.time()
    r = sim.run(w, planner_cfg=METHODS[method], seed=seed)
    r.update(seed=seed, method=method, wall_s=time.time() - t)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--worlds", default="arena,office,maze,hall")
    ap.add_argument("--methods", default=",".join(METHODS))
    ap.add_argument("--out", default="results")
    ap.add_argument("--procs", type=int, default=max(1, os.cpu_count() - 2))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    jobs = [(w, s, m) for w in a.worlds.split(",") for s in range(a.seeds)
            for m in a.methods.split(",")]
    with Pool(a.procs) as pool:
        runs = pool.map(job, jobs, chunksize=1)

    with open(os.path.join(a.out, "runs.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, FIELDS)
        wr.writeheader()
        for r in runs:
            wr.writerow({k: r[k] for k in FIELDS})

    lines = ["| world | method | t95 [s] | d95 [m] | explore done [s] | "
             "total incl. return [s] | final cov | home ok | failed goals |",
             "|---|---|---|---|---|---|---|---|---|"]
    for w in a.worlds.split(","):
        for m in a.methods.split(","):
            rs = [r for r in runs if r["world"] == w and r["method"] == m]
            f = lambda k: np.nanmean([r[k] for r in rs])
            lines.append("| %s | %s | %.0f | %.1f | %.0f | %.0f | %.3f | %d/%d | %.1f |" % (
                w, m, f("t95"), f("d95"), f("explore_time"), f("total_time"),
                f("final_coverage"), sum(r["returned_home"] for r in rs),
                len(rs), f("failed_goals")))
    summary = "\n".join(lines)
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write("Mean over %d seeds per world.\n\n" % a.seeds + summary + "\n")
    print(summary)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for w in a.worlds.split(","):
        fig, ax = plt.subplots(figsize=(6, 4))
        for m in a.methods.split(","):
            rs = [r for r in runs if r["world"] == w and r["method"] == m]
            T = max(r["log"][-1, 0] for r in rs)
            grid = np.linspace(0, T, 300)
            cov = np.mean([np.interp(grid, r["log"][:, 0], r["log"][:, 1])
                           for r in rs], axis=0)
            ax.plot(grid, cov, label=m)
        ax.set_xlabel("time [s]")
        ax.set_ylabel("coverage of reachable free space")
        ax.set_title(w)
        ax.grid(alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, "coverage_%s.png" % w), dpi=120)
        plt.close(fig)


if __name__ == "__main__":
    main()
