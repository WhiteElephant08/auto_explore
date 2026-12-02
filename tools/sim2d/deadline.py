"""Coverage reached under a time limit (with return home), per strategy.

    python deadline.py --limits 150,300 --seeds 3
"""
import argparse
import os
from multiprocessing import Pool

import numpy as np

import sim
import worlds

METHODS = {
    "nearest": {"strategy": "nearest"},
    "utility": {"strategy": "utility"},
    "tour(no budget)": {"strategy": "tour"},
    "tour+budget": {"strategy": "tour"},
    "tour+budget x2": {"strategy": "tour", "budget_factor": 2.0},
    "tour+budget x3": {"strategy": "tour", "budget_factor": 3.0},
}


def job(a):
    wname, seed, method, limit = a
    w = worlds.BUILDERS[wname](seed)
    r = sim.run(w, planner_cfg=METHODS[method], time_limit=limit,
                seed=seed, no_budget=(method == "tour(no budget)"))
    return wname, seed, method, limit, r["final_coverage"], r["returned_home"], r["total_time"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", default="office,hall,maze")
    ap.add_argument("--limits", default="150,300")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--procs", type=int, default=10)
    ap.add_argument("--methods", default=",".join(METHODS))
    ap.add_argument("--out", default="results/deadline.md")
    a = ap.parse_args()
    jobs = [(w, s, m, float(l)) for w in a.worlds.split(",")
            for l in a.limits.split(",") for s in range(a.seeds)
            for m in a.methods.split(",")]
    with Pool(a.procs) as p:
        rows = p.map(job, jobs, chunksize=1)
    lines = ["| world | limit [s] | method | coverage at end | home ok | max total time [s] |",
             "|---|---|---|---|---|---|"]
    for w in a.worlds.split(","):
        for l in a.limits.split(","):
            for m in a.methods.split(","):
                rs = [r for r in rows if r[0] == w and r[3] == float(l) and r[2] == m]
                lines.append("| %s | %s | %s | %.3f | %d/%d | %.0f |" % (
                    w, l, m, np.mean([r[4] for r in rs]), sum(r[5] for r in rs),
                    len(rs), max(r[6] for r in rs)))
    txt = "\n".join(lines)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("Mean over %d seeds; exploration must leave time to drive home.\n\n" % a.seeds + txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
