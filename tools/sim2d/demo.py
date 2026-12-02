"""Visualise one exploration run: GIF of the mapping process, final map,
coverage curve.

    python demo.py --world office --strategy tour --out demo_out

Colours: white free, black wall, grey unknown, blue trail, orange frontier
cells, green candidate goals, red current goal, purple start, blue square robot.
"""
import argparse
import os

import numpy as np
from PIL import Image, ImageDraw

import sim
import worlds


def annotate(img, text):
    im = Image.fromarray(img)
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, 8 * len(text) + 8, 16], fill=(255, 255, 255))
    d.text((4, 2), text, fill=(0, 0, 0))
    return im


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="office", choices=sorted(worlds.BUILDERS))
    ap.add_argument("--strategy", default="tour")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--time_limit", type=float, default=0.0)
    ap.add_argument("--frame_period", type=float, default=5.0)
    ap.add_argument("--out", default="demo_out")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    w = worlds.BUILDERS[a.world](a.seed)
    r = sim.run(w, planner_cfg={"strategy": a.strategy}, seed=a.seed,
                time_limit=a.time_limit, frame_period=a.frame_period)
    frames = [annotate(img, "t=%4.0fs cov=%5.1f%% %s" % (t, 100 * c, s))
              for t, c, s, img in r["frames"]]
    tag = "%s_%s" % (a.world, a.strategy)
    frames[0].save(os.path.join(a.out, tag + ".gif"), save_all=True,
                   append_images=frames[1:] + [frames[-1]] * 10,
                   duration=120, loop=0)
    frames[-1].save(os.path.join(a.out, tag + "_final.png"))
    truth = np.where(w.occ, 0, 255).astype(np.uint8)[::-1]
    Image.fromarray(truth).resize((truth.shape[1] * 2, truth.shape[0] * 2),
                                  Image.NEAREST).save(
        os.path.join(a.out, a.world + "_ground_truth.png"))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    log = r["log"]
    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.plot(log[:, 0], 100 * log[:, 1])
    if np.isfinite(r["explore_time"]):
        ax.axvline(r["explore_time"], color="r", ls="--", label="explored, returning")
        ax.legend()
    ax.set_xlabel("time [s]")
    ax.set_ylabel("coverage [%]")
    ax.set_title("%s / %s" % (a.world, a.strategy))
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, tag + "_coverage.png"), dpi=120)
    keys = ("final_coverage", "t90", "t95", "explore_time", "total_time",
            "distance", "goals", "failed_goals", "finish_reason",
            "returned_home", "home_error", "collisions")
    print(", ".join("%s=%s" % (k, round(r[k], 3) if isinstance(r[k], float)
                               else r[k]) for k in keys))
    print("written to", os.path.abspath(a.out))


if __name__ == "__main__":
    main()
