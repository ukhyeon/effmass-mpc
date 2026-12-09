# Design memo (public repo, 2026-12)
# Role: rebuild the main-demo bulge table of the README from the published TCP paths, on CPU.
# In/out: demo/main/tcp_paths.csv + scene_main_1.json -> printed table (no-person deviation, bulge per seed, mean difference).
# Why: anyone can check the published numbers without the person files or the GPU simulation.
"""bulge_table.py - main demo (pass beside the heavy side of the left elbow): the bulge-height table from the published TCP paths only.
Inputs : main/tcp_paths.csv (first-leg gripper paths, robot base frame, m; columns person, method, seed, step, t_s, x_m, y_m, z_m),
         main/scene_main_1.json (night.u = bulge direction, tcp_A / tcp_B), metrics_core.py (same folder, numpy only).
Output : printed table: no-person path deviation from the A-B line, per seed the bulge heights of uniform / effective-mass avoidance and
         their difference, one-arc / re-attach / stop checks, mean +- std over the fixed-person seeds.
Rule   : the no-person reference path is the mean of the no-person runs (metrics_core.polyline_mean); bulge = largest distance to it
         among points whose offset is within 60 deg of u (metrics_core.bulge_height).
Usage  : python3 bulge_table.py"""
import csv, json, os
from collections import defaultdict
import numpy as np
import metrics_core as MC

HERE = os.path.dirname(os.path.abspath(__file__))


def read_paths(path):
    """{(person, method, seed): (t, X)} in csv order"""
    rows = defaultdict(list)
    for r in csv.DictReader(open(path)):
        rows[(r["person"], r["method"], int(r["seed"]))].append((float(r["t_s"]), float(r["x_m"]), float(r["y_m"]), float(r["z_m"])))
    return {k: (np.array(v)[:, 0], np.array(v)[:, 1:]) for k, v in rows.items()}


def run_checks(t, X, base, u):
    h, kb = MC.bulge_height(X, base, u); arc = MC.one_arc(X, base, u)[0]; k_end = len(X) - 1
    return dict(bulge_cm=round(100 * h, 2), one_arc=bool(arc), reattach=bool(MC.reattach(X, base, kb, k_end)), stop=bool(MC.stopped(t, X, k_end)[0]),
                arrive_s=float(t[-1]))


def main():
    P = read_paths(os.path.join(HERE, "main", "tcp_paths.csv")); sc = json.load(open(os.path.join(HERE, "main", "scene_main_1.json")))
    u = np.array(sc["night"]["u"]); A = np.array(sc["tcp_A"]); B = np.array(sc["tcp_B"])
    none = [P[k][1] for k in sorted(P) if k[1] == "none"]; base = MC.polyline_mean(none)
    print("no-person path, max distance from the A-B line (cm): mean path %.2f, runs %s" % (
        100 * MC.line_deviation(base, A, B), ", ".join("%.2f" % (100 * MC.line_deviation(p, A, B)) for p in none)))
    print("%-6s %4s %8s %8s %8s %7s %7s %7s %13s" % ("person", "seed", "uniform", "effmass", "diff", "1 arc", "return", "stop", "arrive s u/e"))
    diffs, uni, eff = [], [], []
    for person, seed in sorted({(k[0], k[2]) for k in P if k[1] != "none"}):
        a = run_checks(*P[(person, "uniform", seed)], base, u); b = run_checks(*P[(person, "effmass", seed)], base, u); d = round(b["bulge_cm"] - a["bulge_cm"], 2)
        print("%-6s %4d %8.2f %8.2f %8.2f %7s %7s %7s %6.2f/%.2f" % (person, seed, a["bulge_cm"], b["bulge_cm"], d, a["one_arc"] and b["one_arc"],
                                                                   a["reattach"] and b["reattach"], a["stop"] or b["stop"], a["arrive_s"], b["arrive_s"]))
        if person == "fixed":
            diffs.append(d); uni.append(a["bulge_cm"]); eff.append(b["bulge_cm"])
    f = lambda v: "%.2f +- %.2f" % (np.mean(v), np.std(v, ddof=1))
    print("fixed person, %d seeds (cm, mean +- std): uniform %s, effmass %s, difference %s" % (len(diffs), f(uni), f(eff), f(diffs)))


if __name__ == "__main__":
    main()
