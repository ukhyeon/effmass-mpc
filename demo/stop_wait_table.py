# Design memo (public repo, 2026-12)
# Role: rebuild the stop-demo waiting distances of the README from the published gap series, on CPU.
# In/out: demo/stop/gap_series.csv + scene_final.json -> per-seed approach gaps, waiting distance per method, difference.
# Why: same approach rules as the original analysis (first leg skipped, full legs only, median of the last 2 s), no person files.
"""stop_wait_table.py - stop demo (head-on approach to the left forearm): waiting distance and difference from the published gap series.
Inputs : stop/gap_series.csv (per step of 6 runs: method, seed, step, t_s, goal_idx, near_min_m = the MPC's closest robot-sphere-to-person
         distance, 2 cm sphere buffer included), stop/scene_final.json (headon.target_idx = goal indices that are approaches).
Output : printed per seed the mean approach minimum gap of both methods and their difference, then the waiting distance per method.
Rule   : (the analysis of the simulation runs) a leg = steps with the same goal index; the first leg (home -> start) and legs back to the
         start are not approaches; only legs that end before the run ends count. Per approach: min gap = min near_min over the leg, waiting
         distance = median near_min over the last 2 s of the leg. Run value = mean approach min gap; difference = mean over seeds of
         (effmass - uniform); waiting distance of a method = median over all its approaches. Real surface gap = value + 0.02 m.
Usage  : python3 stop_wait_table.py"""
import csv, json, os
from collections import defaultdict
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def read_runs(path):
    rows = defaultdict(list)
    for r in csv.DictReader(open(path)):
        rows[(r["method"], int(r["seed"]))].append((float(r["t_s"]), int(r["goal_idx"]), float(r["near_min_m"])))
    return {k: (np.array([x[0] for x in v]), np.array([x[1] for x in v]), np.array([x[2] for x in v])) for k, v in rows.items()}


def approaches(t, gi, nm, targets):
    """(min gap, waiting distance) of every full approach leg of one run"""
    nm = np.where(nm < 1e3, nm, np.nan); cut = np.r_[0, np.nonzero(np.diff(gi))[0] + 1, len(gi)]; idx = np.arange(len(t)); out = []
    for n, (a, b) in enumerate(zip(cut[:-1], cut[1:])):
        if n == 0 or gi[a] not in targets or b >= len(t) or not np.isfinite(nm[a:b]).any():
            continue
        last = (t >= t[b - 1] - 2.0) & (idx >= a) & (idx < b)
        out.append((float(np.nanmin(nm[a:b])), float(np.nanmedian(nm[last]))))
    return out


def main():
    R = read_runs(os.path.join(HERE, "stop", "gap_series.csv")); targets = set(json.load(open(os.path.join(HERE, "stop", "scene_final.json")))["headon"]["target_idx"])
    run_val, waits = {}, defaultdict(list)
    for (m, s), (t, gi, nm) in sorted(R.items()):
        A = approaches(t, gi, nm, targets); run_val[(m, s)] = np.mean([a[0] for a in A]); waits[m] += [a[1] for a in A]
        print("%-8s seed %d: %2d approaches, mean min gap %.2f cm" % (m, s, len(A), 100 * run_val[(m, s)]))
    seeds = sorted({s for _, s in run_val}); d = [run_val[("effmass", s)] - run_val[("uniform", s)] for s in seeds]
    print("difference effmass - uniform (cm): %.1f (seeds %s)" % (100 * np.mean(d), " / ".join("%.1f" % (100 * x) for x in d)))
    for m in ("uniform", "effmass"):
        w = float(np.median(waits[m])); print("waiting distance %-8s %.1f cm (real gap %.1f cm)" % (m, 100 * w, 100 * w + 2.0))


if __name__ == "__main__":
    main()
