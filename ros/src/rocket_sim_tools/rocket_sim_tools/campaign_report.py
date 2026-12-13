#!/usr/bin/env python3
"""Report of a Godot test campaign (rocket/monte_carlo.gd writes recordings/montecarlo/<name>/):
outcome rates with 95 % intervals, touchdown percentiles against the safe limits,
what separates failures from successes, success against wind, the runs to look at, plots.

    pixi run campaign-report <name>        # writes report.md and montecarlo.png next to the runs
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

from rocket_common import vehicle as v
from rocket_guidance.mission import MissionConfig

from rocket_sim_tools.paths import recordings_dir

OUTCOMES = ("success", "target missed", "unsafe landing", "vehicle lost", "no lift-off")


def load(path):
    rows = []
    if path.exists():
        for line in path.read_text().splitlines():
            if line.strip():
                rows.append(json.loads(line))
    return rows


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, mid - half), min(1.0, mid + half))


def cmd_report(a):
    root = Path(a.root) / a.name
    rows = load(root / "runs.jsonl")
    if not rows:
        sys.exit(f"no runs in {root}")
    c = json.loads((root / "campaign.json").read_text())
    rows.sort(key=lambda r: r["run"])
    n = len(rows)
    cfg = MissionConfig()
    lines = [f"# Monte Carlo campaign `{a.name}`", "",
             f"{n} runs in Godot; seed {c['seed']}; targets {c['targets']}; wind U(0, {c['wind_max_mps']}) m/s "
             f"+ gusts {c['gust_sigma_mps']} m/s; cancel rate {c['cancel_rate']}; wind told to the guidance: "
             f"{'no' if c.get('wind_known_sigma_mps', -1) < 0 else 'yes, error %.1f m/s' % c['wind_known_sigma_mps']}.", "",
             "## Outcomes", "", "| Outcome | Runs | Share | 95 % interval |", "|---|---|---|---|"]
    for o in OUTCOMES:
        k = sum(r["outcome"] == o for r in rows)
        lo, hi = wilson(k, n)
        lines.append(f"| {o} | {k} | {100 * k / n:.1f} % | {100 * lo:.1f}-{100 * hi:.1f} % |")
    lost = sum(r["outcome"] == "vehicle lost" for r in rows)
    if lost == 0:
        lines += ["", f"No vehicle lost: loss probability below {100 * 3 / n:.1f} % (rule of three, 95 %)."]
    landed = [r for r in rows if "vz" in r]

    def col(key, rs=landed, f=lambda x: x):
        return np.array([f(r[key]) for r in rs if r.get(key) is not None], float)

    metrics = [("target miss [m]", col("target_miss_m", [r for r in rows if not r.get("cancelled") and "target_miss_m" in r]), cfg.tolerance_m, "le"),
               ("vertical speed [m/s]", col("vz", f=lambda x: -x), cfg.safe_vertical_mps, "le"),
               ("lateral speed [m/s]", col("vlat"), cfg.safe_lateral_mps, "le"),
               ("tilt [deg]", col("tilt_deg"), cfg.safe_tilt_deg, "le"),
               ("distance from pad centre [m]", col("offset"), cfg.pad_accuracy_m, "le"),
               ("propellant left [kg]", col("propellant_kg"), 700.0, "ge"),
               ("RCS gas left [kg]", col("gas_kg"), 30.0, "ge")]
    lines += ["", "## Touchdown and margins", "",
              "| Measure | Limit | Meets limit | p50 | p95 | p99 | worst |", "|---|---|---|---|---|---|---|"]
    for name, x, lim, sense in metrics:
        if len(x) == 0:
            continue
        worst = x.max() if sense == "le" else x.min()
        ok = "" if lim is None else (f"{100 * np.mean(x <= lim if sense == 'le' else x >= lim):.1f} %")
        q = np.percentile(x, [50, 95, 99] if sense == "le" else [50, 5, 1])
        lines.append(f"| {name} | {'' if lim is None else ('<= ' if sense == 'le' else '>= ') + format(lim, 'g')} | "
                     f"{ok} | {q[0]:.2f} | {q[1]:.2f} | {q[2]:.2f} | {worst:.2f} |")
    lines += ["", "(For the `>=` measures p95 and p99 are the 5th and 1st percentiles.)"]

    # sensitivity: which dispersions separate failures from successes
    feats = {"wind speed [m/s]": lambda d: math.hypot(*d["wind"][:2]),
             "thrust scale": lambda d: d["thrust_scale"], "aero scale": lambda d: d["aero_scale"],
             "ignition delay [s]": lambda d: d["ignition_delay_s"], "propellant load [kg]": lambda d: d["lox_kg"] + d["rp1_kg"],
             "target range [m]": lambda d: math.hypot(*d["target"][:2]), "apex [m]": lambda d: d["target"][2]}
    bad = [r for r in rows if r["outcome"] != "success"]
    good = [r for r in rows if r["outcome"] == "success"]
    if bad and good:
        lines += ["", "## What separates failures from successes", "",
                  "Standardised difference of means (failures minus successes), largest first.", "",
                  "| Dispersion | successes | failures | difference |", "|---|---|---|---|"]
        sens = []
        for name, fn in feats.items():
            xg = np.array([fn(r["dispersion"]) for r in good])
            xb = np.array([fn(r["dispersion"]) for r in bad])
            sd = np.std(np.concatenate([xg, xb])) or 1.0
            sens.append((abs(xb.mean() - xg.mean()) / sd, name, xg.mean(), xb.mean(), (xb.mean() - xg.mean()) / sd))
        for _, name, mg, mb, dd in sorted(sens, reverse=True):
            lines.append(f"| {name} | {mg:.3g} | {mb:.3g} | {dd:+.2f} |")
    # success vs wind
    w = np.array([math.hypot(*r["dispersion"]["wind"][:2]) for r in rows])
    ok = np.array([r["outcome"] == "success" for r in rows])
    edges = np.linspace(0, max(c["wind_max_mps"], 1e-6), 6)
    lines += ["", "## Success rate against steady wind", "", "| Wind [m/s] | Runs | Success |", "|---|---|---|"]
    for lo_, hi_ in zip(edges[:-1], edges[1:]):
        m = (w >= lo_) & (w < hi_ + (1e-9 if hi_ == edges[-1] else 0))
        if m.any():
            lines.append(f"| {lo_:.1f}-{hi_:.1f} | {m.sum()} | {100 * ok[m].mean():.0f} % |")
    # worst cases
    lines += ["", "## Runs to look at (repeat one in Godot with MonteCarloRunner.only_run = N)", "", "| Run | Outcome | Reasons | Wind [m/s] | Target |", "|---|---|---|---|---|"]
    def badness(r):
        order = {o: k for k, o in enumerate(OUTCOMES)}
        return (-order[r["outcome"]], -r.get("offset", 1e9))
    for r in sorted(rows, key=badness)[: a.worst]:
        d = r["dispersion"]
        lines.append(f"| {r['run']} | {r['outcome']} | {', '.join(r.get('reasons', [])) or (r.get('error', '').splitlines() or [''])[-1]} | "
                     f"{math.hypot(*d['wind'][:2]):.1f} | ({d['target'][0]:.0f}, {d['target'][1]:.0f}, {d['target'][2]:.0f}) |")
    text = "\n".join(lines) + "\n"
    (root / "report.md").write_text(text)
    print(text)
    if not a.no_plot:
        _plots(root, rows, cfg)


def _plots(root, rows, cfg):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not available: no plots)")
        return
    colors = {"success": "#1E8E3E", "target missed": "#1F6FD1", "unsafe landing": "#C77700",
              "vehicle lost": "#C5221F", "no lift-off": "#777777"}
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
    for o in OUTCOMES:
        rs = [r for r in rows if r["outcome"] == o and "x" in r]
        if rs:
            ax[0].scatter([r["x"] for r in rs], [r["y"] for r in rs], s=12, c=colors[o], label=f"{o} ({len(rs)})")
    for rad, ls in ((cfg.pad_accuracy_m, "--"), (v.PAD_RADIUS_M, ":")):
        ax[0].add_patch(plt.Circle((0, 0), rad, fill=False, ls=ls, color="0.4"))
    ax[0].set_aspect("equal")
    ax[0].set_title("Touchdown points (20 m limit, 43 m pad)")
    ax[0].set_xlabel("east [m]")
    ax[0].set_ylabel("north [m]")
    ax[0].legend(fontsize=8, loc="upper right")
    landed = [r for r in rows if "vz" in r]
    ax[1].scatter([r["vlat"] for r in landed], [-r["vz"] for r in landed], s=10,
                  c=[colors[r["outcome"]] for r in landed])
    ax[1].axvline(cfg.safe_lateral_mps, color="0.4", ls="--")
    ax[1].axhline(cfg.safe_vertical_mps, color="0.4", ls="--")
    ax[1].set_xlabel("lateral speed [m/s]")
    ax[1].set_ylabel("vertical speed [m/s]")
    ax[1].set_title("Touchdown speeds against the limits")
    w = [math.hypot(*r["dispersion"]["wind"][:2]) for r in landed]
    ax[2].scatter(w, [r["offset"] for r in landed], s=10, c=[colors[r["outcome"]] for r in landed])
    ax[2].axhline(cfg.pad_accuracy_m, color="0.4", ls="--")
    ax[2].set_xlabel("steady wind [m/s]")
    ax[2].set_ylabel("distance from pad centre [m]")
    ax[2].set_title("Landing error against wind")
    fig.tight_layout()
    fig.savefig(root / "montecarlo.png", dpi=110)
    print(f"plots: {root / 'montecarlo.png'}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", help="campaign name (folder under recordings/montecarlo)")
    ap.add_argument("--root", default=None, help="campaign root (default recordings/montecarlo)")
    ap.add_argument("--worst", type=int, default=10)
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args(argv)
    a.root = a.root or str(recordings_dir() / "montecarlo")
    cmd_report(a)


if __name__ == "__main__":
    sys.exit(main())
