"""Check a recording against Godot ground truth.

    pixi run check                          # every check, newest recording
    pixi run check imu                      # one check
    pixi run check cameras recordings/<run>
    pixi run check imu --imu a b --no-plots
    pixi run check actuators
    pixi run check sensors
    pixi run check mission                  # hop / FlyMission flight: target, touchdown

Reports (and IMU figures) go to <run>/check/. Exit status 1 if any check fails.
"""

import argparse
import sys

from . import actuators, cameras, flight, imu, sensors
from .recording import Recording, find_run

CHECKS = ("imu", "cameras", "actuators", "sensors", "mission")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="check", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("targets", nargs="*", metavar="[CHECK ...] [RUN]",
                        help=f"checks to run ({', '.join(CHECKS)}, or all; default all) "
                             f"and the recording folder (default: newest in recordings/)")
    parser.add_argument("--imu", nargs="+", default=None, metavar="ID", help="IMU ids to check, e.g. a b c")
    parser.add_argument("--no-plots", action="store_true", help="skip the figures")
    args = parser.parse_args(argv)

    selected = [t for t in args.targets if t in CHECKS or t == "all"]
    paths = [t for t in args.targets if t not in selected]
    if len(paths) > 1:
        parser.error(f"one recording at a time (got {', '.join(paths)})")
    if not selected or "all" in selected:
        selected = list(CHECKS)
    try:
        rec = Recording(find_run(paths[0] if paths else None))
    except FileNotFoundError as exc:
        parser.error(str(exc))

    plt = None
    if any(c in selected for c in ("imu", "actuators", "mission")) and not args.no_plots:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

    failures = 0
    out_dir = rec.output_dir()
    for name in CHECKS:
        if name not in selected:
            continue
        if name == "imu":
            report = imu.run(rec, args.imu, plt)
        elif name == "cameras":
            report = cameras.run(rec)
        elif name == "actuators":
            report = actuators.run(rec, plt)
        elif name == "sensors":
            report = sensors.run(rec)
        else:
            report = flight.run(rec, plt)
        (out_dir / f"{name}_report.txt").write_text(report.text)
        print(report.text)
        failures += len(report.failures)
    print(f"{'All checks passed' if not failures else f'{failures} check(s) FAILED'}; reports in {out_dir}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
