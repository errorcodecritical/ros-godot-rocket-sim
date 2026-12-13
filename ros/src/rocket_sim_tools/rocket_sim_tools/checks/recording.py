"""Loading a recording folder made by `pixi run record`, shared by every check."""

import csv
import json
from functools import cached_property
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from rocket_sim_tools.paths import recordings_dir

# Godot -> ROS axes, as src/common/frames.h: ros = (x, -z, y).
M_GODOT_TO_ROS = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)


def find_run(path=None):
    """The recording at `path`, or the newest one with ground truth in recordings/."""
    if path:
        run = Path(path).expanduser().resolve()
        if not (run / "godot_truth.csv").exists():
            raise FileNotFoundError(f"{run} has no godot_truth.csv; is it a `pixi run record` folder?")
        return run
    runs = sorted(p for p in recordings_dir().glob("*/") if (p / "godot_truth.csv").exists())
    if not runs:
        raise FileNotFoundError(f"no recording with godot_truth.csv in {recordings_dir()}")
    return runs[-1]


def rms(e):
    """RMS of the vector norms of the rows of e, ignoring NaN."""
    return float(np.sqrt(np.nanmean(np.sum(np.atleast_2d(e) ** 2, axis=1))))


def stats(e):
    """'RMS x, median y, p99 z' of the error vector norms."""
    n = np.linalg.norm(np.atleast_2d(e), axis=1)
    n = n[np.isfinite(n)]
    if not len(n):
        return "n/a"
    return f"RMS {np.sqrt(np.mean(n ** 2)):.4f}, median {np.median(n):.4f}, p99 {np.percentile(n, 99):.4f}"


class Report:
    """Lines of a check report, plus the failures that decide the exit status."""

    def __init__(self, title):
        self.lines = [title]
        self.failures = []

    def out(self, text):
        self.lines.append(text)

    def fail(self, text):
        """Record a failure; it is also written into the report where it occurred."""
        self.failures.append(text)
        self.lines.append(text)

    @property
    def text(self):
        return "\n".join(self.lines) + "\n"


class Recording:
    """A recording folder: Godot meta, per-physics-tick ground truth and the ROS-side files."""

    # Ground-truth masks: body acceleration above this marks ground contact or an impact,
    # and samples within MARGIN_S of one are excluded from "airborne" statistics.
    # Airborne also needs the body AIRBORNE_MIN_HEIGHT above the lowest point of the run
    # (standing on the pad/ground), whatever the altitude reference of the recording.
    CONTACT_ACCEL = 60.0
    MARGIN_S = 0.5
    AIRBORNE_MIN_HEIGHT = 1.0

    def __init__(self, path):
        self.path = Path(path)
        self.name = self.path.name
        self.meta = json.loads((self.path / "godot_meta.json").read_text())
        self.truth = np.genfromtxt(self.path / "godot_truth.csv", delimiter=",", names=True, deletechars="")
        self.tick = 1.0 / float(self.meta["physics_ticks_per_second"])
        self.sim_ns = self.truth["sim_ns"].astype(np.int64)
        self.tick_ns = int(np.median(np.diff(self.sim_ns)))
        self.sim = (self.sim_ns - self.sim_ns[0]) * 1e-9
        self.gravity = float(self.meta["default_gravity"])
        self.g_world = np.array([0.0, -self.gravity, 0.0])          # Godot world axes
        self.v_world = self.cols("vx", "vy", "vz")
        self.w_world = self.cols("wx", "wy", "wz")
        self.speed = np.linalg.norm(self.v_world, axis=1)
        names = self.truth.dtype.names
        self.alt = self.truth["altitude_m"] if "altitude_m" in names else self.truth["py"]
        a_body = np.r_[0.0, np.linalg.norm(np.diff(self.v_world, axis=0), axis=1) / self.tick]
        margin = int(self.MARGIN_S / self.tick)
        near_contact = np.convolve((a_body > self.CONTACT_ACCEL).astype(float),
                                   np.ones(2 * margin + 1), mode="same") > 0
        self.free = (self.alt > np.min(self.alt) + self.AIRBORNE_MIN_HEIGHT) & ~near_contact
        self.moving = (self.speed > 0.05) | (np.linalg.norm(self.w_world, axis=1) > 0.01)

    def has(self, column):
        return column in self.truth.dtype.names

    def cols(self, *names):
        return np.column_stack([self.truth[n] for n in names])

    def sensor_pose(self, frame):
        """World position and rotation (Godot axes) of a sensor frame logged by TruthRecorder."""
        p = self.cols(*(f"{frame}.p{c}" for c in "xyz"))
        q = R.from_quat(self.cols(*(f"{frame}.q{c}" for c in "xyzw")))
        return p, q

    def sensor_velocity(self, frame):
        """World velocity of the sensor point, or None if the recording lacks it."""
        if not self.has(f"{frame}.vx"):
            return None
        return self.cols(*(f"{frame}.v{c}" for c in "xyz"))

    def sensors(self, cls):
        """Godot sensor nodes of a class (e.g. 'IMUSensorROS') from godot_meta.json."""
        return [s for s in self.meta.get("sensors", []) if s["class"] == cls]

    def tick_index(self, stamp_ns):
        """Index of the ground-truth tick at or after each stamp (clipped to the log)."""
        return np.clip(np.searchsorted(self.sim_ns, stamp_ns), 0, len(self.sim_ns) - 1)

    def in_span(self, stamp_ns):
        return (stamp_ns >= self.sim_ns[0]) & (stamp_ns <= self.sim_ns[-1])

    @cached_property
    def tf_static(self):
        """child -> (parent, translation, rotation) from the recorded /tf_static."""
        tf = {}
        path = self.path / "tf.csv"
        if path.exists():
            with open(path) as f:
                for r in csv.DictReader(f):
                    if r["topic"] == "/tf_static":
                        tf[r["child"]] = (r["parent"], np.array([float(r[k]) for k in ("tx", "ty", "tz")]),
                                          R.from_quat([float(r[k]) for k in ("qx", "qy", "qz", "qw")]))
        return tf

    def pose_in_base(self, frame, base="base_link"):
        """(translation, rotation) of `frame` in `base` through /tf_static, or None."""
        t, q = np.zeros(3), R.identity()
        seen = set()
        while frame != base:
            if frame not in self.tf_static or frame in seen:
                return None
            seen.add(frame)
            parent, tt, qq = self.tf_static[frame]
            t, q = qq.apply(t) + tt, qq * q
            frame = parent
        return t, q

    def output_dir(self):
        out = self.path / "check"
        out.mkdir(exist_ok=True)
        return out

    def render_stats(self):
        """(real-time factor, render fps, physics ticks per frame) from the tick wall-clock log."""
        usec = self.truth["ticks_usec"].astype(np.int64)
        gaps = np.diff(usec)
        new_frame = gaps > 2000                 # ticks of one frame run back-to-back (<2 ms apart)
        wall = (usec[-1] - usec[0]) * 1e-6
        sim = (self.sim_ns[-1] - self.sim_ns[0]) * 1e-9
        frames = int(np.sum(new_frame)) + 1
        per_frame = float(np.median(np.diff(np.where(np.r_[True, new_frame])[0])))
        return sim / wall, frames / wall, per_frame
