"""Where the project and its recordings are, independent of where this package is installed."""

import os
from pathlib import Path


def project_root():
    """The Godot project folder: $ROCKET_SIM_ROOT, else pixi's project root, else the
    nearest folder above the working directory that holds project.godot, else the cwd."""
    for key in ("ROCKET_SIM_ROOT", "PIXI_PROJECT_ROOT"):
        if os.environ.get(key):
            return Path(os.environ[key]).resolve()
    cwd = Path.cwd().resolve()
    for folder in (cwd, *cwd.parents):
        if (folder / "project.godot").exists():
            return folder
    return cwd


def recordings_dir():
    """Parent folder of all recordings: $ROCKET_SIM_RECORDINGS or <project>/recordings."""
    env = os.environ.get("ROCKET_SIM_RECORDINGS")
    return Path(env).resolve() if env else project_root() / "recordings"


def godot_physics_rate_hz(default=300.0):
    """physics/common/physics_ticks_per_second of the Godot project (the simulation's 1/dt)."""
    try:
        for line in (project_root() / "project.godot").read_text().splitlines():
            if line.strip().startswith("common/physics_ticks_per_second="):
                return float(line.split("=", 1)[1])
    except OSError:
        pass
    return float(default)
