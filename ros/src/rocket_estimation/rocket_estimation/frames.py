"""Sensor frames from the vehicle URDF (rocket_description), relative to base_link."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class UrdfFrames:
    def __init__(self, urdf):
        text = Path(urdf).read_text() if not str(urdf).lstrip().startswith("<") else urdf
        root = ET.fromstring(text)
        self.parent = {}
        for j in root.iter("joint"):
            child = j.find("child").get("link")
            o = j.find("origin")
            xyz = [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            self.parent[child] = (j.find("parent").get("link"), np.array(xyz), _rpy(*rpy))

    def in_base(self, link, base="base_link"):
        """(position, rotation) of `link` in `base`."""
        p, R = np.zeros(3), np.eye(3)
        while link != base:
            if link not in self.parent:
                raise KeyError(f"{link} is not below {base} in the URDF")
            par, xyz, rot = self.parent[link]
            p, R = xyz + rot @ p, rot @ R
            link = par
        return p, R
