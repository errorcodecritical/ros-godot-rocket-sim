"""WGS-84 geodesy and the local East-North-Up frame of the launch site.

The simulation's "map" frame is ENU with its origin at the landing-pad centre
(rocket_bringup/config/site.yaml; Godot's GeoReference node holds the same values).
Godot -> ENU is src/common/frames.h: ENU (e, n, u) = Godot (x, -z, y) relative to the
GeoReference node. Exact ellipsoidal conversions (no flat-earth approximation), so
latitude/longitude targets map correctly over the whole mission envelope.
"""

import math

A = 6378137.0                    # WGS-84 semi-major axis [m]
F = 1.0 / 298.257223563          # flattening
E2 = F * (2.0 - F)               # first eccentricity squared
B = A * (1.0 - F)
EP2 = (A * A - B * B) / (B * B)  # second eccentricity squared


def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    return ((n + h) * c * math.cos(lon), (n + h) * c * math.sin(lon), (n * (1.0 - E2) + h) * s)


def ecef_to_geodetic(x, y, z):
    """Bowring's method; sub-millimetre over the atmosphere."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    theta = math.atan2(z * A, p * B)
    st, ct = math.sin(theta), math.cos(theta)
    lat = math.atan2(z + EP2 * B * st ** 3, p - E2 * A * ct ** 3)
    s = math.sin(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    h = p / math.cos(lat) - n if abs(math.cos(lat)) > 1e-12 else abs(z) - B
    return math.degrees(lat), math.degrees(lon), h


def _rotation(lat_deg, lon_deg):
    """Rows: ENU unit vectors in ECEF."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))


class LocalFrame:
    """ENU frame at a geodetic origin."""

    def __init__(self, lat_deg, lon_deg, h):
        self.lat, self.lon, self.h = lat_deg, lon_deg, h
        self.origin = geodetic_to_ecef(lat_deg, lon_deg, h)
        self.r = _rotation(lat_deg, lon_deg)

    @classmethod
    def from_site(cls, site):
        """From a site dict (rocket_bringup/config/site.yaml keys)."""
        return cls(site["latitude_deg"], site["longitude_deg"], site["ellipsoid_height_m"])

    def geodetic_to_enu(self, lat_deg, lon_deg, h):
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, h)
        d = (x - self.origin[0], y - self.origin[1], z - self.origin[2])
        return tuple(sum(row[i] * d[i] for i in range(3)) for row in self.r)

    def enu_to_geodetic(self, e, n, u):
        d = [self.r[0][i] * e + self.r[1][i] * n + self.r[2][i] * u for i in range(3)]
        return ecef_to_geodetic(self.origin[0] + d[0], self.origin[1] + d[1], self.origin[2] + d[2])
