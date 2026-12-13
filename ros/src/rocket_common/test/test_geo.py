import math

from rocket_common.geo import LocalFrame, ecef_to_geodetic, geodetic_to_ecef

LZ1 = (28.485712, -80.542963, -26.0)


def test_ecef_round_trip():
    for lat, lon, h in [LZ1, (0.0, 0.0, 0.0), (89.9, 10.0, 1000.0), (-45.0, 170.0, 30000.0)]:
        back = ecef_to_geodetic(*geodetic_to_ecef(lat, lon, h))
        assert abs(back[0] - lat) < 1e-9 and abs(back[1] - lon) < 1e-9 and abs(back[2] - h) < 1e-4


def test_enu_round_trip_and_axes():
    f = LocalFrame(*LZ1)
    assert max(abs(v) for v in f.geodetic_to_enu(*LZ1)) < 1e-6
    for e, n, u in [(2000.0, -1500.0, 800.0), (0.0, 0.0, 100.0), (-5000.0, 5000.0, 0.0)]:
        lat, lon, h = f.enu_to_geodetic(e, n, u)
        assert all(abs(a - b) < 1e-4 for a, b in zip(f.geodetic_to_enu(lat, lon, h), (e, n, u)))
    lat, lon, _ = f.enu_to_geodetic(0.0, 1000.0, 0.0)          # 1 km north
    assert lat > LZ1[0] and abs(lon - LZ1[1]) < 1e-9
    assert abs((lat - LZ1[0]) * math.pi / 180 * 6.37e6 - 1000.0) < 10.0
    lat, lon, _ = f.enu_to_geodetic(1000.0, 0.0, 0.0)          # 1 km east
    assert lon > LZ1[1]
