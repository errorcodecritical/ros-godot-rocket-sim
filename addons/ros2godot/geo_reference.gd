class_name GeoReference
extends Node3D
## Anchors the Godot world to the Earth: this node's global position is the origin of
## the local East-North-Up "map" frame (the landing-pad centre) at the given WGS-84
## coordinates. Axes follow src/common/frames.h: ENU (e, n, u) = Godot (x, -z, y).
## Sensors (GNSS, barometer) and ground truth find it through the "geo_reference" group.
## Keep the values in sync with ros/src/rocket_bringup/config/site.yaml.

@export var latitude_deg := 28.485712
@export var longitude_deg := -80.542963
## WGS-84 ellipsoidal height of this node (what GNSS reports).
@export var ellipsoid_height_m := -26.0
## Height of this node above mean sea level (used for the ISA atmosphere).
@export var msl_height_m := 3.0
@export var map_frame := "map"

const A := 6378137.0
const F := 1.0 / 298.257223563
const E2 := F * (2.0 - F)

var _origin_ecef := PackedFloat64Array([0.0, 0.0, 0.0])
var _rot := PackedFloat64Array()   # rows: E, N, U unit vectors in ECEF


func _enter_tree() -> void:
	add_to_group(&"geo_reference")
	_update()


func _update() -> void:
	_origin_ecef = geodetic_to_ecef(latitude_deg, longitude_deg, ellipsoid_height_m)
	var lat := deg_to_rad(latitude_deg)
	var lon := deg_to_rad(longitude_deg)
	var sl := sin(lat)
	var cl := cos(lat)
	var so := sin(lon)
	var co := cos(lon)
	_rot = PackedFloat64Array([-so, co, 0.0, -sl * co, -sl * so, cl, cl * co, cl * so, sl])


## The GeoReference in the scene, or null.
static func find(tree: SceneTree) -> GeoReference:
	return tree.get_first_node_in_group(&"geo_reference") as GeoReference if tree else null


## Godot world position -> ENU metres relative to this node.
func world_to_enu(p: Vector3) -> Vector3:
	var d := p - global_position
	return Vector3(d.x, -d.z, d.y)


## Godot world direction (velocity, ...) -> ENU.
func world_vector_to_enu(v: Vector3) -> Vector3:
	return Vector3(v.x, -v.z, v.y)


## Height above mean sea level of a Godot world position (flat-earth, fine for the ISA).
func msl_altitude(p: Vector3) -> float:
	return msl_height_m + (p.y - global_position.y)


## ENU -> [latitude_deg, longitude_deg, ellipsoidal height], exact WGS-84.
func enu_to_geodetic(enu: Vector3) -> PackedFloat64Array:
	var e := float(enu.x)
	var n := float(enu.y)
	var u := float(enu.z)
	var x := _origin_ecef[0] + _rot[0] * e + _rot[3] * n + _rot[6] * u
	var y := _origin_ecef[1] + _rot[1] * e + _rot[4] * n + _rot[7] * u
	var z := _origin_ecef[2] + _rot[2] * e + _rot[5] * n + _rot[8] * u
	return ecef_to_geodetic(x, y, z)


func world_to_geodetic(p: Vector3) -> PackedFloat64Array:
	return enu_to_geodetic(world_to_enu(p))


static func geodetic_to_ecef(lat_deg: float, lon_deg: float, h: float) -> PackedFloat64Array:
	var lat := deg_to_rad(lat_deg)
	var lon := deg_to_rad(lon_deg)
	var s := sin(lat)
	var n := A / sqrt(1.0 - E2 * s * s)
	return PackedFloat64Array([(n + h) * cos(lat) * cos(lon), (n + h) * cos(lat) * sin(lon),
			(n * (1.0 - E2) + h) * s])


## Bowring's method (sub-millimetre in the atmosphere).
static func ecef_to_geodetic(x: float, y: float, z: float) -> PackedFloat64Array:
	var b := A * (1.0 - F)
	var ep2 := (A * A - b * b) / (b * b)
	var lon := atan2(y, x)
	var p := sqrt(x * x + y * y)
	var theta := atan2(z * A, p * b)
	var st := sin(theta)
	var ct := cos(theta)
	var lat := atan2(z + ep2 * b * st * st * st, p - E2 * A * ct * ct * ct)
	var s := sin(lat)
	var n := A / sqrt(1.0 - E2 * s * s)
	var h := p / cos(lat) - n
	return PackedFloat64Array([rad_to_deg(lat), rad_to_deg(lon), h])
