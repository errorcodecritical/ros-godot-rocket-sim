class_name RangeSensorROS
extends RayCast3D
## Single-beam range sensor (radar altimeter, laser rangefinder) along this RayCast3D's
## target_position. Publishes sensor_msgs/Range through the channel bridge: the distance
## to the first hit, or +inf when nothing is within range (REP 117). The URDF link named
## by `frame_id` must have its x axis along the beam. Error: white noise with a constant
## and a range-proportional part.

@export var ipc_id := "range"
@export var topic_name := "/range"
@export var frame_id := "range_link"
@export var rate_hz := 20.0
@export var min_range := 0.3
## Range message radiation_type (0 ultrasound, 1 infrared; radar uses 1).
@export var radiation_type := 1
@export var field_of_view_rad := 0.05

@export_group("Noise")
@export var range_std_m := 0.05
@export var range_std_fraction := 0.002
@export var noise_seed := 0

var _pub: ChannelPublisherROS
var _rng := RandomNumberGenerator.new()
var _accum := 0.0


func _ready() -> void:
	if Engine.is_editor_hint():
		return
	_rng.seed = noise_seed if noise_seed != 0 else hash(ipc_id)
	_pub = ChannelPublisherROS.new()
	_pub.name = "Channel_" + ipc_id
	_pub.ipc_id = ipc_id
	_pub.topic_name = topic_name
	_pub.frame_id = frame_id
	_pub.schema = "range"
	_pub.value_names = PackedStringArray(["range_m", "min_range_m", "max_range_m", "field_of_view_rad",
			"radiation_type"])
	add_child(_pub)


func _physics_process(delta: float) -> void:
	_accum += delta
	if _accum + 1e-9 < 1.0 / maxf(rate_hz, 0.001):
		return
	_accum = 0.0
	force_raycast_update()
	var max_range := target_position.length() * global_basis.get_scale().x
	var r := INF
	if is_colliding():
		var d := global_position.distance_to(get_collision_point())
		if d >= min_range:
			r = d + _rng.randfn(0.0, range_std_m + range_std_fraction * d)
	_pub.publish(PackedFloat64Array([r, min_range, max_range, field_of_view_rad, radiation_type]))
