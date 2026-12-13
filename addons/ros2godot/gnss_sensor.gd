class_name GnssSensorROS
extends Node3D
## GNSS receiver whose antenna is this node. Publishes, through the channel bridge,
## sensor_msgs/NavSatFix (WGS-84, from the scene's GeoReference) on `topic_name` and,
## if `velocity_topic_name` is set, the antenna velocity in the ENU "map" frame as
## geometry_msgs/TwistWithCovarianceStamped.
## Error model per ENU axis: white noise + first-order Gauss-Markov bias (the slowly
## wandering error of a code-phase receiver). Reported covariance = white^2 + bias^2.

@export var ipc_id := "gnss"
@export var topic_name := "/gnss/fix"
@export var velocity_topic_name := "/gnss/vel"
@export var frame_id := "gnss_link"
@export var rate_hz := 10.0

@export_group("Noise")
## White position noise (1 sigma) per horizontal axis and vertically.
@export var horizontal_std_m := 0.8
@export var vertical_std_m := 1.5
## Gauss-Markov bias (1 sigma, steady state) per horizontal axis; vertical is twice this.
@export var bias_std_m := 0.5
@export var bias_time_constant_s := 120.0
@export var velocity_std_mps := 0.05
## 0 = derived from ipc_id.
@export var noise_seed := 0

var _geo: GeoReference
var _body: RigidBody3D
var _fix_pub: ChannelPublisherROS
var _vel_pub: ChannelPublisherROS
var _rng := RandomNumberGenerator.new()
var _bias := Vector3.ZERO      # ENU
var _accum := 0.0


func _ready() -> void:
	if Engine.is_editor_hint():
		return
	_geo = GeoReference.find(get_tree())
	if _geo == null:
		push_error("GnssSensorROS '%s': the scene needs a GeoReference node" % name)
		set_physics_process(false)
		return
	_body = _find_body()
	_rng.seed = noise_seed if noise_seed != 0 else hash(ipc_id)
	_bias = Vector3(_rng.randfn(0.0, bias_std_m), _rng.randfn(0.0, bias_std_m), _rng.randfn(0.0, 2.0 * bias_std_m))
	_fix_pub = _make_publisher(ipc_id, topic_name, frame_id, "navsatfix",
			["latitude_deg", "longitude_deg", "altitude_m", "variance_e", "variance_n", "variance_u", "status"])
	if velocity_topic_name != "":
		_vel_pub = _make_publisher(ipc_id + "_vel", velocity_topic_name, _geo.map_frame, "twist_enu",
				["v_e", "v_n", "v_u", "variance"])


func _physics_process(delta: float) -> void:
	# Gauss-Markov bias, advanced every tick: b' = -b / tau + w
	var a := exp(-delta / maxf(bias_time_constant_s, 1e-3))
	var q := sqrt(1.0 - a * a)
	_bias = Vector3(a * _bias.x + q * _rng.randfn(0.0, bias_std_m),
			a * _bias.y + q * _rng.randfn(0.0, bias_std_m),
			a * _bias.z + q * _rng.randfn(0.0, 2.0 * bias_std_m))
	_accum += delta
	if _accum + 1e-9 < 1.0 / maxf(rate_hz, 0.001):
		return
	_accum = 0.0
	var enu := _geo.world_to_enu(global_position)
	var noisy := enu + _bias + Vector3(_rng.randfn(0.0, horizontal_std_m), _rng.randfn(0.0, horizontal_std_m),
			_rng.randfn(0.0, vertical_std_m))
	var llh := _geo.enu_to_geodetic(noisy)
	var var_h := horizontal_std_m * horizontal_std_m + bias_std_m * bias_std_m
	var var_u := vertical_std_m * vertical_std_m + 4.0 * bias_std_m * bias_std_m
	_fix_pub.publish(PackedFloat64Array([llh[0], llh[1], llh[2], var_h, var_h, var_u, 0.0]))
	if _vel_pub:
		var v := _geo.world_vector_to_enu(_point_velocity()) + Vector3(_rng.randfn(0.0, velocity_std_mps),
				_rng.randfn(0.0, velocity_std_mps), _rng.randfn(0.0, velocity_std_mps))
		_vel_pub.publish(PackedFloat64Array([v.x, v.y, v.z, velocity_std_mps * velocity_std_mps]))


func _point_velocity() -> Vector3:
	if _body == null:
		return Vector3.ZERO
	var com := _body.global_transform * _body.center_of_mass
	return _body.linear_velocity + _body.angular_velocity.cross(global_position - com)


func _find_body() -> RigidBody3D:
	var n := get_parent()
	while n != null and not n is RigidBody3D:
		n = n.get_parent()
	return n as RigidBody3D


func _make_publisher(id: String, topic: String, frame: String, schema: String, names: Array) -> ChannelPublisherROS:
	var pub := ChannelPublisherROS.new()
	pub.name = "Channel_" + id
	pub.ipc_id = id
	pub.topic_name = topic
	pub.frame_id = frame
	pub.schema = schema
	pub.value_names = PackedStringArray(names)
	add_child(pub)
	return pub
