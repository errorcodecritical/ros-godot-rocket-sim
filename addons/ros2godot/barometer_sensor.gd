class_name BarometerSensorROS
extends Node3D
## Static-pressure port at this node: publishes sensor_msgs/FluidPressure (Pa) through
## the channel bridge. Pressure comes from the ISA atmosphere at this node's height above
## mean sea level (GeoReference), from the body's `atmosphere()` if it has one (so wind,
## density scaling and the vehicle's own model agree). Error: white noise + Gauss-Markov
## bias (drift, temperature effects).

@export var ipc_id := "baro"
@export var topic_name := "/baro/pressure"
@export var frame_id := "static_pressure_link"
@export var rate_hz := 50.0

@export_group("Noise")
## 1 Pa is about 8 cm of altitude near sea level.
@export var pressure_std_pa := 2.0
@export var pressure_bias_std_pa := 5.0
@export var bias_time_constant_s := 300.0
@export var noise_seed := 0

var _geo: GeoReference
var _atmosphere_owner: Node
var _pub: ChannelPublisherROS
var _rng := RandomNumberGenerator.new()
var _bias := 0.0
var _accum := 0.0


func _ready() -> void:
	if Engine.is_editor_hint():
		return
	_geo = GeoReference.find(get_tree())
	if _geo == null:
		push_error("BarometerSensorROS '%s': the scene needs a GeoReference node" % name)
		set_physics_process(false)
		return
	var n := get_parent()
	while n != null and not n.has_method("atmosphere"):
		n = n.get_parent()
	_atmosphere_owner = n
	_rng.seed = noise_seed if noise_seed != 0 else hash(ipc_id)
	_bias = _rng.randfn(0.0, pressure_bias_std_pa)
	_pub = ChannelPublisherROS.new()
	_pub.name = "Channel_" + ipc_id
	_pub.ipc_id = ipc_id
	_pub.topic_name = topic_name
	_pub.frame_id = frame_id
	_pub.schema = "fluid_pressure"
	_pub.value_names = PackedStringArray(["pressure_pa", "variance"])
	add_child(_pub)


func _physics_process(delta: float) -> void:
	var a := exp(-delta / maxf(bias_time_constant_s, 1e-3))
	_bias = a * _bias + sqrt(1.0 - a * a) * _rng.randfn(0.0, pressure_bias_std_pa)
	_accum += delta
	if _accum + 1e-9 < 1.0 / maxf(rate_hz, 0.001):
		return
	_accum = 0.0
	var h := _geo.msl_altitude(global_position)
	var p := float(_atmosphere_owner.call("atmosphere", h)["p"]) if _atmosphere_owner else isa_pressure(h)
	p += _bias + _rng.randfn(0.0, pressure_std_pa)
	var variance := pressure_std_pa * pressure_std_pa + pressure_bias_std_pa * pressure_bias_std_pa
	_pub.publish(PackedFloat64Array([p, variance]))


## ISA troposphere (0-11 km), for scenes without a body atmosphere model.
static func isa_pressure(h: float) -> float:
	return 101325.0 * pow(1.0 - 0.0065 * h / 288.15, 9.80665 / (287.053 * 0.0065))
