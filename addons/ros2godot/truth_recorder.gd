class_name TruthRecorder
extends Node
## Ground-truth logger driven by `rocket_sim_tools record` (`pixi run record`).
##
## Idle until the recorder publishes /dev/shm/ros2godot_record.json, then writes
## one CSV row per physics tick into <dir>/godot_truth.csv:
##   * target body: global position, orientation (quaternion), linear/angular
##     velocity (world frame) and every numeric entry of its `telemetry` dictionary,
##   * every sensor node (SENSOR_CLASSES, native or GDScript class_name): global pose and,
##     when the target is a RigidBody3D, the physics engine's velocity of the sensor point,
##   * every TfFrame node: local rotation relative to its parent node (joint angles).
## `sim_ns` accumulates physics delta exactly like GodotClockSource, so it lines up
## with /clock and the ROS message stamps. Static information (sensor settings,
## project physics settings, node paths) goes to <dir>/godot_meta.json.
## Stops when the request file disappears or its heartbeat is older than 3 s.

const REQUEST_PATH := "/dev/shm/ros2godot_record.json"
const SENSOR_CLASSES: Array[String] = ["IMUSensorROS", "CameraSensorROS", "LiDARSensorROS",
	"GnssSensorROS", "BarometerSensorROS", "RangeSensorROS"]
const SENSOR_PROPERTIES: Array[String] = [
	"ipc_id", "topic_name", "frame_id", "update_rate_hz", "stream_rate_hz",
	"scan_frequency_hz", "gravity", "use_project_gravity", "use_body_velocity",
	"orientation_noise_std", "angular_velocity_noise_std", "linear_acceleration_noise_std", "noise_seed",
	"vertical_channels", "horizontal_steps",
	"min_vertical_angle_deg", "max_vertical_angle_deg", "max_range", "fov", "near", "far",
	"keep_aspect", "projection",
	"rate_hz", "horizontal_std_m", "vertical_std_m", "bias_std_m", "bias_time_constant_s",
	"velocity_std_mps", "pressure_std_pa", "pressure_bias_std_pa", "min_range", "range_std_m",
	"range_std_fraction", "field_of_view_rad", "velocity_topic_name",
]
const HEARTBEAT_TIMEOUT_S := 3.0

## Body whose ground truth is logged (normally the rocket).
@export var target_path: NodePath
## Write every Nth physics tick (1 = every tick).
@export_range(1, 100) var decimation := 1
## How often to check for a recording request, in seconds.
@export var poll_interval_s := 0.5

var _sim_ns := 0
var _tick := 0
var _rows := 0
var _poll_elapsed := 0.0
var _session := ""
var _dir := ""
var _file: FileAccess
var _target: Node3D
var _sensors: Array[Node3D] = []
var _frames: Array[Node3D] = []
var _telemetry_keys: Array[String] = []
var _start_sim_ns := 0


func _ready() -> void:
	process_physics_priority = 1000  # after physics scripts and sensors
	_target = get_node_or_null(target_path) as Node3D
	if _target == null:
		push_warning("TruthRecorder: target_path does not point to a Node3D")


func _exit_tree() -> void:
	_stop()


func _process(delta: float) -> void:
	_poll_elapsed += delta
	if _poll_elapsed < poll_interval_s:
		return
	_poll_elapsed = 0.0
	var request := _read_request()
	var session: String = request.get("session", "")
	if session != _session:
		_stop()
		if session != "":
			_start(session, request.get("dir", ""))


func _physics_process(delta: float) -> void:
	_sim_ns += roundi(delta * 1.0e9)
	if _file == null:
		return
	_tick += 1
	if _tick % decimation != 0:
		return
	_file.store_line(",".join(_row()))
	_rows += 1


# ------------------------------------------------------------------ request handling
func _read_request() -> Dictionary:
	if not FileAccess.file_exists(REQUEST_PATH):
		return {}
	var data = JSON.parse_string(FileAccess.get_file_as_string(REQUEST_PATH))
	if not data is Dictionary:
		return {}
	var age := Time.get_unix_time_from_system() - float(data.get("heartbeat", 0.0))
	if age > HEARTBEAT_TIMEOUT_S:
		return {}
	return data


func _start(session: String, dir: String) -> void:
	if dir == "" or _target == null:
		return
	DirAccess.make_dir_recursive_absolute(dir)
	_file = FileAccess.open(dir.path_join("godot_truth.csv"), FileAccess.WRITE)
	if _file == null:
		push_error("TruthRecorder: cannot write to %s (%s)" % [dir, error_string(FileAccess.get_open_error())])
		return
	_session = session
	_dir = dir
	_tick = 0
	_rows = 0
	_start_sim_ns = _sim_ns
	_collect_nodes()
	_telemetry_keys = _numeric_telemetry_keys()
	_file.store_line(",".join(_header()))
	_write_meta(false)
	print("TruthRecorder: recording ground truth to ", dir)


func _stop() -> void:
	if _file != null:
		_file.close()
		_file = null
		_write_meta(true)
		print("TruthRecorder: wrote %d rows" % _rows)
	_session = ""


func _collect_nodes() -> void:
	_sensors.clear()
	_frames.clear()
	var stack: Array[Node] = [get_tree().current_scene]
	while not stack.is_empty():
		var node: Node = stack.pop_back()
		if node is Node3D:
			if _sensor_class(node) in SENSOR_CLASSES:
				_sensors.append(node)
			elif node is TfFrame and String(node.get("frame_id")) != "":
				_frames.append(node)
		for child in node.get_children():
			stack.append(child)
	_sensors.sort_custom(func(a, b): return String(a.get_path()) < String(b.get_path()))
	_frames.sort_custom(func(a, b): return String(a.get("frame_id")) < String(b.get("frame_id")))


func _numeric_telemetry_keys() -> Array[String]:
	var keys: Array[String] = []
	var telemetry = _target.get("telemetry")
	if telemetry is Dictionary:
		for key in telemetry:
			var value = telemetry[key]
			if value is float or value is int or value is Vector3:
				keys.append(String(key))
	keys.sort()
	return keys


# ------------------------------------------------------------------ row layout
func _column_name(node: Node) -> String:
	var label := String(node.get("frame_id")) if node.get("frame_id") else String(node.name)
	return label.replace(",", "_").replace(" ", "_")


func _header() -> PackedStringArray:
	var h := PackedStringArray(["sim_ns", "ticks_usec",
		"px", "py", "pz", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"])
	var telemetry: Dictionary = _target.get("telemetry") if _target.get("telemetry") is Dictionary else {}
	for key in _telemetry_keys:
		if telemetry.get(key) is Vector3:
			h.append_array([key + "_x", key + "_y", key + "_z"])
		else:
			h.append(key)
	var with_velocity := _target is RigidBody3D
	for s in _sensors:
		var n := _column_name(s)
		for c in ["px", "py", "pz", "qx", "qy", "qz", "qw"]:
			h.append("%s.%s" % [n, c])
		if with_velocity:
			for c in ["vx", "vy", "vz"]:
				h.append("%s.%s" % [n, c])
	for f in _frames:
		var n := _column_name(f)
		for c in ["qx", "qy", "qz", "qw"]:
			h.append("%s.local_%s" % [n, c])
	return h


func _num(v: float) -> String:
	return String.num(v, 6)


func _append_vec(row: PackedStringArray, v: Vector3) -> void:
	row.append_array([_num(v.x), _num(v.y), _num(v.z)])


func _append_quat(row: PackedStringArray, q: Quaternion) -> void:
	row.append_array([_num(q.x), _num(q.y), _num(q.z), _num(q.w)])


func _row() -> PackedStringArray:
	var row := PackedStringArray([str(_sim_ns), str(Time.get_ticks_usec())])
	var xf := _target.global_transform
	_append_vec(row, xf.origin)
	_append_quat(row, xf.basis.get_rotation_quaternion())
	var body := _target as RigidBody3D
	if body != null:
		_append_vec(row, body.linear_velocity)
		_append_vec(row, body.angular_velocity)
	else:
		row.append_array(["", "", "", "", "", ""])
	var telemetry = _target.get("telemetry")
	for key in _telemetry_keys:
		var value = telemetry.get(key, 0.0) if telemetry is Dictionary else 0.0
		if value is Vector3:
			_append_vec(row, value)
		else:
			row.append(_num(float(value)))
	var state: PhysicsDirectBodyState3D = null
	if body != null:
		state = PhysicsServer3D.body_get_direct_state(body.get_rid())
	for s in _sensors:
		var sxf := s.global_transform
		_append_vec(row, sxf.origin)
		_append_quat(row, sxf.basis.get_rotation_quaternion())
		if body != null:
			# Same call IMUSensorROS uses: point velocity relative to the body origin, global axes.
			var v := Vector3.ZERO
			if state != null:
				v = state.get_velocity_at_local_position(sxf.origin - state.transform.origin)
			_append_vec(row, v)
	for f in _frames:
		_append_quat(row, f.transform.basis.get_rotation_quaternion())
	return row


# ------------------------------------------------------------------ metadata
func _xf_dict(xf: Transform3D) -> Dictionary:
	var q := xf.basis.get_rotation_quaternion()
	return {"origin": [xf.origin.x, xf.origin.y, xf.origin.z],
		"quat_xyzw": [q.x, q.y, q.z, q.w], "scale": [xf.basis.get_scale().x,
		xf.basis.get_scale().y, xf.basis.get_scale().z]}


## Native class, or the class_name of an attached GDScript.
func _sensor_class(node: Node) -> String:
	var script := node.get_script() as Script
	if script != null and script.get_global_name() != &"":
		return String(script.get_global_name())
	return node.get_class()


## Exported settings of nodes in the "truth_meta" group (e.g. RocketActuators), by node name.
func _components_meta() -> Dictionary:
	var out := {}
	for node in get_tree().get_nodes_in_group(&"truth_meta"):
		var props := {}
		for p in node.get_property_list():
			if p["usage"] & PROPERTY_USAGE_SCRIPT_VARIABLE and p["usage"] & PROPERTY_USAGE_STORAGE:
				var v = node.get(p["name"])
				if v is float or v is int or v is bool or v is String:
					props[p["name"]] = v
		out[String(node.name)] = {"path": String(node.get_path()), "class": _sensor_class(node), "properties": props}
	return out


func _geo_meta():
	var geo := get_tree().get_first_node_in_group(&"geo_reference") as Node3D
	if geo == null:
		return null
	return {"latitude_deg": geo.get("latitude_deg"), "longitude_deg": geo.get("longitude_deg"),
		"ellipsoid_height_m": geo.get("ellipsoid_height_m"), "msl_height_m": geo.get("msl_height_m"),
		"map_frame": geo.get("map_frame"), "global_transform": _xf_dict(geo.global_transform)}


func _center_of_mass():
	var body := _target as RigidBody3D
	if body == null:
		return null
	return [body.center_of_mass.x, body.center_of_mass.y, body.center_of_mass.z]


func _write_meta(final: bool) -> void:
	if _dir == "":
		return
	var sensors := []
	for s in _sensors:
		var props := {}
		for p in SENSOR_PROPERTIES:
			var v = s.get(p)
			if v != null:
				props[p] = [v.x, v.y, v.z] if v is Vector3 else v
		sensors.append({
			"class": _sensor_class(s), "path": String(s.get_path()), "column": _column_name(s),
			"properties": props,
			"global_transform": _xf_dict(s.global_transform),
			"relative_to_target": _xf_dict(_target.global_transform.affine_inverse() * s.global_transform),
			"rotation_order": s.rotation_order,
		})
	var frames := []
	for f in _frames:
		frames.append({"frame_id": f.get("frame_id"), "path": String(f.get_path()),
			"parent_path": String(f.get_parent().get_path()),
			"local_transform": _xf_dict(f.transform), "rotation_order": f.rotation_order})
	var meta := {
		"session": _session,
		"complete": final,
		"rows": _rows,
		"decimation": decimation,
		"sim_ns_start": _start_sim_ns,
		"sim_ns_end": _sim_ns,
		"engine_version": Engine.get_version_info().string,
		# simulated tick rate (= 1 / dt); SimSpeed runs more ticks per wall second but keeps dt
		"physics_ticks_per_second": int(round(Engine.physics_ticks_per_second / Engine.time_scale)),
		"sim_speed": Engine.time_scale,
		"physics_engine": ProjectSettings.get_setting("physics/3d/physics_engine"),
		"default_gravity": ProjectSettings.get_setting("physics/3d/default_gravity"),
		"default_gravity_vector": [ProjectSettings.get_setting("physics/3d/default_gravity_vector").x,
			ProjectSettings.get_setting("physics/3d/default_gravity_vector").y,
			ProjectSettings.get_setting("physics/3d/default_gravity_vector").z],
		"target": {"path": String(_target.get_path()), "class": _target.get_class(),
			"mass": _target.get("mass"), "gravity_scale": _target.get("gravity_scale"),
			"center_of_mass": _center_of_mass(),
			"global_transform": _xf_dict(_target.global_transform)},
		"telemetry_columns": _telemetry_keys,
		"geo_reference": _geo_meta(),
		"components": _components_meta(),
		"sensors": sensors,
		"frames": frames,
		"frames_note": "sim_ns accumulates physics delta like GodotClockSource; velocities are world-frame (Godot axes, Y up).",
	}
	var file := FileAccess.open(_dir.path_join("godot_meta.json"), FileAccess.WRITE)
	if file:
		file.store_string(JSON.stringify(meta, "  "))
		file.close()
