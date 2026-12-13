class_name RocketActuators
extends Node
## Actuator models between ROS commands and RocketPhysics: the M1 actuator loop.
##
## Every physics tick, before RocketPhysics (priority 100) applies the forces:
##   1. reads the newest rocket_interfaces/ActuatorCommand from a ChannelSubscriberROS
##      (written by `godot_bridge channel_bridge`); when the command is older than
##      `command_timeout_s` of simulation time (or nothing arrived for
##      `bridge_timeout_s` of wall time), engines and RCS are commanded off and the
##      surfaces hold;
##   2. advances the actuator dynamics: engine ignition delay, spool-up, throttle slew,
##      shutdown tail-off and a limited number of ignitions (TEA-TEB); gimbal and grid-fin
##      servos as a first-order lag (`*_bandwidth_hz`) followed by the URDF rate limit,
##      legs at their rate limit; RCS valves pulse-width modulated with a minimum
##      impulse bit;
##   3. poses the joint nodes (and the foot collision shapes) and hands throttles and
##      valve states to RocketPhysics;
##   4. publishes /joint_states and rocket_interfaces/ActuatorState through
##      ChannelPublisherROS nodes.
##
## Joint angles follow the URDF: node.transform = rest_transform * rotation(axis, q),
## where rest_transform is the scene pose (= URDF joint origin, q = 0) and the axis is
## the URDF axis mapped to node-local Godot axes by src/common/frames.h
## (ROS (x, y, z) = Godot (x, -z, y)). Names are the URDF's; keep JOINTS in sync with
## rocket_description/urdf/rocket_lander.urdf.

@export var rocket_path: NodePath = ^".."
@export var command_subscriber_path: NodePath = ^"CommandSubscriber"
@export var joint_state_publisher_path: NodePath = ^"JointStatePublisher"
@export var actuator_state_publisher_path: NodePath = ^"ActuatorStatePublisher"

@export_group("Command")
## Age (simulation seconds, from the command's stamp) beyond which engines and RCS are
## commanded off and the surfaces hold: the flight computer has stopped commanding.
@export var command_timeout_s := 0.25
## Wall-clock seconds without any new command (bridge or controller gone) with the same
## effect, for when simulation time is unavailable or the commands carry no stamp.
@export var bridge_timeout_s := 2.0
## Rate of /joint_states and /actuator_state (simulation time).
@export var state_rate_hz := 100.0

@export_group("Engines")
## Command to first thrust (igniter and main valves).
@export var ignition_delay_s := 0.35
## First thrust to min_throttle.
@export var spool_up_s := 0.5
## Tail-off from the current throttle to zero after a shutdown command.
@export var shutdown_s := 0.25
## Throttle slew limit while running (fraction of full thrust per second).
@export var throttle_rate_per_s := 0.6
## Ignitions per engine (TEA-TEB): liftoff plus three relights, like a Falcon 9 booster.
@export var max_ignitions := 4

@export_group("Servos")
## First-order bandwidth of the gimbal and grid-fin servos (0 = ideal), applied before
## the URDF rate limit. Hydraulic TVC and fin actuators respond in a few hertz.
@export var gimbal_bandwidth_hz := 8.0
@export var fin_bandwidth_hz := 4.0

@export_group("RCS")
@export var rcs_pwm_period_s := 0.1
## Shorter valve openings are not commanded (minimum impulse bit).
@export var rcs_min_pulse_s := 0.02

@export_group("Legs")
## Legs start deployed (q = 0) so the vehicle can stand on them; when false they start
## stowed (q = upper limit). They follow legs_deploy both ways (stow in flight, deploy to
## land) at the hinge rate limit (0.5 rad/s over 2.5 rad: 5 s end to end).
@export var legs_start_deployed := true

const ENGINE_OFF := 0
const ENGINE_STARTING := 1
const ENGINE_RUNNING := 2
const ENGINE_SHUTDOWN := 3

# URDF engine name -> RocketPhysics engine name (ROS +y = Godot -z).
const ENGINES := {
	&"center": &"center", &"outer_px": &"outer_px", &"outer_nx": &"outer_nx",
	&"outer_py": &"outer_nz", &"outer_ny": &"outer_pz",
}
# URDF RCS name -> RocketPhysics thruster (Propulsion/RCS child) name.
const RCS := {
	&"pitchyaw_px": &"PitchYaw_PX", &"pitchyaw_py": &"PitchYaw_NZ",
	&"pitchyaw_nx": &"PitchYaw_NX", &"pitchyaw_ny": &"PitchYaw_PZ",
	&"roll_cw_a": &"Roll_NegY_A", &"roll_cw_b": &"Roll_NegY_B",
	&"roll_ccw_a": &"Roll_PosY_A", &"roll_ccw_b": &"Roll_PosY_B",
}
# URDF joint: [node path (relative to the rocket), local axis, lower, upper, max rate, command name]
const JOINTS := {
	&"engine_center_gimbal_x_joint": [^"Propulsion/Engine_Center_Gimbal_Pitch", Vector3.RIGHT, -0.0873, 0.0873, 0.5, &"gimbal_x"],
	&"engine_center_gimbal_y_joint": [^"Propulsion/Engine_Center_Gimbal_Pitch/Engine_Center_Gimbal_Yaw", Vector3.BACK, -0.0873, 0.0873, 0.5, &"gimbal_y"],
	&"grid_fin_px_joint": [^"Aerodynamics/GridFin_PX", Vector3.RIGHT, -0.5236, 0.5236, 1.0, &"grid_fin/px"],
	&"grid_fin_py_joint": [^"Aerodynamics/GridFin_NZ", Vector3.RIGHT, -0.5236, 0.5236, 1.0, &"grid_fin/py"],
	&"grid_fin_nx_joint": [^"Aerodynamics/GridFin_NX", Vector3.RIGHT, -0.5236, 0.5236, 1.0, &"grid_fin/nx"],
	&"grid_fin_ny_joint": [^"Aerodynamics/GridFin_PZ", Vector3.RIGHT, -0.5236, 0.5236, 1.0, &"grid_fin/ny"],
	&"leg_1_hinge_joint": [^"LandingGear/Leg_1", Vector3.BACK, 0.0, 2.5, 0.5, &""],
	&"leg_2_hinge_joint": [^"LandingGear/Leg_2", Vector3.BACK, 0.0, 2.5, 0.5, &""],
	&"leg_3_hinge_joint": [^"LandingGear/Leg_3", Vector3.BACK, 0.0, 2.5, 0.5, &""],
	&"leg_4_hinge_joint": [^"LandingGear/Leg_4", Vector3.BACK, 0.0, 2.5, 0.5, &""],
}
# Leg joint -> foot collision shape (a direct child of the rocket body).
const FEET := {
	&"leg_1_hinge_joint": ^"Collision_Foot_1", &"leg_2_hinge_joint": ^"Collision_Foot_2",
	&"leg_3_hinge_joint": ^"Collision_Foot_3", &"leg_4_hinge_joint": ^"Collision_Foot_4",
}


class EngineModel:
	var name: StringName          # URDF name
	var physics_name: StringName  # RocketPhysics name
	var state := 0               # ENGINE_* constant
	var t := 0.0                  # time in the current state
	var throttle := 0.0           # achieved throttle
	var shutdown_from := 0.0
	var ignitions_left := 0


class Joint:
	var name: StringName
	var node: Node3D
	var rest: Transform3D
	var axis: Vector3
	var lower: float
	var upper: float
	var max_rate: float
	var command: StringName
	var q := 0.0
	var rate := 0.0
	var target := 0.0
	var servo_ref := 0.0          # target after the servo lag
	var bandwidth_hz := 0.0
	var foot: CollisionShape3D
	var foot_in_joint: Transform3D


var _rocket: RocketPhysics
var _sub: ChannelSubscriberROS
var _joint_pub: ChannelPublisherROS
var _state_pub: ChannelPublisherROS
var _engines: Array[EngineModel] = []
var _joints: Array[Joint] = []
var _rcs_names: Array[StringName] = []
var _rcs_duty := PackedFloat64Array()
var _rcs_open := PackedByteArray()
var _rcs_open_ticks := PackedInt32Array()   # open ticks since the last state publish
var _rcs_tick := 0                          # tick within the PWM period
var _state_ticks := 0                       # ticks since the last state publish
var _engine_cmd := PackedFloat64Array()
var _engine_idx := PackedInt32Array()
var _joint_idx := PackedInt32Array()
var _rcs_idx := PackedInt32Array()
var _legs_idx := -1
var _legs_deploy := false
var _cmd_index := {}             # command value name -> index in the channel values
var _cmd_names_size := -1
var _timed_out := true
var _state_accum := 0.0
var _warned := {}


func _ready() -> void:
	process_physics_priority = 50    # after the clock (-1) and sensors (0), before RocketPhysics (100)
	add_to_group(&"truth_meta")      # TruthRecorder stores the exported settings (checks model them)
	_rocket = get_node(rocket_path) as RocketPhysics
	_sub = get_node_or_null(command_subscriber_path) as ChannelSubscriberROS
	_joint_pub = get_node_or_null(joint_state_publisher_path) as ChannelPublisherROS
	_state_pub = get_node_or_null(actuator_state_publisher_path) as ChannelPublisherROS
	if _rocket == null:
		push_error("RocketActuators: rocket_path must point at the RocketPhysics body")
		set_physics_process(false)
		return
	_rocket.actuator_managed = true

	for urdf_name: StringName in ENGINES:
		var e := EngineModel.new()
		e.name = urdf_name
		e.physics_name = ENGINES[urdf_name]
		e.ignitions_left = max_ignitions
		_engines.append(e)
	_engine_cmd.resize(_engines.size())

	for jname: StringName in JOINTS:
		var spec: Array = JOINTS[jname]
		var node := _rocket.get_node_or_null(spec[0]) as Node3D
		if node == null:
			push_error("RocketActuators: joint node not found: %s" % spec[0])
			continue
		var j := Joint.new()
		j.name = jname
		j.node = node
		j.rest = node.transform
		j.axis = spec[1]
		j.lower = spec[2]
		j.upper = spec[3]
		j.max_rate = spec[4]
		j.command = spec[5]
		if FEET.has(jname):
			j.foot = _rocket.get_node_or_null(FEET[jname]) as CollisionShape3D
			if j.foot:
				j.foot_in_joint = node.transform.affine_inverse() * j.foot.transform
			j.q = j.lower if legs_start_deployed else j.upper
			_legs_deploy = legs_start_deployed
		j.target = j.q
		j.servo_ref = j.q
		if String(j.command).begins_with("gimbal"):
			j.bandwidth_hz = gimbal_bandwidth_hz
		elif String(j.command).begins_with("grid_fin"):
			j.bandwidth_hz = fin_bandwidth_hz
		_joints.append(j)
		_pose(j)

	for urdf_name: StringName in RCS:
		_rcs_names.append(urdf_name)
	_rcs_duty.resize(_rcs_names.size())
	_rcs_open.resize(_rcs_names.size())
	_rcs_open_ticks.resize(_rcs_names.size())

	if _joint_pub:
		var names := PackedStringArray()
		for j in _joints:
			names.append("%s/position" % j.name)
		for j in _joints:
			names.append("%s/velocity" % j.name)
		_joint_pub.schema = "joint_state"
		_joint_pub.value_names = names
	if _state_pub:
		_state_pub.schema = "actuator_state"
		_state_pub.value_names = _state_names()


# ------------------------------------------------------------------------------ tick
func _physics_process(delta: float) -> void:
	_read_command()
	for i in _engines.size():
		_step_engine(_engines[i], _engine_cmd[i], delta)
	for j in _joints:
		_step_joint(j, delta)
	_step_rcs(delta)

	for e in _engines:
		_rocket.set_throttle(e.physics_name, e.throttle)
	for i in _rcs_names.size():
		_rocket.set_rcs(RCS[_rcs_names[i]], 1.0 if _rcs_open[i] else 0.0)

	_state_accum += delta
	if _state_accum + 1e-9 >= 1.0 / maxf(state_rate_hz, 1.0):
		_state_accum = 0.0
		_publish_states()


func _read_command() -> void:
	if _sub == null:
		_apply_timeout()
		return
	_sub.poll()
	_timed_out = not _sub.has_sample() or _command_age() > command_timeout_s \
			or _sub.get_age_s() > bridge_timeout_s
	if _timed_out:
		_apply_timeout()
		return
	var names := _sub.get_value_names()
	if names.size() != _cmd_names_size:
		_cmd_names_size = names.size()
		_cmd_index.clear()
		for i in names.size():
			_cmd_index[StringName(names[i])] = i
		for e in _engines:
			if not _cmd_index.has(StringName("engine_throttle/%s" % e.name)):
				_warn_once("cmd", "RocketActuators: command channel lacks engine_throttle/%s" % e.name)
		# value positions per actuator, looked up once per channel layout (not per tick)
		_engine_idx.clear()
		for e in _engines:
			_engine_idx.append(_cmd_index.get(StringName("engine_throttle/%s" % e.name), -1))
		_joint_idx.clear()
		for j in _joints:
			_joint_idx.append(_cmd_index.get(j.command, -1) if j.command != &"" else -1)
		_rcs_idx.clear()
		for r in _rcs_names:
			_rcs_idx.append(_cmd_index.get(StringName("rcs/%s" % r), -1))
		_legs_idx = _cmd_index.get(&"legs_deploy", -1)
	var v := _sub.get_values()
	var n := v.size()
	for i in _engines.size():
		var k := _engine_idx[i]
		_engine_cmd[i] = clampf(v[k], 0.0, 1.0) if k >= 0 and k < n else 0.0
	for i in _joints.size():
		var k := _joint_idx[i]
		if k >= 0 and k < n:
			_joints[i].target = clampf(v[k], _joints[i].lower, _joints[i].upper)
	for i in _rcs_names.size():
		var k := _rcs_idx[i]
		_rcs_duty[i] = clampf(v[k], 0.0, 1.0) if k >= 0 and k < n else 0.0
	# legs follow the command both ways (stowed in flight, deployed for landing); a command
	# without the field deploys them. On a command timeout they keep the last target.
	_legs_deploy = (v[_legs_idx] if _legs_idx >= 0 and _legs_idx < n else 1.0) > 0.5
	for j in _joints:
		if j.command == &"":     # legs
			j.target = j.lower if _legs_deploy else j.upper


## Age of the current command in simulation seconds (wall seconds without sim time).
func _command_age() -> float:
	var now := _sub.get_sim_time_ns()
	var stamp := _sub.get_stamp_ns()
	if now >= 0 and stamp > 0:
		return maxf(float(now - stamp) * 1e-9, 0.0)
	return _sub.get_age_s()


func _value(values: PackedFloat64Array, name: String, default: float) -> float:
	var i: int = _cmd_index.get(StringName(name), -1)
	return values[i] if i >= 0 and i < values.size() else default


func _apply_timeout() -> void:
	_engine_cmd.fill(0.0)
	_rcs_duty.fill(0.0)
	for j in _joints:
		if j.command != &"":
			j.target = j.q       # surfaces hold where they are
			j.servo_ref = j.q


# --------------------------------------------------------------------------- engines
func _step_engine(e: EngineModel, command: float, dt: float) -> void:
	var lit := command > 0.001
	var min_t := _rocket.min_throttle
	var starved := _rocket.lox_kg <= 0.0 or _rocket.rp1_kg <= 0.0
	e.t += dt
	match e.state:
		ENGINE_OFF:
			e.throttle = 0.0
			if lit and not starved:
				if e.ignitions_left > 0:
					e.ignitions_left -= 1
					_enter(e, ENGINE_STARTING)
				else:
					_warn_once("ign_%s" % e.name, "RocketActuators: %s has no ignitions left" % e.name)
		ENGINE_STARTING:
			if not lit or starved:
				e.shutdown_from = e.throttle
				_enter(e, ENGINE_SHUTDOWN)
			elif e.t < ignition_delay_s:
				e.throttle = 0.0
			elif e.t < ignition_delay_s + spool_up_s:
				e.throttle = min_t * (e.t - ignition_delay_s) / maxf(spool_up_s, 1e-6)
			else:
				e.throttle = min_t
				_enter(e, ENGINE_RUNNING)
		ENGINE_RUNNING:
			if not lit or starved:
				e.shutdown_from = e.throttle
				_enter(e, ENGINE_SHUTDOWN)
			else:
				e.throttle = move_toward(e.throttle, clampf(command, min_t, 1.0), throttle_rate_per_s * dt)
		ENGINE_SHUTDOWN:
			e.throttle = e.shutdown_from * maxf(1.0 - e.t / maxf(shutdown_s, 1e-6), 0.0)
			if e.t >= shutdown_s:
				e.throttle = 0.0
				_enter(e, ENGINE_OFF)


func _enter(e: EngineModel, state: int) -> void:
	e.state = state
	e.t = 0.0


# ---------------------------------------------------------------------------- joints
func _step_joint(j: Joint, dt: float) -> void:
	var before := j.q
	var target := clampf(j.target, j.lower, j.upper)
	if j.bandwidth_hz > 0.0:
		j.servo_ref += (target - j.servo_ref) * (1.0 - exp(-TAU * j.bandwidth_hz * dt))
	else:
		j.servo_ref = target
	j.q = move_toward(j.q, j.servo_ref, j.max_rate * dt)
	j.rate = (j.q - before) / dt
	if j.q != before:
		_pose(j)


func _pose(j: Joint) -> void:
	j.node.transform = j.rest * Transform3D(Basis(j.axis, j.q), Vector3.ZERO)
	if j.foot:
		j.foot.transform = j.node.transform * j.foot_in_joint


# ------------------------------------------------------------------------------- RCS
func _step_rcs(dt: float) -> void:
	# PWM in whole physics ticks: each valve opens at the start of the period for
	# round(duty * period) ticks, or not at all below the minimum impulse bit.
	var period_ticks := maxi(1, roundi(rcs_pwm_period_s / dt))
	var min_ticks := ceili(rcs_min_pulse_s / dt - 1e-9)
	for i in _rcs_names.size():
		var on_ticks := roundi(_rcs_duty[i] * period_ticks)
		if on_ticks < min_ticks:
			on_ticks = 0
		_rcs_open[i] = 1 if _rcs_tick < on_ticks else 0
		_rcs_open_ticks[i] += _rcs_open[i]
	_rcs_tick = (_rcs_tick + 1) % period_ticks
	_state_ticks += 1


# -------------------------------------------------------------------------- telemetry
func _state_names() -> PackedStringArray:
	var n := PackedStringArray()
	for field in ["engine_state", "engine_throttle", "engine_thrust_n", "engine_ignitions_left"]:
		for e in _engines:
			n.append("%s/%s" % [field, e.name])
	for r in _rcs_names:
		n.append("rcs_duty/%s" % r)
	n.append_array(PackedStringArray(["legs_deployed", "lox_kg", "rp1_kg", "rcs_gas_kg",
			"command_age_s", "command_timed_out"]))
	return n


func _publish_states() -> void:
	if _joint_pub:
		var v := PackedFloat64Array()
		for j in _joints:
			v.append(j.q)
		for j in _joints:
			v.append(j.rate)
		_joint_pub.publish(v)
	if _state_pub:
		var v := PackedFloat64Array()
		for e in _engines:
			v.append(e.state)
		for e in _engines:
			v.append(e.throttle)
		for e in _engines:     # from RocketPhysics' previous tick (it runs after this node)
			v.append(_rocket.telemetry.get("thrust_%s_n" % e.physics_name, 0.0))
		for e in _engines:
			v.append(e.ignitions_left)
		for i in _rcs_names.size():
			v.append(float(_rcs_open_ticks[i]) / maxf(_state_ticks, 1))
		v.append(1.0 if legs_deployed() else 0.0)
		v.append(_rocket.lox_kg)
		v.append(_rocket.rp1_kg)
		v.append(_rocket.rcs_gas_kg)
		v.append(_command_age() if _sub and _sub.has_sample() else INF)
		v.append(1.0 if _timed_out else 0.0)
		_state_pub.publish(v)
	_rcs_open_ticks.fill(0)
	_state_ticks = 0


## Back to the state on the pad (test campaign): engines off with every ignition back, legs
## deployed, gimbals and fins centred.
func reset_vehicle() -> void:
	for e in _engines:
		e.state = ENGINE_OFF
		e.t = 0.0
		e.throttle = 0.0
		e.shutdown_from = 0.0
		e.ignitions_left = max_ignitions
		if _rocket:
			_rocket.set_throttle(e.physics_name, 0.0)
	for j in _joints:
		j.q = j.lower if FEET.has(j.name) else clampf(0.0, j.lower, j.upper)
		j.rate = 0.0
		j.target = j.q
		j.servo_ref = j.q
	_legs_deploy = true


## Set the ignitions an engine (URDF name) has left (test cases).
func set_ignitions_left(urdf_name: StringName, n: int) -> void:
	for e in _engines:
		if e.name == urdf_name:
			e.ignitions_left = n


## Ignitions the engine (URDF name) has left.
func ignitions_left(urdf_name: StringName) -> int:
	for e in _engines:
		if e.name == urdf_name:
			return e.ignitions_left
	return 0


## Every leg fully deployed (hinge at its deployed stop).
func legs_deployed() -> bool:
	var deployed := true
	for j in _joints:
		if j.command == &"":
			deployed = deployed and j.q <= j.lower + 1e-4
	return deployed


## Current command / state, for debugging and effects.
func get_engine_state(urdf_name: StringName) -> int:
	for e in _engines:
		if e.name == urdf_name:
			return e.state
	return ENGINE_OFF


func _warn_once(key: String, text: String) -> void:
	if not _warned.has(key):
		_warned[key] = true
		push_warning(text)
