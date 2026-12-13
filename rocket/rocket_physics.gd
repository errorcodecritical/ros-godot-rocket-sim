class_name RocketPhysics
extends RigidBody3D
## Reaction-force model for rocket_lander.tscn. Attach to the root "Rocket" RigidBody3D.
##
## What it does each physics tick (actuators are assumed to have ALREADY moved the
## gimbal / fin nodes this tick; this script runs at priority 100 so it goes last):
##   * Thrust:   F = basis.y of each engine's ThrustPoint * thrust(throttle, ambient pressure),
##               applied at the ThrustPoint position -> gimbal tilt changes direction AND torque.
##   * Body aero: strip-theory over the airframe (axial drag + crossflow drag + Munk/potential term).
##   * Grid fins: flat-plate normal force + drag, from each fin plate's CURRENT global orientation.
##   * RCS:      constant-thrust cold-gas pulses along each marker's +Y.
##   * Mass:     optional propellant depletion, with mass and CoM updated.
## Everything is applied with apply_force(force, point - global_position).
##
## Control API:  set_throttle(&"center", 0.6)   set_rcs(&"Roll_PosY_A", 1.0)
## Telemetry:    `telemetry` dictionary, refreshed every tick.
## RocketActuators (rocket_actuators.gd) normally drives this API from ROS commands and
## sets `actuator_managed`, handing it the engine start/shutdown transients.

# ----------------------------------------------------------------------------------------
# Switches
# ----------------------------------------------------------------------------------------
@export_group("Enable")
@export var enable_thrust := true
@export var enable_body_aero := true
@export var enable_fin_aero := true
@export var enable_rcs := true
@export var enable_mass_depletion := true
## Use the C++ force model (src/rocket_dynamics, RocketAeroModel) when the extension is built;
## it is checked against the GDScript model at start-up and replaced by it if they disagree.
@export var use_native_dynamics := true

# ----------------------------------------------------------------------------------------
# Environment
# ----------------------------------------------------------------------------------------
@export_group("Environment")
## Altitude MSL of world y = 0, used only when the scene has no GeoReference (whose
## msl_height_m then defines the altitude of its own position).
@export var altitude_offset_m := 0.0
## Steady wind in world coordinates (m/s).
@export var wind_velocity_world := Vector3.ZERO
## Air density multiplier (1.0 = ISA), handy for off-nominal testing.
@export var density_scale := 1.0

# ----------------------------------------------------------------------------------------
# Engines (Merlin-1D-like defaults)
# ----------------------------------------------------------------------------------------
@export_group("Engines")
@export var center_thrust_vac_n := 934000.0
@export var outer_thrust_vac_n := 934000.0
@export var isp_vac_s := 311.0
## Nozzle exit area; pressure thrust loss = ambient_pressure * exit_area.
@export var center_exit_area_m2 := 0.88
@export var outer_exit_area_m2 := 0.88
## Lowest stable throttle when lit (command 0 = off).
@export_range(0.0, 1.0) var min_throttle := 0.4
## Oxidizer-to-fuel mass ratio (LOX/RP-1).
@export var mixture_ratio := 2.36

@export_group("RCS")
@export var rcs_thrust_n := 10000.0
@export var rcs_isp_s := 60.0

# ----------------------------------------------------------------------------------------
# Propellant / mass (body frame, +Y = nose)
# ----------------------------------------------------------------------------------------
@export_group("Mass")
@export var dry_mass_kg := 18000.0
@export var dry_com := Vector3(0, -5.0, 0)
@export var lox_kg := 4917.0
@export var rp1_kg := 2083.0
@export var rcs_gas_kg := 150.0
@export var rcs_gas_com := Vector3(0, 9.0, 0)
@export var lox_capacity_kg := 5000.0
@export var rp1_capacity_kg := 2000.0
@export var lox_tank_y := Vector2(0.0, 9.0)    # bottom, top
@export var rp1_tank_y := Vector2(-9.0, 0.0)   # bottom, top

# ----------------------------------------------------------------------------------------
# Aerodynamics
# ----------------------------------------------------------------------------------------
@export_group("Body aero")
@export var reference_radius_m := 1.5
@export var segment_length_m := 1.0
## Crossflow drag coefficient of a cylinder (subsonic); rises ~25% through transonic.
@export var crossflow_cd := 1.2

@export_group("Grid fins")
## Effective planform area of one fin plate (m^2).
@export var fin_area_m2 := 1.68
## Fin lift slope per radian at low alpha (before compressibility correction).
@export var fin_cn_alpha := 2.4
## Plate cross-flow coefficient (flow hitting the plate face-on).
@export var fin_cd_cross := 1.2
## Zero-alpha drag coefficient (grid frame + cell blockage).
@export var fin_cd0 := 0.5

@export_group("Node paths")
@export var center_thrust_path: NodePath = ^"Propulsion/Engine_Center_Gimbal_Pitch/Engine_Center_Gimbal_Yaw/Engine_Center_ThrustPoint"
@export var outer_engine_paths := {
	&"outer_px": ^"Propulsion/Engine_Outer_PX/ThrustPoint",
	&"outer_nx": ^"Propulsion/Engine_Outer_NX/ThrustPoint",
	&"outer_pz": ^"Propulsion/Engine_Outer_PZ/ThrustPoint",
	&"outer_nz": ^"Propulsion/Engine_Outer_NZ/ThrustPoint",
}
## Fin plate mesh nodes (their +Z axis is the plate normal; hinge rotation moves it).
@export var fin_paths: Array[NodePath] = [
	^"Aerodynamics/GridFin_PX/Fin", ^"Aerodynamics/GridFin_NX/Fin",
	^"Aerodynamics/GridFin_PZ/Fin", ^"Aerodynamics/GridFin_NZ/Fin",
]
## Parent of the RCS Marker3D thrusters.
@export var rcs_group_path: NodePath = ^"Propulsion/RCS"

# ----------------------------------------------------------------------------------------
# Internals
# ----------------------------------------------------------------------------------------
const G0 := 9.80665
const R_AIR := 287.053
const BODY_BOTTOM_Y := -11.5
const BODY_TOP_Y := 16.3

# ISA layers: [base altitude m, base temp K, lapse K/m, base pressure Pa]
const _ISA := [
	[0.0, 288.15, -0.0065, 101325.0],
	[11000.0, 216.65, 0.0, 22632.06],
	[20000.0, 216.65, 0.001, 5474.889],
	[32000.0, 228.65, 0.0028, 868.0187],
	[47000.0, 270.65, 0.0, 110.9063],
	[51000.0, 270.65, -0.0028, 66.93887],
	[71000.0, 214.65, -0.002, 3.95642],
]

# Axial drag vs Mach (reference area = pi * reference_radius^2).
const _CD_MACH := [0.0, 0.6, 0.9, 1.1, 1.5, 2.0, 3.0, 5.0]
const _CD_NOSE_FIRST := [0.30, 0.30, 0.50, 0.60, 0.55, 0.45, 0.35, 0.30]   # ascent / nose into wind
const _CD_BASE_FIRST := [0.90, 0.90, 1.10, 1.30, 1.30, 1.20, 1.10, 1.00]   # engines-first (legs, fins, bells)

# Prandtl-Glauert style slope correction samples.
const _PG_MACH := [0.8, 1.0, 1.2]
const _PG_VALUE := [1.667, 1.9, 1.508]

class EngineUnit:
	var name: StringName
	var node: Node3D
	var thrust_vac_n: float
	var isp_vac_s: float
	var exit_area_m2: float
	var command: float = 0.0
	var eff_throttle: float = 0.0
	var thrust_n: float = 0.0

var _engines: Array[EngineUnit] = []
var _fins: Array[Node3D] = []
var _rcs_nodes := {}                 # StringName -> Node3D
var _rcs_cmd := {}                   # StringName -> float 0..1 (commanded)
var _rcs_active := {}                # StringName -> float 0..1 (actually fired this tick)
var _seg_y := PackedFloat32Array()
var _seg_d := PackedFloat32Array()
var _seg_dsdy := PackedFloat32Array()
var _seg_dl := 0.0

var telemetry := {}
var _aero = null                      # RocketAeroModel (src/rocket_dynamics) when built
var _thrust_keys: Array[StringName] = []
var _geo: Node3D = null

## Set by destroy() (RocketFailure): the vehicle is lost; no thrust, RCS or aerodynamics.
var destroyed := false
var destroyed_reason := ""

## Set by RocketActuators: throttle commands are then the achieved throttle, including
## start-up and shutdown transients below min_throttle. When false, any non-zero command
## is raised to min_throttle at once (ideal engine).
var actuator_managed := false

# ----------------------------------------------------------------------------------------
# Public API
# ----------------------------------------------------------------------------------------
## The vehicle is lost (called by RocketFailure): engines and RCS off, aerodynamics off,
## body frozen where it is and taken out of the collision layers.
func destroy(reason: String) -> void:
	if destroyed:
		return
	destroyed = true
	destroyed_reason = reason
	enable_thrust = false
	enable_rcs = false
	enable_body_aero = false
	enable_fin_aero = false
	for e in _engines:
		e.command = 0.0
		e.eff_throttle = 0.0
		e.thrust_n = 0.0
	_rcs_cmd.clear()
	_rcs_active.clear()
	set_deferred(&"freeze", true)
	set_deferred(&"collision_layer", 0)
	set_deferred(&"collision_mask", 0)

## Put the vehicle back (test campaign, rocket/monte_carlo.gd): undo destroy(), place it at
## `xf` at rest with the given loads.
func reset_vehicle(xf: Transform3D, lox: float, rp1: float, gas: float) -> void:
	destroyed = false
	destroyed_reason = ""
	if not _enabled0.is_empty():
		enable_thrust = _enabled0["thrust"]
		enable_rcs = _enabled0["rcs"]
		enable_body_aero = _enabled0["body_aero"]
		enable_fin_aero = _enabled0["fin_aero"]
	collision_layer = _layer0
	collision_mask = _mask0
	lox_kg = lox
	rp1_kg = rp1
	rcs_gas_kg = gas
	for e in _engines:
		e.command = 0.0
		e.eff_throttle = 0.0
		e.thrust_n = 0.0
	_rcs_cmd.clear()
	_rcs_active.clear()
	var rid := get_rid()
	PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
	PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
	PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)
	global_transform = xf
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	freeze = false
	if enable_mass_depletion:
		_update_mass_properties()

## Scale every engine's vacuum thrust (test campaign dispersion; 1 = nominal).
func set_thrust_scale(scale: float) -> void:
	for e in _engines:
		e.thrust_vac_n = (center_thrust_vac_n if e.name == &"center" else outer_thrust_vac_n) * scale

func set_throttle(engine_name: StringName, value: float) -> void:
	for e in _engines:
		if e.name == engine_name:
			e.command = clampf(value, 0.0, 1.0)
			return
	push_warning("RocketPhysics: unknown engine '%s'" % engine_name)

func set_rcs(thruster_name: StringName, level: float) -> void:
	if _rcs_nodes.has(thruster_name):
		_rcs_cmd[thruster_name] = clampf(level, 0.0, 1.0)
	else:
		push_warning("RocketPhysics: unknown RCS thruster '%s'" % thruster_name)

# ---- Read-only state for effects / UI ----------------------------------------------------
func _find_engine(engine_name: StringName) -> EngineUnit:
	for e in _engines:
		if e.name == engine_name:
			return e
	return null

func get_engine_names() -> Array[StringName]:
	var out: Array[StringName] = []
	for e in _engines:
		out.append(e.name)
	return out

func get_engine_node(engine_name: StringName) -> Node3D:
	var e := _find_engine(engine_name)
	return e.node if e else null

## Effective throttle (0..1) if the engine is actually producing thrust this tick, else 0.
func get_engine_throttle(engine_name: StringName) -> float:
	var e := _find_engine(engine_name)
	return e.eff_throttle if (e and e.thrust_n > 0.0 and not destroyed) else 0.0

## Delivered thrust / rated vacuum thrust (includes the ambient-pressure loss).
func get_engine_thrust_fraction(engine_name: StringName) -> float:
	var e := _find_engine(engine_name)
	return e.thrust_n / e.thrust_vac_n if e else 0.0

func get_engine_exit_radius(engine_name: StringName) -> float:
	var e := _find_engine(engine_name)
	return sqrt(e.exit_area_m2 / PI) if e else 0.0

func get_rcs_names() -> Array[StringName]:
	var out: Array[StringName] = []
	for k in _rcs_nodes:
		out.append(k)
	return out

func get_rcs_node(thruster_name: StringName) -> Node3D:
	return _rcs_nodes.get(thruster_name, null)

## Level (0..1) the thruster actually fired at this tick (0 if idle or out of gas).
func get_rcs_level(thruster_name: StringName) -> float:
	return 0.0 if destroyed else _rcs_active.get(thruster_name, 0.0)

func atmosphere(altitude_m: float) -> Dictionary:
	var h := maxf(altitude_m, -1000.0)   # ground below sea level is fine in the first ISA layer
	var t: float
	var p: float
	if h >= 86000.0:
		t = 186.87
		p = 0.3734 * exp(-(h - 86000.0) / 5500.0)
	else:
		var layer: Array = _ISA[0]
		for l: Array in _ISA:
			if h >= l[0]:
				layer = l
		var dh: float = h - layer[0]
		t = layer[1] + layer[2] * dh
		if absf(layer[2]) < 1e-9:
			p = layer[3] * exp(-G0 * dh / (R_AIR * layer[1]))
		else:
			p = layer[3] * pow(t / layer[1], -G0 / (R_AIR * layer[2]))
	return {
		"p": p, "T": t,
		"rho": density_scale * p / (R_AIR * t),
		"a": sqrt(1.4 * R_AIR * t),
	}

# ----------------------------------------------------------------------------------------
# Setup
# ----------------------------------------------------------------------------------------
var _enabled0 := {}
var _layer0 := 0
var _mask0 := 0

func _ready() -> void:
	process_physics_priority = 100   # run after actuator scripts moved the gimbals / fins
	_enabled0 = {"thrust": enable_thrust, "rcs": enable_rcs, "body_aero": enable_body_aero, "fin_aero": enable_fin_aero}
	_layer0 = collision_layer
	_mask0 = collision_mask
	_build_segments()
	_collect_engines()
	_collect_fins()
	_collect_rcs()
	for e in _engines:
		_thrust_keys.append(StringName("thrust_%s_n" % e.name))
	center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	if use_native_dynamics and ClassDB.class_exists(&"RocketAeroModel"):
		_aero = ClassDB.instantiate(&"RocketAeroModel")
		_aero.configure_body(PackedFloat64Array(Array(_seg_y)), PackedFloat64Array(Array(_seg_d)),
				PackedFloat64Array(Array(_seg_dsdy)),
				_seg_dl, reference_radius_m, crossflow_cd)
		_aero.configure_fins(fin_area_m2, fin_cn_alpha, fin_cd_cross, fin_cd0)
		_check_native_aero()
	if enable_mass_depletion:
		_update_mass_properties()

func _radius_at(y: float) -> float:
	if y < BODY_BOTTOM_Y or y > BODY_TOP_Y:
		return 0.0
	if y < -10.0:
		return 1.4 + 0.1 * (y - BODY_BOTTOM_Y) / 1.5          # engine skirt
	if y <= 10.0:
		return 1.5                                              # main tank section
	if y <= 16.0:
		return 1.5 - 0.2 * (y - 10.0)                           # fairing cone
	return sqrt(maxf(0.09 - (y - 16.0) * (y - 16.0), 0.0))      # nose cap

func _build_segments() -> void:
	var n := int(ceil((BODY_TOP_Y - BODY_BOTTOM_Y) / segment_length_m))
	_seg_dl = (BODY_TOP_Y - BODY_BOTTOM_Y) / n
	_seg_y.resize(n)
	_seg_d.resize(n)
	_seg_dsdy.resize(n)
	for i in n:
		var y := BODY_BOTTOM_Y + (i + 0.5) * _seg_dl
		var ra := _radius_at(y - 0.5 * _seg_dl)
		var rb := _radius_at(y + 0.5 * _seg_dl)
		_seg_y[i] = y
		_seg_d[i] = 2.0 * _radius_at(y)
		_seg_dsdy[i] = PI * (rb * rb - ra * ra) / _seg_dl

func _make_engine(ename: StringName, path: NodePath, tvac: float, ae: float) -> void:
	var node := get_node_or_null(path) as Node3D
	if node == null:
		push_warning("RocketPhysics: engine node not found: %s" % path)
		return
	var e := EngineUnit.new()
	e.name = ename
	e.node = node
	e.thrust_vac_n = tvac
	e.isp_vac_s = isp_vac_s
	e.exit_area_m2 = ae
	_engines.append(e)

func _collect_engines() -> void:
	_make_engine(&"center", center_thrust_path, center_thrust_vac_n, center_exit_area_m2)
	for k in outer_engine_paths:
		_make_engine(k, outer_engine_paths[k], outer_thrust_vac_n, outer_exit_area_m2)

func _collect_fins() -> void:
	for p in fin_paths:
		var n := get_node_or_null(p) as Node3D
		if n:
			_fins.append(n)
		else:
			push_warning("RocketPhysics: fin node not found: %s" % p)

func _collect_rcs() -> void:
	var g := get_node_or_null(rcs_group_path)
	if g == null:
		return
	for c in g.get_children():
		if c is Node3D:
			_rcs_nodes[StringName(c.name)] = c
			_rcs_cmd[StringName(c.name)] = 0.0

# ----------------------------------------------------------------------------------------
# Per-tick
# ----------------------------------------------------------------------------------------
## Height above mean sea level of the body origin.
func msl_altitude() -> float:
	if _geo == null or not is_instance_valid(_geo):
		_geo = get_tree().get_first_node_in_group(&"geo_reference") as Node3D
	if _geo != null:
		return _geo.call("msl_altitude", global_position)
	return altitude_offset_m + global_position.y


func _physics_process(delta: float) -> void:
	var altitude := msl_altitude()
	var atm := atmosphere(altitude)
	var f_aero := Vector3.ZERO
	var thrust_total := 0.0

	if enable_thrust:
		thrust_total = _apply_thrust(atm, delta)
	if enable_body_aero or enable_fin_aero:
		f_aero = _apply_aero(atm)
	if enable_rcs:
		_apply_rcs(delta)
	if enable_mass_depletion:
		_update_mass_properties()

	var w_air := linear_velocity - wind_velocity_world
	var rho: float = atm["rho"]
	telemetry = {
		"altitude_m": altitude,
		"air_density": rho,
		"static_pressure_pa": atm["p"],
		"airspeed": w_air.length(),
		"mach": w_air.length() / float(atm["a"]),
		"dynamic_pressure_pa": 0.5 * rho * w_air.length_squared(),
		"aoa_deg": rad_to_deg(global_transform.basis.y.angle_to(w_air)) if w_air.length() > 0.5 else 0.0,
		"thrust_n": thrust_total,
		"aero_force_world": f_aero,
		"lox_kg": lox_kg, "rp1_kg": rp1_kg, "rcs_gas_kg": rcs_gas_kg, "mass_kg": mass,
		"destroyed": 1.0 if destroyed else 0.0,
	}
	for i in _engines.size():
		telemetry[_thrust_keys[i]] = _engines[i].thrust_n

func _point_velocity(p_world: Vector3, com_world: Vector3) -> Vector3:
	return linear_velocity + angular_velocity.cross(p_world - com_world)

# ---------------------------------- thrust ----------------------------------------------
func _apply_thrust(atm: Dictionary, dt: float) -> float:
	var p_amb: float = atm["p"]
	var req_lox := 0.0
	var req_rp1 := 0.0
	var lox_share := mixture_ratio / (1.0 + mixture_ratio)

	for e in _engines:
		e.eff_throttle = 0.0
		if actuator_managed:
			e.eff_throttle = e.command
		elif e.command > 0.001:
			e.eff_throttle = clampf(e.command, min_throttle, 1.0)
		var mdot: float = e.eff_throttle * e.thrust_vac_n / (e.isp_vac_s * G0)
		req_lox += mdot * lox_share
		req_rp1 += mdot * (1.0 - lox_share)

	# Propellant starvation scaling.
	var s := 1.0
	if enable_mass_depletion and (req_lox > 0.0 or req_rp1 > 0.0):
		if lox_kg <= 0.0 or rp1_kg <= 0.0:
			s = 0.0
		else:
			if req_lox * dt > lox_kg:
				s = minf(s, lox_kg / (req_lox * dt))
			if req_rp1 * dt > rp1_kg:
				s = minf(s, rp1_kg / (req_rp1 * dt))

	var total := 0.0
	for e in _engines:
		e.thrust_n = 0.0
		if e.eff_throttle <= 0.0 or s <= 0.0:
			continue
		var th: float = e.eff_throttle * s
		# T = T_vac(throttle) - p_ambient * A_exit
		var thrust: float = maxf(th * e.thrust_vac_n - p_amb * e.exit_area_m2, 0.0)
		var dir: Vector3 = e.node.global_transform.basis.y.normalized()
		apply_force(dir * thrust, e.node.global_position - global_position)
		e.thrust_n = thrust
		total += thrust

	if enable_mass_depletion:
		lox_kg = maxf(lox_kg - req_lox * s * dt, 0.0)
		rp1_kg = maxf(rp1_kg - req_rp1 * s * dt, 0.0)
	return total

# ---------------------------------- RCS --------------------------------------------------
func _apply_rcs(dt: float) -> void:
	_rcs_active.clear()
	for k in _rcs_nodes:
		var level: float = _rcs_cmd.get(k, 0.0)
		if level <= 0.0 or (enable_mass_depletion and rcs_gas_kg <= 0.0):
			continue
		_rcs_active[k] = level
		var n: Node3D = _rcs_nodes[k]
		var f: float = rcs_thrust_n * level
		apply_force(n.global_transform.basis.y.normalized() * f, n.global_position - global_position)
		if enable_mass_depletion:
			rcs_gas_kg = maxf(rcs_gas_kg - f / (rcs_isp_s * G0) * dt, 0.0)

# ---------------------------------- aerodynamics -----------------------------------------
## GDScript reference of the force model (src/rocket_dynamics RocketAeroModel is the same in
## C++ and is used when the extension is built): [net force, torque about com_w], world axes.
func _aero_gd(xf: Transform3D, com_w: Vector3, lin_v: Vector3, ang_v: Vector3, wind: Vector3, rho: float,
		a_sound: float, body: bool, fin_p: PackedVector3Array, fin_n: PackedVector3Array) -> Array:
	var force := Vector3.ZERO
	var torque := Vector3.ZERO
	if body:
		var axis := xf.basis.y.normalized()
		var a_ref := PI * reference_radius_m * reference_radius_m
		var n_seg := _seg_y.size()
		for i in n_seg:
			var p := xf * Vector3(0.0, _seg_y[i], 0.0)
			var w := wind - (lin_v + ang_v.cross(p - com_w))       # relative wind at this strip
			var speed := w.length()
			if speed < 0.05:
				continue
			var mach := speed / a_sound
			var w_ax_s := w.dot(axis)
			var w_pr := w - axis * w_ax_s
			var f := Vector3.ZERO
			# 1) axial (pressure + skin + base) drag, shared uniformly over the strips
			var cd_ax := _table(_CD_MACH, _CD_NOSE_FIRST if w_ax_s < 0.0 else _CD_BASE_FIRST, mach)
			f += axis * (0.5 * rho * cd_ax * (a_ref / n_seg) * absf(w_ax_s) * w_ax_s)
			# 2) crossflow drag (viscous, dominates at high alpha)
			var cdc := crossflow_cd * (1.0 + 0.25 * smoothstep(0.6, 1.2, mach))
			f += w_pr * (0.5 * rho * cdc * _seg_d[i] * _seg_dl * w_pr.length())
			# 3) Munk / slender-body normal force from area change along the flow
			var sgn := 1.0 if w_ax_s >= 0.0 else -1.0
			f += w_pr * (rho * absf(w_ax_s) * sgn * _seg_dsdy[i] * _seg_dl)
			force += f
			torque += (p - com_w).cross(f)
	for k in mini(fin_p.size(), fin_n.size()):
		var p := fin_p[k]
		var n := fin_n[k].normalized()                                 # plate normal
		var w := wind - (lin_v + ang_v.cross(p - com_w))
		var speed := w.length()
		if speed < 0.05:
			continue
		var mach := speed / a_sound
		var w_n_s := w.dot(n)
		var w_p := w - n * w_n_s                                       # in-plane flow
		var alpha := atan2(absf(w_n_s), w_p.length())
		var q := 0.5 * rho * speed * speed
		# Normal force: attached-flow slope (compressibility corrected) + cross-flow term
		var cn := fin_cn_alpha * _compress(mach) * sin(alpha) * cos(alpha) \
				+ fin_cd_cross * sin(alpha) * sin(alpha)
		var f_n := n * (signf(w_n_s) * q * fin_area_m2 * cn)
		# Drag along the in-plane flow with a transonic choking bump
		var cd0 := fin_cd0 * (1.0 + 1.2 * exp(-pow((mach - 1.0) / 0.2, 2.0)))
		var f_d := w_p * (0.5 * rho * speed * fin_area_m2 * cd0)
		var f := f_n + f_d
		force += f
		torque += (p - com_w).cross(f)
	return [force, torque]

func _fin_state() -> Array:
	var fin_p := PackedVector3Array()
	var fin_n := PackedVector3Array()
	for fin in _fins:
		fin_p.append(fin.global_position)
		fin_n.append(fin.global_transform.basis.z)
	return [fin_p, fin_n]

## Body + fin aerodynamics of this tick, applied as one force and torque; returns the force.
func _apply_aero(atm: Dictionary) -> Vector3:
	var fins := _fin_state() if enable_fin_aero else [PackedVector3Array(), PackedVector3Array()]
	var com_w := to_global(center_of_mass)
	var force: Vector3
	var torque: Vector3
	if _aero:
		var r: PackedFloat64Array = _aero.compute(global_transform, com_w, linear_velocity, angular_velocity,
				wind_velocity_world, atm["rho"], atm["a"], enable_body_aero, fins[0], fins[1])
		force = Vector3(r[0], r[1], r[2])
		torque = Vector3(r[3], r[4], r[5])
	else:
		var ft := _aero_gd(global_transform, com_w, linear_velocity, angular_velocity, wind_velocity_world,
				atm["rho"], atm["a"], enable_body_aero, fins[0], fins[1])
		force = ft[0]
		torque = ft[1]
	apply_central_force(force)
	apply_torque(torque)
	return force

## Native and GDScript force models on a few flight states: they must agree (printed once).
func _check_native_aero() -> void:
	var fins := _fin_state()
	var worst := 0.0
	var cases := [[Vector3(3, -45, 2), Vector3(0.1, 0.05, -0.2)], [Vector3(20, 30, -5), Vector3(-0.3, 0.2, 0.1)],
			[Vector3(-8, -340, 15), Vector3(0.02, 0.0, 0.05)], [Vector3(0, -2, 0), Vector3.ZERO]]
	for c in cases:
		var com_w := to_global(center_of_mass)
		var r: PackedFloat64Array = _aero.compute(global_transform, com_w, c[0], c[1], Vector3(4, 0, -2), 1.2, 340.0,
				true, fins[0], fins[1])
		var g := _aero_gd(global_transform, com_w, c[0], c[1], Vector3(4, 0, -2), 1.2, 340.0, true, fins[0], fins[1])
		var fg: Vector3 = g[0]
		var tg: Vector3 = g[1]
		worst = maxf(worst, (Vector3(r[0], r[1], r[2]) - fg).length() / maxf(fg.length(), 1.0))
		worst = maxf(worst, (Vector3(r[3], r[4], r[5]) - tg).length() / maxf(tg.length(), 1.0))
	if worst > 1e-4:
		push_error("RocketPhysics: native aerodynamics differ from the GDScript model (relative %.2e); using GDScript" % worst)
		_aero = null
	else:
		print("RocketPhysics: native aerodynamics (RocketAeroModel) agree with the GDScript model (relative %.1e)" % worst)

# ---------------------------------- mass -------------------------------------------------
func _update_mass_properties() -> void:
	var lox_f := clampf(lox_kg / lox_capacity_kg, 0.0, 1.0)
	var rp1_f := clampf(rp1_kg / rp1_capacity_kg, 0.0, 1.0)
	# Liquid settles to the tank bottom under thrust: centroid = bottom + fill * height / 2
	var lox_c := lox_tank_y.x + 0.5 * lox_f * (lox_tank_y.y - lox_tank_y.x)
	var rp1_c := rp1_tank_y.x + 0.5 * rp1_f * (rp1_tank_y.y - rp1_tank_y.x)
	var m := dry_mass_kg + lox_kg + rp1_kg + rcs_gas_kg
	var c := (dry_mass_kg * dry_com
			+ lox_kg * Vector3(0, lox_c, 0)
			+ rp1_kg * Vector3(0, rp1_c, 0)
			+ rcs_gas_kg * rcs_gas_com) / m
	if m != mass:
		mass = m
	if c != center_of_mass:
		center_of_mass = c

# ---------------------------------- helpers ----------------------------------------------
static func _table(xs: Array, ys: Array, x: float) -> float:
	if x <= xs[0]:
		return ys[0]
	for i in range(1, xs.size()):
		if x <= xs[i]:
			return lerpf(ys[i - 1], ys[i], (x - xs[i - 1]) / (xs[i] - xs[i - 1]))
	return ys[ys.size() - 1]

static func _compress(m: float) -> float:
	if m < 0.8:
		return 1.0 / sqrt(1.0 - m * m)
	if m < 1.2:
		return _table(_PG_MACH, _PG_VALUE, m)
	return minf(1.0 / sqrt(m * m - 1.0), 1.508)
