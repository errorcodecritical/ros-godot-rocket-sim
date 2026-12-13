class_name RocketEffects
extends Node
## Visual effects for rocket_lander.tscn, driven entirely by RocketPhysics state.
## Add as a child of the Rocket node (or set rocket_path). It builds everything at runtime:
##   * per engine : additive flame-core mesh (flame_core.gdshader), world-space exhaust + smoke
##                  particles (these leave the trail behind), optional OmniLight3D
##   * per RCS    : short cold-gas puff emitter
##   * ground     : dust ring that spawns where the exhaust ray hits the world
## Requires Godot 4.2+. For the glow, enable HDR + Glow in your WorldEnvironment.

@export var rocket_path: NodePath = ^".."
@export var flame_shader: Shader

@export_group("Flame")
## Flame length = exit_radius * this * sqrt(thrust fraction), stretched in vacuum.
@export var flame_length_per_radius := 9.0
@export var flame_intensity := 3.0
@export var nozzle_offset_center := 1.1    # marker -> bell exit, metres
@export var nozzle_offset_outer := 1.2

@export_group("Trail / smoke")
@export var smoke_enabled := true
@export var exhaust_lifetime := 1.4
@export var smoke_lifetime := 5.0          # = trail length in time; raise for a longer trail

@export_group("Light")
@export var engine_lights := true
@export var light_energy := 6.0
@export var light_range := 45.0

@export_group("Ground dust")
@export var dust_enabled := true
@export var dust_range := 60.0             # metres below the center engine that start kicking up dust
@export_flags_3d_physics var ground_mask := 1

class EngineFx:
	var rig: Node3D
	var flame_root: Node3D
	var mat: ShaderMaterial
	var exhaust: GPUParticles3D
	var smoke: GPUParticles3D
	var light: OmniLight3D
	var exit_radius := 0.5

var _rocket: RocketPhysics
var _built := false
var _engine_fx := {}      # StringName -> EngineFx
var _rcs_fx := {}         # StringName -> GPUParticles3D
var _dust: GPUParticles3D
var _dust_pm: ParticleProcessMaterial

var _soft_tex: Texture2D
var _flame_mesh: CylinderMesh
var _exhaust_pm: ParticleProcessMaterial
var _smoke_pm: ParticleProcessMaterial
var _rcs_pm: ParticleProcessMaterial
var _exhaust_mat: StandardMaterial3D
var _smoke_mat: StandardMaterial3D
var _rcs_mat: StandardMaterial3D
var _dust_mat: StandardMaterial3D

func _ready() -> void:
	_rocket = get_node(rocket_path) as RocketPhysics
	if flame_shader == null:
		flame_shader = load("res://rocket/flame_core.gdshader") as Shader
	# RocketPhysics fills its engine list in its own _ready(), which runs after ours if we are its child.
	_build.call_deferred()

# ----------------------------------------------------------------------------------------
# Build
# ----------------------------------------------------------------------------------------
func _build() -> void:
	_soft_tex = _make_soft_texture()

	_flame_mesh = CylinderMesh.new()
	_flame_mesh.top_radius = 1.0
	_flame_mesh.bottom_radius = 0.3
	_flame_mesh.height = 1.0
	_flame_mesh.radial_segments = 24
	_flame_mesh.rings = 12
	_flame_mesh.cap_top = false
	_flame_mesh.cap_bottom = false

	_exhaust_pm = _make_exhaust_pm()
	_smoke_pm = _make_smoke_pm()
	_rcs_pm = _make_rcs_pm()
	_exhaust_mat = _particle_mat(true)
	_smoke_mat = _particle_mat(false)
	_rcs_mat = _particle_mat(true)
	_dust_mat = _particle_mat(false)

	for n in _rocket.get_engine_names():
		_engine_fx[n] = _make_engine_fx(n)
	for n in _rocket.get_rcs_names():
		_rcs_fx[n] = _make_rcs_fx(n)
	if dust_enabled:
		_make_dust()
	_built = true

func _make_engine_fx(n: StringName) -> EngineFx:
	var node := _rocket.get_engine_node(n)
	var fx := EngineFx.new()
	fx.exit_radius = _rocket.get_engine_exit_radius(n)

	# Unscaled rig at the nozzle exit; the flame child is scaled, particles are not.
	fx.rig = Node3D.new()
	fx.rig.name = "FlameRig"
	fx.rig.position = Vector3(0, -(nozzle_offset_center if n == &"center" else nozzle_offset_outer), 0)
	node.add_child(fx.rig)

	fx.flame_root = Node3D.new()
	fx.flame_root.name = "FlameRoot"
	fx.rig.add_child(fx.flame_root)

	var mi := MeshInstance3D.new()
	mi.name = "FlameCore"
	mi.mesh = _flame_mesh
	mi.position = Vector3(0, -0.5, 0)          # nozzle end (top) sits at the rig origin
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	fx.mat = ShaderMaterial.new()
	fx.mat.shader = flame_shader
	fx.mat.set_shader_parameter("intensity", flame_intensity)
	mi.material_override = fx.mat
	fx.flame_root.add_child(mi)

	fx.exhaust = _make_particles(_exhaust_pm, _exhaust_mat, 1.5, 160, exhaust_lifetime)
	fx.exhaust.name = "Exhaust"
	fx.rig.add_child(fx.exhaust)

	fx.smoke = _make_particles(_smoke_pm, _smoke_mat, 3.0, 90, smoke_lifetime)
	fx.smoke.name = "Smoke"
	fx.smoke.draw_order = GPUParticles3D.DRAW_ORDER_VIEW_DEPTH
	fx.rig.add_child(fx.smoke)

	if engine_lights:
		fx.light = OmniLight3D.new()
		fx.light.name = "FlameLight"
		fx.light.light_color = Color(1.0, 0.65, 0.3)
		fx.light.omni_range = light_range
		fx.light.shadow_enabled = false
		fx.light.position = Vector3(0, -1.5, 0)
		fx.light.visible = false
		fx.rig.add_child(fx.light)
	return fx

func _make_rcs_fx(n: StringName) -> GPUParticles3D:
	var p := _make_particles(_rcs_pm, _rcs_mat, 0.6, 28, 0.35)
	p.name = "Puff"
	_rocket.get_rcs_node(n).add_child(p)
	return p

func _make_dust() -> void:
	_dust_pm = ParticleProcessMaterial.new()
	_dust_pm.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_RING
	_dust_pm.emission_ring_axis = Vector3(0, 1, 0)
	_dust_pm.emission_ring_height = 0.2
	_dust_pm.emission_ring_radius = 3.0
	_dust_pm.emission_ring_inner_radius = 1.0
	_dust_pm.direction = Vector3(0, 1, 0)
	_dust_pm.spread = 25.0
	_dust_pm.initial_velocity_min = 1.0
	_dust_pm.initial_velocity_max = 3.0
	_dust_pm.radial_velocity_min = 6.0
	_dust_pm.radial_velocity_max = 14.0
	_dust_pm.gravity = Vector3(0, -0.4, 0)
	_dust_pm.damping_min = 2.0
	_dust_pm.damping_max = 4.0
	_dust_pm.angle_min = -180.0
	_dust_pm.angle_max = 180.0
	_dust_pm.scale_min = 0.8
	_dust_pm.scale_max = 1.4
	_dust_pm.scale_curve = _curve_tex([Vector2(0, 0.4), Vector2(1, 1.8)])
	_dust_pm.color_ramp = _ramp_tex(
		PackedFloat32Array([0.0, 0.15, 0.6, 1.0]),
		PackedColorArray([Color(0.72, 0.66, 0.56, 0.0), Color(0.72, 0.66, 0.56, 0.45),
			Color(0.6, 0.56, 0.5, 0.25), Color(0.55, 0.52, 0.48, 0.0)]))
	_dust = _make_particles(_dust_pm, _dust_mat, 6.0, 120, 3.5)
	_dust.name = "GroundDust"
	_dust.draw_order = GPUParticles3D.DRAW_ORDER_VIEW_DEPTH
	_dust.top_level = true                     # world-space: must not follow the rocket
	add_child(_dust)

# ----------------------------------------------------------------------------------------
# Per frame
# ----------------------------------------------------------------------------------------
func _process(_delta: float) -> void:
	if not _built:
		return
	_update_dust()
	var p_ratio := clampf(float(_rocket.telemetry.get("static_pressure_pa", 101325.0)) / 101325.0, 0.0, 1.0)
	var vac := 1.0 - p_ratio

	for n in _engine_fx:
		var fx: EngineFx = _engine_fx[n]
		var th := _rocket.get_engine_throttle(n)
		var frac := _rocket.get_engine_thrust_fraction(n)
		var on := th > 0.0
		fx.flame_root.visible = on
		fx.exhaust.emitting = on
		fx.smoke.emitting = on and smoke_enabled
		if fx.light:
			fx.light.visible = on
		if not on:
			continue
		var width := fx.exit_radius * (1.0 + 2.0 * vac)
		var flame_len := fx.exit_radius * flame_length_per_radius * sqrt(frac) * (1.0 + 0.8 * vac)
		fx.flame_root.scale = Vector3(width, flame_len, width)
		fx.mat.set_shader_parameter("throttle", th)
		fx.mat.set_shader_parameter("expansion", vac)
		fx.exhaust.amount_ratio = clampf(frac, 0.1, 1.0)
		# Smoke / condensation is mostly a dense-air effect
		fx.smoke.amount_ratio = clampf(frac * lerpf(0.15, 1.0, p_ratio), 0.05, 1.0)
		if fx.light:
			fx.light.light_energy = light_energy * frac * randf_range(0.85, 1.0)

	for n in _rcs_fx:
		(_rcs_fx[n] as GPUParticles3D).emitting = _rocket.get_rcs_level(n) > 0.0

func _update_dust() -> void:
	# visual only: once per rendered frame, not per physics tick
	if not _built or _dust == null:
		return
	var c := _rocket.get_engine_node(&"center")
	if c == null:
		return
	var origin := c.global_position
	var dir := -c.global_transform.basis.y
	var q := PhysicsRayQueryParameters3D.create(origin, origin + dir * dust_range, ground_mask, [_rocket.get_rid()])
	var hit := _rocket.get_world_3d().direct_space_state.intersect_ray(q)

	var intensity := 0.0
	if not hit.is_empty():
		var dist := origin.distance_to(hit.position)
		var thrust := float(_rocket.telemetry.get("thrust_n", 0.0))
		intensity = clampf(thrust / _rocket.center_thrust_vac_n, 0.0, 1.5) * pow(1.0 - dist / dust_range, 1.5)
		_dust.global_position = hit.position
		_dust.global_basis = Basis(Quaternion(Vector3.UP, hit.normal))
		_dust_pm.emission_ring_radius = clampf(2.0 + dist * 0.5, 2.0, 14.0)
		_dust_pm.emission_ring_inner_radius = _dust_pm.emission_ring_radius * 0.3
		_dust_pm.radial_velocity_max = lerpf(6.0, 18.0, clampf(intensity, 0.0, 1.0))
	_dust.emitting = intensity > 0.03
	_dust.amount_ratio = clampf(intensity, 0.05, 1.0)

# ----------------------------------------------------------------------------------------
# Resource factories
# ----------------------------------------------------------------------------------------
func _make_particles(pm: ParticleProcessMaterial, mat: StandardMaterial3D, quad_size: float,
		amount: int, lifetime: float) -> GPUParticles3D:
	var p := GPUParticles3D.new()
	p.amount = amount
	p.lifetime = lifetime
	p.local_coords = false                        # emitted particles stay in the world = trail
	p.fixed_fps = 0                                # one update per rendered frame, however fast sim time runs
	p.process_material = pm
	var q := QuadMesh.new()
	q.size = Vector2(quad_size, quad_size)
	q.material = mat
	p.draw_pass_1 = q
	p.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	# Trail leaves the emitter quickly; keep the cull box large.
	p.visibility_aabb = AABB(Vector3(-500, -800, -500), Vector3(1000, 1000, 1000))
	p.emitting = false
	return p

func _make_exhaust_pm() -> ParticleProcessMaterial:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	m.emission_sphere_radius = 0.3
	m.direction = Vector3(0, -1, 0)               # marker -Y = exhaust direction
	m.spread = 3.0
	m.initial_velocity_min = 40.0
	m.initial_velocity_max = 70.0
	m.gravity = Vector3.ZERO
	m.damping_min = 8.0
	m.damping_max = 12.0
	m.angle_min = -180.0
	m.angle_max = 180.0
	m.scale_min = 0.6
	m.scale_max = 1.0
	m.scale_curve = _curve_tex([Vector2(0, 0.5), Vector2(1, 2.5)])
	m.color_ramp = _ramp_tex(
		PackedFloat32Array([0.0, 0.15, 0.5, 1.0]),
		PackedColorArray([Color(2.5, 2.0, 1.2, 0.8), Color(1.5, 0.8, 0.3, 0.5),
			Color(0.4, 0.2, 0.1, 0.25), Color(0, 0, 0, 0)]), true)
	return m

func _make_smoke_pm() -> ParticleProcessMaterial:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	m.emission_sphere_radius = 0.5
	m.direction = Vector3(0, -1, 0)
	m.spread = 12.0
	m.initial_velocity_min = 6.0
	m.initial_velocity_max = 14.0
	m.gravity = Vector3(0, 0.3, 0)                # slight buoyancy
	m.damping_min = 1.5
	m.damping_max = 3.0
	m.angle_min = -180.0
	m.angle_max = 180.0
	m.scale_min = 1.0
	m.scale_max = 1.6
	m.scale_curve = _curve_tex([Vector2(0, 0.4), Vector2(1, 1.8)])
	m.color_ramp = _ramp_tex(
		PackedFloat32Array([0.0, 0.1, 0.6, 1.0]),
		PackedColorArray([Color(0.9, 0.85, 0.8, 0.0), Color(0.85, 0.85, 0.85, 0.35),
			Color(0.6, 0.6, 0.62, 0.2), Color(0.5, 0.5, 0.52, 0.0)]))
	return m

func _make_rcs_pm() -> ParticleProcessMaterial:
	var m := ParticleProcessMaterial.new()
	m.direction = Vector3(0, -1, 0)
	m.spread = 8.0
	m.initial_velocity_min = 12.0
	m.initial_velocity_max = 20.0
	m.gravity = Vector3.ZERO
	m.scale_min = 0.5
	m.scale_max = 1.0
	m.scale_curve = _curve_tex([Vector2(0, 0.6), Vector2(1, 1.8)])
	m.color_ramp = _ramp_tex(
		PackedFloat32Array([0.0, 0.4, 1.0]),
		PackedColorArray([Color(1.6, 1.8, 2.2, 0.8), Color(0.8, 0.9, 1.2, 0.35), Color(0, 0, 0, 0)]), true)
	return m

func _particle_mat(additive: bool) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.billboard_mode = BaseMaterial3D.BILLBOARD_PARTICLES
	m.billboard_keep_scale = true
	m.vertex_color_use_as_albedo = true
	m.albedo_texture = _soft_tex
	m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	m.blend_mode = BaseMaterial3D.BLEND_MODE_ADD if additive else BaseMaterial3D.BLEND_MODE_MIX
	m.proximity_fade_enabled = true               # soft intersections with the ground
	m.proximity_fade_distance = 1.0
	return m

func _make_soft_texture() -> Texture2D:
	var g := Gradient.new()
	g.offsets = PackedFloat32Array([0.0, 0.4, 1.0])
	g.colors = PackedColorArray([Color(1, 1, 1, 1), Color(1, 1, 1, 0.55), Color(1, 1, 1, 0)])
	var t := GradientTexture2D.new()
	t.gradient = g
	t.fill = GradientTexture2D.FILL_RADIAL
	t.fill_from = Vector2(0.5, 0.5)
	t.fill_to = Vector2(1.0, 0.5)
	t.width = 64
	t.height = 64
	return t

func _curve_tex(points: Array) -> CurveTexture:
	var c := Curve.new()
	for pt: Vector2 in points:
		c.add_point(pt)
	var t := CurveTexture.new()
	t.curve = c
	return t

func _ramp_tex(offsets: PackedFloat32Array, colors: PackedColorArray, hdr := false) -> GradientTexture1D:
	var g := Gradient.new()
	g.offsets = offsets
	g.colors = colors
	var t := GradientTexture1D.new()
	t.gradient = g
	t.use_hdr = hdr
	return t
