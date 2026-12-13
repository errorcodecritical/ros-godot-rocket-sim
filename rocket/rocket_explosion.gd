class_name RocketExplosion
extends Node3D
## One-shot vehicle explosion, built at runtime (no assets): flash, fireball bursts,
## burning debris, a lingering ground fire, a rising smoke column and a scorch mark.
## Spawned by RocketFailure at the vehicle's position; it frees itself when done.
## `size` scales everything (1 = a hop-sized booster with a few tonnes of propellant left).

@export var size := 1.0
@export var ground_y := NAN            # world y of the ground below (scorch + fire); NAN = none
@export var lifetime_s := 40.0

var _flash: OmniLight3D
var _t := 0.0
var _bursts: Array = []                # [time, GPUParticles3D]
var _fire: GPUParticles3D
var _soft: Texture2D

func _ready() -> void:
	add_to_group(&"rocket_explosion_fx")
	_soft = _make_soft_texture()
	var s := size
	# flash
	_flash = OmniLight3D.new()
	_flash.light_color = Color(1.0, 0.75, 0.4)
	_flash.omni_range = 140.0 * s
	_flash.light_energy = 0.0
	_flash.shadow_enabled = false
	add_child(_flash)
	# fireball: one big burst, two secondary ones slightly later and offset
	_bursts.append([0.0, _fireball(Vector3.ZERO, 1.0 * s, 160)])
	_bursts.append([0.18, _fireball(Vector3(randf_range(-3, 3), 4.0, randf_range(-3, 3)) * s, 0.7 * s, 90)])
	_bursts.append([0.45, _fireball(Vector3(randf_range(-4, 4), 1.0, randf_range(-4, 4)) * s, 0.55 * s, 70)])
	# burning debris (particles with gravity and their own smoke trails would be costly: sparks only)
	_bursts.append([0.0, _debris(s)])
	# smoke column
	var smoke := _smoke(s)
	_bursts.append([0.25, smoke])
	# ground: lingering fire and scorch
	if not is_nan(ground_y):
		var local_ground := Vector3(0, ground_y - global_position.y, 0)
		_fire = _ground_fire(local_ground, s)
		_bursts.append([0.3, _fire])
		_scorch(local_ground, s)

func _process(delta: float) -> void:
	_t += delta
	for b in _bursts:
		if b[0] >= 0.0 and _t >= b[0]:
			(b[1] as GPUParticles3D).restart()
			(b[1] as GPUParticles3D).emitting = true
			b[0] = -1.0
	# flash: fast rise, ~1 s decay with flicker
	var e := 0.0
	if _t < 0.08:
		e = _t / 0.08
	else:
		e = exp(-(_t - 0.08) / 0.35) + 0.25 * exp(-(_t - 0.08) / 3.0) * randf_range(0.6, 1.0)
	_flash.light_energy = 30.0 * e * size
	if _fire and _t > 9.0 and _fire.emitting:
		_fire.emitting = false
	if _t > lifetime_s:
		queue_free()

## Fire and smoke riding on a wreck piece (called by RocketFailure once both are in the tree).
func attach_fire(piece: Node3D, strength := 1.0) -> void:
	if not is_instance_valid(piece):
		return
	var s := size * strength
	var fire := _ground_fire(Vector3.ZERO, s * 0.5)
	remove_child(fire)
	piece.add_child(fire)
	fire.position = Vector3.ZERO
	(fire.process_material as ParticleProcessMaterial).emission_box_extents = Vector3(1.0, 1.0, 1.0) * s
	fire.restart()
	fire.emitting = true
	var smoke := _smoke(s * 0.5)
	remove_child(smoke)
	piece.add_child(smoke)
	smoke.position = Vector3.ZERO
	smoke.restart()
	smoke.emitting = true
	var t := get_tree().create_timer(randf_range(10.0, 18.0))
	t.timeout.connect(func():
		if is_instance_valid(fire):
			fire.emitting = false)

# ------------------------------------------------------------------------ emitters
func _fireball(at: Vector3, s: float, amount: int) -> GPUParticles3D:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	m.emission_sphere_radius = 2.5 * s
	m.direction = Vector3.UP
	m.spread = 180.0
	m.initial_velocity_min = 8.0 * s
	m.initial_velocity_max = 30.0 * s
	m.gravity = Vector3(0, 4.0, 0)                 # hot gas rises
	m.damping_min = 12.0
	m.damping_max = 20.0
	m.angle_min = -180.0
	m.angle_max = 180.0
	m.angular_velocity_min = -40.0
	m.angular_velocity_max = 40.0
	m.scale_min = 0.7
	m.scale_max = 1.3
	m.scale_curve = _curve([Vector2(0, 0.35), Vector2(0.25, 1.0), Vector2(1, 1.6)])
	m.color_ramp = _ramp(PackedFloat32Array([0.0, 0.08, 0.3, 0.6, 1.0]),
		PackedColorArray([Color(4.0, 3.4, 2.4, 1.0), Color(3.2, 1.8, 0.5, 0.95), Color(1.6, 0.5, 0.1, 0.8),
			Color(0.25, 0.1, 0.05, 0.6), Color(0.05, 0.05, 0.05, 0.0)]), true)
	return _particles(m, _material(true), 9.0 * s, amount, 2.4, at, 0.95)

func _debris(s: float) -> GPUParticles3D:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	m.emission_sphere_radius = 1.5 * s
	m.direction = Vector3.UP
	m.spread = 75.0
	m.initial_velocity_min = 20.0 * s
	m.initial_velocity_max = 55.0 * s
	m.gravity = Vector3(0, -9.8, 0)
	m.damping_min = 0.5
	m.damping_max = 1.5
	m.scale_min = 0.4
	m.scale_max = 1.0
	m.color_ramp = _ramp(PackedFloat32Array([0.0, 0.5, 1.0]),
		PackedColorArray([Color(4.0, 2.2, 0.8, 1.0), Color(2.0, 0.7, 0.2, 0.9), Color(0.3, 0.1, 0.05, 0.0)]), true)
	return _particles(m, _material(true), 0.8 * s, 90, 3.5, Vector3.ZERO, 1.0)

func _smoke(s: float) -> GPUParticles3D:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_SPHERE
	m.emission_sphere_radius = 4.0 * s
	m.direction = Vector3.UP
	m.spread = 25.0
	m.initial_velocity_min = 4.0
	m.initial_velocity_max = 10.0
	m.gravity = Vector3(0, 1.2, 0)
	m.damping_min = 0.3
	m.damping_max = 0.8
	m.angle_min = -180.0
	m.angle_max = 180.0
	m.angular_velocity_min = -10.0
	m.angular_velocity_max = 10.0
	m.scale_min = 1.0
	m.scale_max = 1.6
	m.scale_curve = _curve([Vector2(0, 0.4), Vector2(1, 2.6)])
	m.color_ramp = _ramp(PackedFloat32Array([0.0, 0.1, 0.5, 1.0]),
		PackedColorArray([Color(0.12, 0.1, 0.09, 0.0), Color(0.12, 0.11, 0.1, 0.75), Color(0.25, 0.24, 0.24, 0.45),
			Color(0.4, 0.4, 0.42, 0.0)]))
	var p := _particles(m, _material(false), 10.0 * s, 140, 16.0, Vector3(0, 3, 0), 0.0)
	p.one_shot = false                             # a column for a while, then stops (see below)
	var stop := get_tree().create_timer(12.0)
	stop.timeout.connect(func():
		if is_instance_valid(p):
			p.emitting = false)
	return p

func _ground_fire(at: Vector3, s: float) -> GPUParticles3D:
	var m := ParticleProcessMaterial.new()
	m.emission_shape = ParticleProcessMaterial.EMISSION_SHAPE_BOX
	m.emission_box_extents = Vector3(5.0, 0.3, 5.0) * s
	m.direction = Vector3.UP
	m.spread = 15.0
	m.initial_velocity_min = 2.0
	m.initial_velocity_max = 6.0
	m.gravity = Vector3(0, 3.0, 0)
	m.damping_min = 1.0
	m.damping_max = 2.0
	m.angle_min = -180.0
	m.angle_max = 180.0
	m.scale_curve = _curve([Vector2(0, 0.6), Vector2(0.3, 1.0), Vector2(1, 0.3)])
	m.color_ramp = _ramp(PackedFloat32Array([0.0, 0.3, 0.7, 1.0]),
		PackedColorArray([Color(3.0, 1.8, 0.5, 0.0), Color(2.5, 1.0, 0.2, 0.8), Color(0.8, 0.25, 0.05, 0.4),
			Color(0.05, 0.05, 0.05, 0.0)]), true)
	var p := _particles(m, _material(true), 3.5 * s, 80, 1.4, at + Vector3(0, 0.5, 0), 0.0)
	p.one_shot = false
	return p

func _scorch(at: Vector3, s: float) -> void:
	var g := Gradient.new()
	g.offsets = PackedFloat32Array([0.0, 0.55, 1.0])
	g.colors = PackedColorArray([Color(0.02, 0.02, 0.02, 0.85), Color(0.05, 0.04, 0.03, 0.55), Color(0, 0, 0, 0)])
	var t := GradientTexture2D.new()
	t.gradient = g
	t.fill = GradientTexture2D.FILL_RADIAL
	t.fill_from = Vector2(0.5, 0.5)
	t.fill_to = Vector2(1.0, 0.5)
	var mat := StandardMaterial3D.new()
	mat.albedo_texture = t
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	var q := PlaneMesh.new()
	q.size = Vector2(26.0, 26.0) * s
	q.material = mat
	var mi := MeshInstance3D.new()
	mi.mesh = q
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	# the scorch mark outlives the explosion: a top-level sibling, placed in world coordinates
	mi.top_level = true
	mi.transform = Transform3D(Basis(), global_position + at + Vector3(0, 0.06, 0))   # just above the ground
	mi.name = "Scorch"
	mi.add_to_group(&"rocket_explosion_fx")
	get_parent().add_child.call_deferred(mi)

# ------------------------------------------------------------------------ helpers
func _particles(pm: ParticleProcessMaterial, mat: StandardMaterial3D, quad: float, amount: int,
		lifetime: float, at: Vector3, explosiveness: float) -> GPUParticles3D:
	var p := GPUParticles3D.new()
	p.amount = amount
	p.lifetime = lifetime
	p.one_shot = true
	p.explosiveness = explosiveness
	p.randomness = 0.3
	p.local_coords = false
	p.fixed_fps = 0                                # one update per rendered frame, however fast sim time runs
	p.process_material = pm
	var q := QuadMesh.new()
	q.size = Vector2(quad, quad)
	q.material = mat
	p.draw_pass_1 = q
	p.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	p.visibility_aabb = AABB(Vector3(-300, -100, -300), Vector3(600, 500, 600))
	p.position = at
	p.emitting = false
	add_child(p)
	return p

func _material(additive: bool) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.billboard_mode = BaseMaterial3D.BILLBOARD_PARTICLES
	m.billboard_keep_scale = true
	m.vertex_color_use_as_albedo = true
	m.albedo_texture = _soft
	m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	m.blend_mode = BaseMaterial3D.BLEND_MODE_ADD if additive else BaseMaterial3D.BLEND_MODE_MIX
	m.proximity_fade_enabled = true
	m.proximity_fade_distance = 1.5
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

func _curve(points: Array) -> CurveTexture:
	var c := Curve.new()
	for pt: Vector2 in points:
		c.add_point(pt)
	var t := CurveTexture.new()
	t.curve = c
	return t

func _ramp(offsets: PackedFloat32Array, colors: PackedColorArray, hdr := false) -> GradientTexture1D:
	var g := Gradient.new()
	g.offsets = offsets
	g.colors = colors
	var t := GradientTexture1D.new()
	t.gradient = g
	t.use_hdr = hdr
	return t
