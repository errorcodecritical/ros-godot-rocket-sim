class_name RocketFailure
extends Node
## Vehicle-loss detection: child of the Rocket (RocketPhysics). When a fault destroys the
## vehicle it calls RocketPhysics.destroy() (thrust, RCS and aerodynamics off, body frozen,
## collisions off), hides the vehicle and spawns a RocketExplosion where it was.
##
## Faults (thresholds mirror rocket_common/vehicle.py CRASH_*; keep in sync):
##   hard landing   a foot touches the ground faster than hard_landing_mps (vertical)
##   legs stowed    a foot touches the ground faster than stowed_contact_mps with the legs
##                  not fully deployed (the foot shapes stand in for the legs)
##   body impact    any non-foot shape touches the ground faster than body_impact_mps
##                  (centre-of-mass speed plus rotation at the nose)
##   tip-over       resting on the ground tilted beyond tip_over_deg
##   manual         key K, when allow_manual_trigger (for checking the effect)
## The reason is printed, kept in RocketPhysics.destroyed_reason and recorded in the
## telemetry (`destroyed` = 1) so recordings and checks can see it.

@export var enabled := true
@export var hard_landing_mps := 6.0
@export var stowed_contact_mps := 1.0
@export var body_impact_mps := 3.0
@export var tip_over_deg := 45.0
@export var arm_after_s := 1.0           # ignore the contacts of the first second (settling on the pad)
@export var allow_manual_trigger := true
@export var explosion_scale := 1.0
## Leave a wreck: the vehicle's parts (hull sections, engine bells, fins, legs, sensor pods)
## become charred physics bodies thrown apart by the blast, instead of disappearing.
@export var break_up := true
@export var burning_pieces := 3
## Blast speed given to the pieces [m/s], scaled up with the impact speed
@export var blast_speed_mps := Vector2(2.0, 14.0)
@export_flags_3d_physics var debris_layer := 4
@export_flags_3d_physics var ground_mask := 1

const HALF_LENGTH_M := 14.0

var _rocket: RocketPhysics
var _actuators: Node
var _prev_vel := Vector3.ZERO
var _prev_ang := Vector3.ZERO
var _t := 0.0

func _ready() -> void:
	_rocket = get_parent() as RocketPhysics
	if _rocket == null:
		push_error("RocketFailure: the parent must be a RocketPhysics body")
		enabled = false
		return
	_actuators = _rocket.get_node_or_null(^"Actuators")
	_rocket.contact_monitor = true
	_rocket.max_contacts_reported = maxi(_rocket.max_contacts_reported, 8)
	_rocket.body_shape_entered.connect(_on_body_shape_entered)

func _physics_process(delta: float) -> void:
	if not enabled or _rocket.destroyed:
		return
	_t += delta
	# velocity before this tick's step = the velocity a contact in this step happens at
	_prev_vel = _rocket.linear_velocity
	_prev_ang = _rocket.angular_velocity
	if _t > arm_after_s and _rocket.get_contact_count() > 0:
		var tilt := rad_to_deg(_rocket.global_transform.basis.y.angle_to(Vector3.UP))
		if tilt > tip_over_deg:
			destroy("tip-over (%.0f deg on the ground)" % tilt)
			return
	if allow_manual_trigger and Input.is_physical_key_pressed(KEY_K):
		destroy("manual trigger")

func _on_body_shape_entered(_body_rid: RID, body: Node, _body_shape: int, local_shape: int) -> void:
	if not enabled or _rocket.destroyed or _t < arm_after_s:
		return
	if body and body.is_in_group(&"rocket_debris"):
		return
	var owner_id := _rocket.shape_find_owner(local_shape)
	var shape_node := _rocket.shape_owner_get_owner(owner_id) as Node
	var foot := shape_node != null and String(shape_node.name).begins_with("Collision_Foot")
	if foot:
		var vz := -_prev_vel.y
		if vz > hard_landing_mps:
			destroy("hard landing (%.1f m/s vertical)" % vz)
		elif not _legs_deployed() and _prev_vel.length() > stowed_contact_mps:
			destroy("touchdown with the legs stowed (%.1f m/s)" % _prev_vel.length())
	else:
		var speed := _prev_vel.length() + _prev_ang.length() * HALF_LENGTH_M
		if speed > body_impact_mps:
			destroy("body impact (%s, %.1f m/s)" % [str(shape_node.name) if shape_node else "?", speed])

func _legs_deployed() -> bool:
	if _actuators and _actuators.has_method(&"legs_deployed"):
		return bool(_actuators.call(&"legs_deployed"))
	return true

## Destroy the vehicle now (also callable from other scripts, e.g. a fault injector).
func destroy(reason: String) -> void:
	if _rocket.destroyed:
		return
	var at := _rocket.global_transform * Vector3(0, -6.0, 0)    # lower half: where the propellant is
	var propellant := _rocket.lox_kg + _rocket.rp1_kg
	print_rich("[color=orange]Rocket destroyed: %s (t %.2f s, %.0f kg propellant)[/color]" % [reason, _t, propellant])
	var vel := _prev_vel
	var ang := _prev_ang
	_rocket.destroy(reason)
	var pieces: Array[RigidBody3D] = []
	if break_up:
		pieces = _break_up(vel, ang, propellant)
	_hide_vehicle(_rocket)
	var fx := RocketExplosion.new()
	fx.size = explosion_scale * clampf(0.6 + 0.6 * sqrt(propellant / 7000.0), 0.6, 1.3)
	var q := PhysicsRayQueryParameters3D.create(at + Vector3.UP * 2.0, at + Vector3.DOWN * 200.0, ground_mask,
		[_rocket.get_rid()])
	var hit := _rocket.get_world_3d().direct_space_state.intersect_ray(q)
	if not hit.is_empty():
		fx.ground_y = hit.position.y
		at.y = maxf(at.y, hit.position.y + 2.0)
	var parent := _rocket.get_parent()
	var parent_xf := Transform3D()
	if parent is Node3D:
		parent_xf = (parent as Node3D).global_transform
	fx.transform = parent_xf.affine_inverse() * Transform3D(Basis(), at)
	parent.add_child.call_deferred(fx)
	# the biggest pieces keep burning
	pieces.sort_custom(func(a: RigidBody3D, b: RigidBody3D): return a.mass > b.mass)
	for i in mini(burning_pieces, pieces.size()):
		fx.attach_fire.call_deferred(pieces[i], 1.0 if i == 0 else 0.6)

var _hidden: Array[VisualInstance3D] = []

func _hide_vehicle(n: Node) -> void:
	# Geometry, engines, fins, legs, sensor pods; cameras keep rendering (SubViewports).
	for c in n.get_children():
		if c is SubViewport:
			continue
		if c is VisualInstance3D and not (c is Camera3D) and not (c is Light3D) and (c as VisualInstance3D).visible:
			(c as VisualInstance3D).visible = false
			_hidden.append(c)
		_hide_vehicle(c)

## Undo a destruction for the next test run (rocket/monte_carlo.gd resets the body itself):
## wreck, explosion and scorch removed, vehicle visible again.
func reset() -> void:
	_t = 0.0
	_prev_vel = Vector3.ZERO
	_prev_ang = Vector3.ZERO
	for n in get_tree().get_nodes_in_group(&"rocket_debris"):
		n.queue_free()
	for n in get_tree().get_nodes_in_group(&"rocket_explosion_fx"):
		n.queue_free()
	for vi in _hidden:
		if is_instance_valid(vi):
			vi.visible = true
	_hidden.clear()

# ------------------------------------------------------------------------- wreck
const _PIECE_PARENTS := [^"Geometry", ^"Propulsion", ^"Aerodynamics", ^"LandingGear", ^"SensorPods"]

func _break_up(vel: Vector3, ang: Vector3, propellant: float) -> Array[RigidBody3D]:
	var pieces: Array[RigidBody3D] = []
	var world := _rocket.get_parent()
	var char_mat := StandardMaterial3D.new()
	char_mat.albedo_color = Color(0.03, 0.025, 0.02, 0.72)
	char_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	char_mat.roughness = 1.0
	# how hard it hit: a slow hard landing slumps, a fast impact scatters the parts
	var severity := clampf((vel.length() - hard_landing_mps) / 20.0, 0.0, 1.0)
	if vel.length() < hard_landing_mps:
		severity = 0.3                                   # manual trigger, tip-over: a blast anyway
	severity = clampf(severity + 0.3 * propellant / 7000.0, 0.0, 1.0)
	var blast := lerpf(blast_speed_mps.x, blast_speed_mps.y, severity)
	var centre := _rocket.global_transform * Vector3(0, -6.0, 0)
	var world_inv := Transform3D()
	if world is Node3D:
		world_inv = (world as Node3D).global_transform.affine_inverse()
	for path in _PIECE_PARENTS:
		var group := _rocket.get_node_or_null(path)
		if group == null:
			continue
		for root in group.get_children():
			if root is Node3D and String(root.name) != "RCS":
				var body := _make_piece(root as Node3D, char_mat, world_inv)
				if body == null:
					continue
				var com: Vector3 = (root as Node3D).global_transform * body.center_of_mass
				var out: Vector3 = com - centre
				out.y = absf(out.y) * 0.5 + 1.0
				var dir: Vector3 = out.normalized()
				body.linear_velocity = vel * lerpf(0.6, 0.2, severity) + ang.cross(com - _rocket.global_position) \
					+ dir * blast * randf_range(0.5, 1.0) * clampf(4000.0 / body.mass, 0.15, 1.5)
				body.angular_velocity = Vector3(randf_range(-1, 1), randf_range(-1, 1), randf_range(-1, 1)) * blast * 0.15
				world.add_child.call_deferred(body)
				pieces.append(body)
	return pieces

## One rigid body carrying copies of every mesh under `root`, with a box collider around them.
func _make_piece(root: Node3D, char_mat: Material, world_inv: Transform3D) -> RigidBody3D:
	var meshes: Array[MeshInstance3D] = []
	_collect_meshes(root, meshes)
	if meshes.is_empty():
		return null
	var body := RigidBody3D.new()
	body.name = "Wreck_%s" % root.name
	body.add_to_group(&"rocket_debris")
	body.collision_layer = debris_layer
	body.collision_mask = 1 | debris_layer
	body.transform = world_inv * root.global_transform   # in the parent it is added to (the world)
	body.continuous_cd = true
	var inv := root.global_transform.affine_inverse()
	var aabb := AABB()
	var first := true
	for m in meshes:
		var copy := MeshInstance3D.new()
		copy.mesh = m.mesh
		for i in m.get_surface_override_material_count():
			copy.set_surface_override_material(i, m.get_surface_override_material(i))
		copy.material_override = m.material_override
		copy.material_overlay = char_mat
		copy.transform = inv * m.global_transform
		body.add_child(copy)
		var box := copy.transform * m.get_aabb()
		aabb = box if first else aabb.merge(box)
		first = false
	var shape := BoxShape3D.new()
	shape.size = aabb.size.max(Vector3(0.2, 0.2, 0.2))
	var col := CollisionShape3D.new()
	col.shape = shape
	col.position = aabb.get_center()
	body.add_child(col)
	# aluminium-ish: ~60 kg per m^3 of bounding box (hollow structure), within reason
	body.mass = clampf(aabb.size.x * aabb.size.y * aabb.size.z * 60.0, 20.0, 12000.0)
	body.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	body.center_of_mass = aabb.get_center()
	return body

func _collect_meshes(n: Node, out: Array[MeshInstance3D]) -> void:
	if n is SubViewport or String(n.name) == "FlameRig":      # cameras; RocketEffects' engine flames
		return
	if n is MeshInstance3D and (n as MeshInstance3D).mesh != null and (n as MeshInstance3D).is_visible_in_tree():
		out.append(n)
	for c in n.get_children():
		_collect_meshes(c, out)
