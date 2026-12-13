class_name GroundTruthOdometryROS
extends Node
## Ground truth for development (oracle navigation, plots, checks): publishes the target
## body's exact pose and velocity as nav_msgs/Odometry through the channel bridge,
## header.frame_id = the GeoReference map frame (ENU at the pad), child_frame_id =
## `child_frame_id` (URDF base_link = the body origin). Twist is in the child frame, as
## nav_msgs/Odometry specifies. The bridge can also broadcast it as the map -> base_link
## transform (`truth_tf`).

@export var target_path: NodePath = ^".."
@export var ipc_id := "ground_truth_odom"
@export var topic_name := "/ground_truth/odom"
@export var child_frame_id := "base_link"
@export var rate_hz := 100.0

# frames.h: ROS (x, y, z) = Godot (x, -z, y); as a matrix acting on Godot vectors.
const M := Basis(Vector3(1, 0, 0), Vector3(0, 0, 1), Vector3(0, -1, 0))

var _geo: GeoReference
var _body: RigidBody3D
var _pub: ChannelPublisherROS
var _accum := 0.0


func _ready() -> void:
	if Engine.is_editor_hint():
		return
	_geo = GeoReference.find(get_tree())
	_body = get_node_or_null(target_path) as RigidBody3D
	if _geo == null or _body == null:
		push_error("GroundTruthOdometryROS: needs a GeoReference in the scene and a RigidBody3D target")
		set_physics_process(false)
		return
	_pub = ChannelPublisherROS.new()
	_pub.name = "Channel_" + ipc_id
	_pub.ipc_id = ipc_id
	_pub.topic_name = topic_name
	# Odometry carries two frames; the channel's frame_id holds "<frame> <child_frame>".
	_pub.frame_id = "%s %s" % [_geo.map_frame, child_frame_id]
	_pub.schema = "odometry"
	_pub.value_names = PackedStringArray(["x", "y", "z", "qx", "qy", "qz", "qw",
			"vx", "vy", "vz", "wx", "wy", "wz"])
	add_child(_pub)


func _physics_process(delta: float) -> void:
	_accum += delta
	if _accum + 1e-9 < 1.0 / maxf(rate_hz, 0.001):
		return
	_accum = 0.0
	var origin := _body.global_position
	var p := _geo.world_to_enu(origin)
	var b_ros := M * _body.global_basis.orthonormalized() * M.transposed()
	var q := b_ros.get_rotation_quaternion()
	var com := _body.global_transform * _body.center_of_mass
	var v_world := _body.linear_velocity + _body.angular_velocity.cross(origin - com)
	var v := b_ros.transposed() * (M * v_world)
	var w := b_ros.transposed() * (M * _body.angular_velocity)
	_pub.publish(PackedFloat64Array([p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z]))
