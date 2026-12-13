#include "imu_sensor.h"
#include "common/frames.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/physics_direct_body_state3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/object.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>

using namespace godot;

namespace {

void copy_string(char *p_destination, size_t p_size, const String &p_value) {
	const CharString utf8 = p_value.utf8();
	std::snprintf(p_destination, p_size, "%s", utf8.get_data());
}

// Accuracy of the simulated (noise-free) measurement, used as the lower bound of
// the reported standard deviations so ROS filters never receive zero covariance.
constexpr float ORIENTATION_STD_FLOOR = 1e-3f;          // rad
constexpr float ANGULAR_VELOCITY_STD_FLOOR = 1e-3f;     // rad/s
constexpr float LINEAR_ACCELERATION_STD_FLOOR = 1e-2f;  // m/s^2

Quaternion quaternion_from_rotation_vector(const Vector3 &p_rotation) {
	const real_t angle = p_rotation.length();
	if (angle < 1e-12) {
		return Quaternion();
	}
	return Quaternion(p_rotation / angle, angle);
}

// Rotation vector (axis * angle, expressed in the `p_from` frame) of the rotation
// from p_from to p_to, computed in double precision. Quaternion::get_axis() is not
// usable here: for |w| > 1 - CMP_EPSILON it returns the raw vector part, which
// made small per-sample rotations (< ~0.009 rad) read as nearly zero.
Vector3 rotation_vector(const Quaternion &p_from, const Quaternion &p_to) {
	const double ax = p_from.x, ay = p_from.y, az = p_from.z, aw = p_from.w;
	const double bx = p_to.x, by = p_to.y, bz = p_to.z, bw = p_to.w;
	// q = conj(from) * to
	double w = aw * bw + ax * bx + ay * by + az * bz;
	double x = aw * bx - ax * bw - ay * bz + az * by;
	double y = aw * by - ay * bw - az * bx + ax * bz;
	double z = aw * bz - az * bw - ax * by + ay * bx;
	if (w < 0.0) {
		w = -w;
		x = -x;
		y = -y;
		z = -z;
	}
	const double n = std::sqrt(x * x + y * y + z * z);
	if (n < 1e-12) {
		return Vector3(2.0 * x, 2.0 * y, 2.0 * z);
	}
	const double scale = 2.0 * std::atan2(n, w) / n;
	return Vector3(x * scale, y * scale, z * scale);
}

} // namespace

void IMUSensorROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &IMUSensorROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &IMUSensorROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_topic_name", "value"), &IMUSensorROS::set_topic_name);
	ClassDB::bind_method(D_METHOD("get_topic_name"), &IMUSensorROS::get_topic_name);
	ClassDB::bind_method(D_METHOD("set_frame_id", "value"), &IMUSensorROS::set_frame_id);
	ClassDB::bind_method(D_METHOD("get_frame_id"), &IMUSensorROS::get_frame_id);
	ClassDB::bind_method(D_METHOD("set_update_rate_hz", "value"), &IMUSensorROS::set_update_rate_hz);
	ClassDB::bind_method(D_METHOD("get_update_rate_hz"), &IMUSensorROS::get_update_rate_hz);
	ClassDB::bind_method(D_METHOD("set_gravity", "value"), &IMUSensorROS::set_gravity);
	ClassDB::bind_method(D_METHOD("get_gravity"), &IMUSensorROS::get_gravity);
	ClassDB::bind_method(D_METHOD("set_use_project_gravity", "value"), &IMUSensorROS::set_use_project_gravity);
	ClassDB::bind_method(D_METHOD("get_use_project_gravity"), &IMUSensorROS::get_use_project_gravity);
	ClassDB::bind_method(D_METHOD("set_use_body_velocity", "value"), &IMUSensorROS::set_use_body_velocity);
	ClassDB::bind_method(D_METHOD("get_use_body_velocity"), &IMUSensorROS::get_use_body_velocity);
	ClassDB::bind_method(D_METHOD("set_orientation_noise_std", "value"), &IMUSensorROS::set_orientation_noise_std);
	ClassDB::bind_method(D_METHOD("get_orientation_noise_std"), &IMUSensorROS::get_orientation_noise_std);
	ClassDB::bind_method(D_METHOD("set_angular_velocity_noise_std", "value"), &IMUSensorROS::set_angular_velocity_noise_std);
	ClassDB::bind_method(D_METHOD("get_angular_velocity_noise_std"), &IMUSensorROS::get_angular_velocity_noise_std);
	ClassDB::bind_method(D_METHOD("set_linear_acceleration_noise_std", "value"), &IMUSensorROS::set_linear_acceleration_noise_std);
	ClassDB::bind_method(D_METHOD("get_linear_acceleration_noise_std"), &IMUSensorROS::get_linear_acceleration_noise_std);
	ClassDB::bind_method(D_METHOD("set_noise_seed", "value"), &IMUSensorROS::set_noise_seed);
	ClassDB::bind_method(D_METHOD("get_noise_seed"), &IMUSensorROS::get_noise_seed);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"),
			"set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "topic_name"),
			"set_topic_name", "get_topic_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "frame_id"),
			"set_frame_id", "get_frame_id");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "update_rate_hz",
							PROPERTY_HINT_RANGE, "1,1000,1,or_greater"),
			"set_update_rate_hz", "get_update_rate_hz");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "use_project_gravity"),
			"set_use_project_gravity", "get_use_project_gravity");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "gravity"),
			"set_gravity", "get_gravity");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "use_body_velocity"),
			"set_use_body_velocity", "get_use_body_velocity");
	ADD_GROUP("Noise", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "orientation_noise_std",
							PROPERTY_HINT_RANGE, "0,0.1,0.0001,or_greater,suffix:rad"),
			"set_orientation_noise_std", "get_orientation_noise_std");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "angular_velocity_noise_std",
							PROPERTY_HINT_RANGE, "0,0.1,0.0001,or_greater,suffix:rad/s"),
			"set_angular_velocity_noise_std", "get_angular_velocity_noise_std");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "linear_acceleration_noise_std",
							PROPERTY_HINT_RANGE, "0,1,0.001,or_greater,suffix:m/s²"),
			"set_linear_acceleration_noise_std", "get_linear_acceleration_noise_std");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "noise_seed"),
			"set_noise_seed", "get_noise_seed");
}

IMUSensorROS::~IMUSensorROS() {
	cleanup_shared_memory();
}

void IMUSensorROS::set_ipc_id(const String &p_value) {
	const CharString utf8 = p_value.utf8();
	if (!ipc::is_valid_ipc_id(utf8.get_data())) {
		UtilityFunctions::printerr(
				"ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	if (registered && p_value != ipc_id) {
		UtilityFunctions::printerr("ipc_id cannot be changed while the sensor is active");
		return;
	}
	ipc_id = p_value;
}

void IMUSensorROS::set_topic_name(const String &p_value) {
	topic_name = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update IMU registry topic");
	}
}

void IMUSensorROS::set_frame_id(const String &p_value) {
	frame_id = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update IMU registry frame_id");
	}
}

void IMUSensorROS::set_update_rate_hz(float p_value) {
	if (!std::isfinite(p_value) || p_value <= 0.0f) {
		UtilityFunctions::printerr("update_rate_hz must be finite and greater than zero");
		return;
	}
	update_rate_hz = p_value;
	phase_time = 0.0;
	const int32_t physics_rate =
			Engine::get_singleton()->get_physics_ticks_per_second();
	if (is_inside_tree() && p_value > physics_rate) {
		UtilityFunctions::push_warning(
				"IMU update_rate_hz exceeds the physics tick rate; samples cannot contain "
				"new measurements faster than the physics loop");
	}
}

void IMUSensorROS::set_gravity(const Vector3 &p_value) {
	gravity = p_value;
	update_effective_gravity();
}

void IMUSensorROS::set_use_project_gravity(bool p_value) {
	use_project_gravity = p_value;
	update_effective_gravity();
}

void IMUSensorROS::set_use_body_velocity(bool p_value) {
	use_body_velocity = p_value;
	reset_sampling();
}

void IMUSensorROS::set_orientation_noise_std(float p_value) {
	orientation_noise_std = std::max(0.0f, p_value);
	write_config();
}

void IMUSensorROS::set_angular_velocity_noise_std(float p_value) {
	angular_velocity_noise_std = std::max(0.0f, p_value);
	write_config();
}

void IMUSensorROS::set_linear_acceleration_noise_std(float p_value) {
	linear_acceleration_noise_std = std::max(0.0f, p_value);
	write_config();
}

void IMUSensorROS::set_noise_seed(int64_t p_value) {
	noise_seed = p_value;
	seed_noise();
}

void IMUSensorROS::seed_noise() {
	uint64_t seed = static_cast<uint64_t>(noise_seed);
	if (seed == 0) {
		// Reproducible per sensor: derived from its ipc_id.
		seed = std::hash<std::string>{}(std::string(ipc_id.utf8().get_data())) | 1u;
	}
	rng.seed(seed);
	normal.reset();
}

Vector3 IMUSensorROS::noise_vector(float p_std) {
	if (p_std <= 0.0f) {
		return Vector3();
	}
	return Vector3(normal(rng), normal(rng), normal(rng)) * p_std;
}

void IMUSensorROS::write_config() {
	if (!header || !config) {
		return;
	}
	const uint64_t writing_sequence = ipc::begin_frame_write(header);
	config->orientation_std_rad = std::max(orientation_noise_std, ORIENTATION_STD_FLOOR);
	config->angular_velocity_std = std::max(angular_velocity_noise_std, ANGULAR_VELOCITY_STD_FLOOR);
	config->linear_acceleration_std =
			std::max(linear_acceleration_noise_std, LINEAR_ACCELERATION_STD_FLOOR);
	config->noise_injected = (orientation_noise_std > 0.0f || angular_velocity_noise_std > 0.0f ||
									 linear_acceleration_noise_std > 0.0f)
			? 1u
			: 0u;
	ipc::finish_frame_write(header, writing_sequence);
}

void IMUSensorROS::update_effective_gravity() {
	effective_gravity = gravity;
	if (!use_project_gravity) {
		return;
	}
	ProjectSettings *settings = ProjectSettings::get_singleton();
	if (!settings) {
		return;
	}
	const double magnitude = settings->get_setting("physics/3d/default_gravity", 9.8);
	const Vector3 direction =
			settings->get_setting("physics/3d/default_gravity_vector", Vector3(0, -1, 0));
	effective_gravity = direction.normalized() * magnitude;
}

void IMUSensorROS::reset_sampling() {
	phase_time = 0.0;
	since_last_sample = 0.0;
	previous_sample_valid = false;
	previous_velocity_valid = false;
	tick_velocity_valid = false;
	specific_force_integral = Vector3();
	integral_time = 0.0;
	integral_valid = true;
}

RigidBody3D *IMUSensorROS::find_body() const {
	for (Node *node = get_parent(); node; node = node->get_parent()) {
		if (RigidBody3D *body = Object::cast_to<RigidBody3D>(node)) {
			return body;
		}
	}
	return nullptr;
}

bool IMUSensorROS::body_point_velocity(const Vector3 &p_global_position, Vector3 &r_velocity) {
	if (!use_body_velocity) {
		return false;
	}
	RigidBody3D *body = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(body_id));
	if (!body) {
		body = find_body();
		body_id = body ? body->get_instance_id() : ObjectID();
		if (!body) {
			if (!warned_no_body) {
				warned_no_body = true;
				UtilityFunctions::push_warning(
						"IMUSensorROS '" + String(get_name()) + "' has no RigidBody3D ancestor; "
						"using position differencing for acceleration");
			}
			return false;
		}
	}
	PhysicsDirectBodyState3D *state =
			PhysicsServer3D::get_singleton()->body_get_direct_state(body->get_rid());
	if (!state) {
		return false;
	}
	// Relative to the body origin, in global axes (PhysicsDirectBodyState3D convention).
	r_velocity = state->get_velocity_at_local_position(
			p_global_position - state->get_transform().origin);
	return true;
}

ipc::IpcDescriptor IMUSensorROS::make_registry_descriptor() const {
	ipc::IpcDescriptor descriptor {};
	copy_string(descriptor.ipc_id, sizeof(descriptor.ipc_id), ipc_id);
	std::snprintf(descriptor.stream_type, sizeof(descriptor.stream_type), "imu");
	std::snprintf(descriptor.shm_name, sizeof(descriptor.shm_name), "%s", shm_name.c_str());
	copy_string(descriptor.topic_name, sizeof(descriptor.topic_name), topic_name);
	copy_string(descriptor.frame_id, sizeof(descriptor.frame_id), frame_id);
	descriptor.state = ipc::IPC_ACTIVE;
	return descriptor;
}

bool IMUSensorROS::update_registry_descriptor() {
	return registered && registry.update_ipc(make_registry_descriptor());
}

bool IMUSensorROS::initialize_sensor_ipc() {
	const CharString id_utf8 = ipc_id.utf8();
	if (!ipc::is_valid_ipc_id(id_utf8.get_data())) {
		UtilityFunctions::printerr("Invalid ipc_id; set a unique ASCII IPC ID");
		return false;
	}

	shm_name = ipc::ipc_data_name(id_utf8.get_data());
	const size_t payload_size = sizeof(ipc::ImuConfig) + RING_CAPACITY * sizeof(ipc::ImuRecord);
	shm_size = sizeof(ipc::DataHeader) + payload_size;
	shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
	if (shm_fd == -1) {
		UtilityFunctions::printerr(
				"Failed to create IMU shared memory; ipc_id may already be in use");
		return false;
	}
	if (ftruncate(shm_fd, static_cast<off_t>(shm_size)) == -1) {
		UtilityFunctions::printerr("Failed to resize IMU shared memory");
		cleanup_shared_memory();
		return false;
	}

	shm_ptr = mmap(nullptr, shm_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
	if (shm_ptr == MAP_FAILED) {
		shm_ptr = nullptr;
		UtilityFunctions::printerr("Failed to map IMU shared memory");
		cleanup_shared_memory();
		return false;
	}

	header = static_cast<ipc::DataHeader *>(shm_ptr);
	ipc::initialize_data_header(header, ipc::DATA_IMU,
			static_cast<uint32_t>(payload_size), RING_CAPACITY);
	header->format = ipc::IMU_FORMAT;
	header->payload_bytes = static_cast<uint32_t>(payload_size);
	uint8_t *payload = static_cast<uint8_t *>(shm_ptr) + sizeof(ipc::DataHeader);
	std::memset(payload, 0, payload_size);
	config = reinterpret_cast<ipc::ImuConfig *>(payload);
	records = reinterpret_cast<ipc::ImuRecord *>(payload + sizeof(ipc::ImuConfig));
	sample_index = 0;
	write_config();

	if (!registry.register_ipc(make_registry_descriptor())) {
		UtilityFunctions::printerr("Failed to register IMU sensor; ipc_id must be unique");
		cleanup_shared_memory();
		return false;
	}
	registered = true;
	return true;
}

void IMUSensorROS::cleanup_shared_memory() {
	if (registered) {
		const CharString id_utf8 = ipc_id.utf8();
		registry.unregister_ipc(id_utf8.get_data());
		registered = false;
	}
	if (shm_ptr) {
		munmap(shm_ptr, shm_size);
		shm_ptr = nullptr;
	}
	header = nullptr;
	config = nullptr;
	records = nullptr;
	if (shm_fd != -1) {
		close(shm_fd);
		shm_unlink(shm_name.c_str());
		shm_fd = -1;
	}
	shm_name.clear();
}

void IMUSensorROS::publish_sample(uint64_t p_time_ns, bool p_local_time,
		const Quaternion &p_orientation, const Vector3 &p_angular_velocity,
		const Vector3 &p_linear_acceleration, bool p_valid) {
	if (!header || !records) {
		return;
	}
	++sample_index;
	ipc::ImuRecord &record = records[(sample_index - 1) % RING_CAPACITY];

	const uint64_t writing_sequence = ipc::begin_frame_write(header);
	record.sample_index = sample_index;
	record.sim_time_ns = p_time_ns;
	record.orientation_xyzw[0] = static_cast<float>(p_orientation.x);
	record.orientation_xyzw[1] = static_cast<float>(p_orientation.y);
	record.orientation_xyzw[2] = static_cast<float>(p_orientation.z);
	record.orientation_xyzw[3] = static_cast<float>(p_orientation.w);
	record.angular_velocity[0] = static_cast<float>(p_angular_velocity.x);
	record.angular_velocity[1] = static_cast<float>(p_angular_velocity.y);
	record.angular_velocity[2] = static_cast<float>(p_angular_velocity.z);
	record.linear_acceleration[0] = static_cast<float>(p_linear_acceleration.x);
	record.linear_acceleration[1] = static_cast<float>(p_linear_acceleration.y);
	record.linear_acceleration[2] = static_cast<float>(p_linear_acceleration.z);
	record.flags = (p_valid ? 0u : ipc::IMU_RECORD_FLAG_INVALID) |
			(p_local_time ? ipc::IMU_RECORD_FLAG_LOCAL_TIME : 0u);
	record.reserved = 0;
	header->timestamp_ns = p_time_ns;
	header->point_count = static_cast<uint32_t>(
			std::min<uint64_t>(sample_index, RING_CAPACITY));
	header->flags = p_valid ? 0 : ipc::FLAG_INVALID;
	ipc::finish_frame_write(header, writing_sequence);
}

void IMUSensorROS::sample_physics(double p_delta) {
	if (p_delta <= 0.0 || !header) {
		return;
	}
	local_time_ns += static_cast<uint64_t>(std::llround(p_delta * 1.0e9));

	const Transform3D sensor_transform = get_global_transform();
	const Basis sensor_basis = sensor_transform.basis.orthonormalized();
	const Basis world_to_sensor = sensor_basis.transposed();
	const Quaternion orientation = sensor_basis.get_rotation_quaternion().normalized();
	const Vector3 position = sensor_transform.origin;

	uint64_t time_ns = 0;
	const bool local_time = !sim_clock.read(time_ns);
	if (local_time) {
		time_ns = local_time_ns;
		if (!warned_local_time) {
			warned_local_time = true;
			UtilityFunctions::push_warning(
					"IMUSensorROS: no GodotClockSource found; IMU stamps use node-local time "
					"and will not line up with /clock");
		}
	}

	Vector3 body_velocity;
	const bool from_body = body_point_velocity(position, body_velocity);

	if (!previous_sample_valid) {
		previous_sample_valid = true;
		previous_position = position;
		previous_orientation = orientation;
		previous_velocity_valid = false;
		previous_sample_delta = 0.0;
		tick_previous_velocity = body_velocity;
		tick_velocity_valid = from_body;
		specific_force_integral = Vector3();
		integral_time = 0.0;
		integral_valid = true;
		phase_time = 0.0;
		since_last_sample = 0.0;
		publish_sample(time_ns, local_time,
				frames::godot_to_ros(sensor_basis).get_rotation_quaternion(),
				Vector3(), Vector3(), false);
		return;
	}

	// Body-velocity path: integrate this tick's velocity change of the sensor point,
	// minus gravity, in the sensor frame of this tick. Summing per tick (instead of
	// rotating the whole interval's change once) keeps rotation during the interval
	// from leaking acceleration between axes.
	if (from_body && tick_velocity_valid) {
		specific_force_integral += world_to_sensor.xform(
				(body_velocity - tick_previous_velocity) - effective_gravity * p_delta);
		integral_time += p_delta;
	} else {
		integral_valid = false;
	}
	tick_previous_velocity = body_velocity;
	tick_velocity_valid = from_body;

	since_last_sample += p_delta;
	phase_time += p_delta;
	const double interval = 1.0 / update_rate_hz;
	if (phase_time + 1e-9 < interval) {
		return;
	}
	// Keep the long-run rate exact for rates that are not a divisor of the tick rate.
	phase_time = std::max(0.0, phase_time - interval);
	if (phase_time >= interval) {
		phase_time = 0.0;
	}
	const double sample_delta = since_last_sample;
	since_last_sample = 0.0;

	const Vector3 angular_velocity_local =
			rotation_vector(previous_orientation, orientation) / sample_delta;

	Vector3 specific_force_local;
	bool acceleration_valid = false;
	if (from_body && integral_valid && integral_time > 0.0) {
		specific_force_local = specific_force_integral / integral_time;
		acceleration_valid = true;
		previous_velocity_valid = false; // the position fallback restarts if ever needed
	} else {
		// Fallback without a RigidBody3D: interval-mean velocities from positions, whose
		// centres are half of both intervals apart.
		const Vector3 velocity = (position - previous_position) / sample_delta;
		if (previous_velocity_valid) {
			const Vector3 world_acceleration = (velocity - previous_velocity) /
					(0.5 * (sample_delta + previous_sample_delta));
			specific_force_local = world_to_sensor.xform(world_acceleration - effective_gravity);
			acceleration_valid = true;
		}
		previous_velocity = velocity;
		previous_velocity_valid = true;
	}
	specific_force_integral = Vector3();
	integral_time = 0.0;
	integral_valid = true;

	previous_position = position;
	previous_orientation = orientation;
	previous_sample_delta = sample_delta;

	Quaternion ros_orientation = frames::godot_to_ros(sensor_basis).get_rotation_quaternion();
	if (orientation_noise_std > 0.0f) {
		// Small random rotation about the sensor axes.
		ros_orientation =
				(ros_orientation * quaternion_from_rotation_vector(noise_vector(orientation_noise_std)))
						.normalized();
	}
	const Vector3 ros_angular_velocity = frames::godot_to_ros(angular_velocity_local) +
			noise_vector(angular_velocity_noise_std);
	const Vector3 ros_specific_force = acceleration_valid
			? frames::godot_to_ros(specific_force_local) + noise_vector(linear_acceleration_noise_std)
			: Vector3();
	publish_sample(time_ns, local_time, ros_orientation, ros_angular_velocity,
			ros_specific_force, acceleration_valid);
}

void IMUSensorROS::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	const int32_t physics_rate =
			Engine::get_singleton()->get_physics_ticks_per_second();
	if (update_rate_hz > physics_rate) {
		UtilityFunctions::push_warning(
				"IMU update_rate_hz (" + String::num(update_rate_hz) +
				" Hz) exceeds the physics tick rate (" +
				String::num_int64(physics_rate) +
				" Hz); increase physics_ticks_per_second for a higher measurement rate");
	}
	update_effective_gravity();
	seed_noise();
	RigidBody3D *body = find_body();
	body_id = body ? body->get_instance_id() : ObjectID();
	reset_sampling();
	if (!initialize_sensor_ipc()) {
		return;
	}
	set_physics_process(true);
}

void IMUSensorROS::_physics_process(double delta) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	sample_physics(delta);
}

void IMUSensorROS::_exit_tree() {
	cleanup_shared_memory();
}
