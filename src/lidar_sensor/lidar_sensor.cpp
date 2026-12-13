#include "lidar_sensor.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <new>

using namespace godot;

namespace {

constexpr float TAU = 6.28318530717958647692f;
constexpr float DEG_TO_RAD = 0.01745329251994329577f;
constexpr uint32_t LIDAR_FORMAT_XYZ_HIT_F32 = 1;

uint64_t monotonic_time_ns() {
	struct timespec now {};
	clock_gettime(CLOCK_MONOTONIC, &now);
	return static_cast<uint64_t>(now.tv_sec) * 1000000000ULL +
			static_cast<uint64_t>(now.tv_nsec);
}

void copy_string(char *p_destination, size_t p_size, const String &p_value) {
	const CharString utf8 = p_value.utf8();
	std::snprintf(p_destination, p_size, "%s", utf8.get_data());
}

} // namespace

void LiDARSensorROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_vertical_channels", "value"), &LiDARSensorROS::set_vertical_channels);
	ClassDB::bind_method(D_METHOD("get_vertical_channels"), &LiDARSensorROS::get_vertical_channels);
	ClassDB::bind_method(D_METHOD("set_min_vertical_angle_deg", "value"), &LiDARSensorROS::set_min_vertical_angle_deg);
	ClassDB::bind_method(D_METHOD("get_min_vertical_angle_deg"), &LiDARSensorROS::get_min_vertical_angle_deg);
	ClassDB::bind_method(D_METHOD("set_max_vertical_angle_deg", "value"), &LiDARSensorROS::set_max_vertical_angle_deg);
	ClassDB::bind_method(D_METHOD("get_max_vertical_angle_deg"), &LiDARSensorROS::get_max_vertical_angle_deg);
	ClassDB::bind_method(D_METHOD("set_horizontal_steps", "value"), &LiDARSensorROS::set_horizontal_steps);
	ClassDB::bind_method(D_METHOD("get_horizontal_steps"), &LiDARSensorROS::get_horizontal_steps);
	ClassDB::bind_method(D_METHOD("set_scan_frequency_hz", "value"), &LiDARSensorROS::set_scan_frequency_hz);
	ClassDB::bind_method(D_METHOD("get_scan_frequency_hz"), &LiDARSensorROS::get_scan_frequency_hz);
	ClassDB::bind_method(D_METHOD("set_max_range", "value"), &LiDARSensorROS::set_max_range);
	ClassDB::bind_method(D_METHOD("get_max_range"), &LiDARSensorROS::get_max_range);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "value"), &LiDARSensorROS::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &LiDARSensorROS::get_collision_mask);
	ClassDB::bind_method(D_METHOD("set_show_point_cloud", "value"), &LiDARSensorROS::set_show_point_cloud);
	ClassDB::bind_method(D_METHOD("get_show_point_cloud"), &LiDARSensorROS::get_show_point_cloud);
	ClassDB::bind_method(D_METHOD("set_point_size", "value"), &LiDARSensorROS::set_point_size);
	ClassDB::bind_method(D_METHOD("get_point_size"), &LiDARSensorROS::get_point_size);
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &LiDARSensorROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &LiDARSensorROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_topic_name", "value"), &LiDARSensorROS::set_topic_name);
	ClassDB::bind_method(D_METHOD("get_topic_name"), &LiDARSensorROS::get_topic_name);
	ClassDB::bind_method(D_METHOD("set_frame_id", "value"), &LiDARSensorROS::set_frame_id);
	ClassDB::bind_method(D_METHOD("get_frame_id"), &LiDARSensorROS::get_frame_id);

	ADD_GROUP("Velodyne Specs", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "vertical_channels", PROPERTY_HINT_RANGE, "1,128,1"),
			"set_vertical_channels", "get_vertical_channels");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "min_vertical_angle_deg"),
			"set_min_vertical_angle_deg", "get_min_vertical_angle_deg");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_vertical_angle_deg"),
			"set_max_vertical_angle_deg", "get_max_vertical_angle_deg");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "horizontal_steps", PROPERTY_HINT_RANGE, "1,4096,1"),
			"set_horizontal_steps", "get_horizontal_steps");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "scan_frequency_hz", PROPERTY_HINT_RANGE, "0.1,60,0.1,or_greater"),
			"set_scan_frequency_hz", "get_scan_frequency_hz");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"),
			"set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "topic_name"),
			"set_topic_name", "get_topic_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "frame_id"),
			"set_frame_id", "get_frame_id");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_range", PROPERTY_HINT_RANGE, "0.01,1000,0.01,or_greater"),
			"set_max_range", "get_max_range");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS),
			"set_collision_mask", "get_collision_mask");

	ADD_GROUP("Visualization", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "show_point_cloud"),
			"set_show_point_cloud", "get_show_point_cloud");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "point_size", PROPERTY_HINT_RANGE, "0.001,1,0.001,or_greater"),
			"set_point_size", "get_point_size");
}

LiDARSensorROS::~LiDARSensorROS() {
	cleanup_shared_memory();
}

int LiDARSensorROS::get_total_rays() const {
	return vertical_channels * horizontal_steps;
}

void LiDARSensorROS::set_vertical_channels(int p_value) {
	if (p_value < 1 ||
			static_cast<int64_t>(p_value) * horizontal_steps > std::numeric_limits<int>::max()) {
		UtilityFunctions::printerr("vertical_channels must be positive and produce a valid ray count");
		return;
	}
	vertical_channels = p_value;
	refresh_sensor_data();
}

void LiDARSensorROS::set_min_vertical_angle_deg(float p_value) {
	min_vertical_angle_deg = p_value;
	refresh_sensor_data();
}

void LiDARSensorROS::set_max_vertical_angle_deg(float p_value) {
	max_vertical_angle_deg = p_value;
	refresh_sensor_data();
}

void LiDARSensorROS::set_horizontal_steps(int p_value) {
	if (p_value < 1 ||
			static_cast<int64_t>(p_value) * vertical_channels > std::numeric_limits<int>::max()) {
		UtilityFunctions::printerr("horizontal_steps must be positive and produce a valid ray count");
		return;
	}
	horizontal_steps = p_value;
	refresh_sensor_data();
}

void LiDARSensorROS::set_scan_frequency_hz(float p_value) {
	if (p_value <= 0.0f) {
		UtilityFunctions::printerr("scan_frequency_hz must be greater than zero");
		return;
	}
	scan_frequency_hz = p_value;
	scan_time_accumulator = 0.0;
}

void LiDARSensorROS::set_ipc_id(const String &p_value) {
	const CharString utf8 = p_value.utf8();
	if (!ipc::is_valid_ipc_id(utf8.get_data())) {
		UtilityFunctions::printerr("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	if (registered && p_value != ipc_id) {
		UtilityFunctions::printerr("ipc_id cannot be changed while the sensor is active");
		return;
	}
	ipc_id = p_value;
}

void LiDARSensorROS::set_topic_name(const String &p_value) {
	topic_name = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update LiDAR registry topic");
	}
}

void LiDARSensorROS::set_frame_id(const String &p_value) {
	frame_id = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update LiDAR registry frame_id");
	}
}

void LiDARSensorROS::set_max_range(float p_value) {
	if (p_value <= 0.0f) {
		UtilityFunctions::printerr("max_range must be greater than zero");
		return;
	}
	max_range = p_value;
}

void LiDARSensorROS::set_collision_mask(int64_t p_value) {
	collision_mask = static_cast<uint32_t>(p_value);
}

void LiDARSensorROS::set_show_point_cloud(bool p_value) {
	show_point_cloud = p_value;
	if (multimesh_instance) {
		multimesh_instance->set_visible(show_point_cloud);
	}
	if (show_point_cloud && is_inside_tree() && !multimesh_instance) {
		create_visualizer();
	}
}

void LiDARSensorROS::set_point_size(float p_value) {
	if (p_value <= 0.0f) {
		UtilityFunctions::printerr("point_size must be greater than zero");
		return;
	}
	point_size = p_value;
	if (point_mesh.is_valid()) {
		point_mesh->set_size(Vector3(point_size, point_size, point_size));
	}
}

void LiDARSensorROS::refresh_sensor_data() {
	if (local_ray_dirs.empty()) {
		return;
	}
	generate_ray_directions();
	if (multimesh.is_valid()) {
		multimesh->set_instance_count(get_total_rays());
	}
	if (shm_fd != -1 || shm_ptr) {
		cleanup_shared_memory();
		init_shared_memory();
	}
}

void LiDARSensorROS::init_shared_memory() {
	initialize_sensor_ipc();
}

ipc::IpcDescriptor LiDARSensorROS::make_registry_descriptor() const {
	ipc::IpcDescriptor descriptor {};
	copy_string(descriptor.ipc_id, sizeof(descriptor.ipc_id), ipc_id);
	std::snprintf(descriptor.stream_type, sizeof(descriptor.stream_type), "lidar");
	std::snprintf(descriptor.shm_name, sizeof(descriptor.shm_name), "%s", shm_name.c_str());
	copy_string(descriptor.topic_name, sizeof(descriptor.topic_name), topic_name);
	copy_string(descriptor.frame_id, sizeof(descriptor.frame_id), frame_id);
	descriptor.state = ipc::IPC_ACTIVE;
	return descriptor;
}

bool LiDARSensorROS::update_registry_descriptor() {
	return registered && registry.update_ipc(make_registry_descriptor());
}

bool LiDARSensorROS::initialize_sensor_ipc() {
	const CharString id_utf8 = ipc_id.utf8();
	if (!ipc::is_valid_ipc_id(id_utf8.get_data())) {
		UtilityFunctions::printerr("Invalid ipc_id; set a unique ASCII IPC ID");
		return false;
	}
	shm_name = ipc::ipc_data_name(id_utf8.get_data());
	const int ray_count = get_total_rays();
	const size_t payload_size = static_cast<size_t>(ray_count) * 4 * sizeof(float);
	if (payload_size > std::numeric_limits<uint32_t>::max()) {
		UtilityFunctions::printerr("LiDAR point buffer exceeds the shared-memory ABI limit");
		return false;
	}
	shm_size = sizeof(ipc::DataHeader) + payload_size;

	shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
	if (shm_fd == -1) {
		UtilityFunctions::printerr("Failed to create LiDAR shared memory; ipc_id may already be in use");
		return false;
	}

	if (ftruncate(shm_fd, static_cast<off_t>(shm_size)) == -1) {
		UtilityFunctions::printerr("Failed to resize LiDAR shared memory");
		cleanup_shared_memory();
		return false;
	}

	shm_ptr = mmap(nullptr, shm_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
	if (shm_ptr == MAP_FAILED) {
		UtilityFunctions::printerr("Failed to map LiDAR shared memory");
		shm_ptr = nullptr;
		cleanup_shared_memory();
		return false;
	}

	header = static_cast<ipc::DataHeader *>(shm_ptr);
	ipc::initialize_data_header(
			header,
			ipc::DATA_LIDAR,
			static_cast<uint32_t>(payload_size),
			static_cast<uint32_t>(ray_count));

	points_buffer = reinterpret_cast<float *>(
			static_cast<uint8_t *>(shm_ptr) + sizeof(ipc::DataHeader));
	if (!registry.register_ipc(make_registry_descriptor())) {
		UtilityFunctions::printerr("Failed to register LiDAR sensor; ipc_id must be unique");
		cleanup_shared_memory();
		return false;
	}
	registered = true;
	return true;
}

void LiDARSensorROS::cleanup_shared_memory() {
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
	points_buffer = nullptr;

	if (shm_fd != -1) {
		close(shm_fd);
		shm_unlink(shm_name.c_str());
		shm_fd = -1;
	}
	shm_name.clear();
}

void LiDARSensorROS::generate_ray_directions() {
	const int ray_count = get_total_rays();
	local_ray_dirs.resize(static_cast<size_t>(ray_count));
	world_hit_positions.resize(static_cast<size_t>(ray_count));
	hit_flags.resize(static_cast<size_t>(ray_count), 0);

	for (int h = 0; h < horizontal_steps; ++h) {
		const float azimuth = (static_cast<float>(h) / horizontal_steps) * TAU;
		const float cos_az = std::cos(azimuth);
		const float sin_az = std::sin(azimuth);

		for (int v = 0; v < vertical_channels; ++v) {
			const float t = static_cast<float>(v) / std::max(1, vertical_channels - 1);
			const float elevation =
					(min_vertical_angle_deg +
							(max_vertical_angle_deg - min_vertical_angle_deg) * t) *
					DEG_TO_RAD;
			const float cos_el = std::cos(elevation);
			const float sin_el = std::sin(elevation);
			const int index = h * vertical_channels + v;
			local_ray_dirs[static_cast<size_t>(index)] = Vector3(
					cos_el * sin_az,
					sin_el,
					-cos_el * cos_az);
		}
	}
}

void LiDARSensorROS::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	set_physics_process(true);
	generate_ray_directions();
	init_shared_memory();
	if (show_point_cloud) {
		create_visualizer();
	}
}

void LiDARSensorROS::_exit_tree() {
	cleanup_shared_memory();
}

void LiDARSensorROS::create_visualizer() {
	if (multimesh_instance) {
		return;
	}

	multimesh.instantiate();
	multimesh->set_transform_format(MultiMesh::TRANSFORM_3D);
	multimesh->set_instance_count(get_total_rays());

	point_mesh.instantiate();
	point_mesh->set_size(Vector3(point_size, point_size, point_size));

	Ref<StandardMaterial3D> material;
	material.instantiate();
	material->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
	material->set_albedo(Color(0.1, 0.9, 1.0));
	point_mesh->set_material(material);
	multimesh->set_mesh(point_mesh);

	multimesh_instance = memnew(MultiMeshInstance3D);
	multimesh_instance->set_multimesh(multimesh);
	multimesh_instance->set_as_top_level(true);
	multimesh_instance->set_visible(show_point_cloud);
	add_child(multimesh_instance);
}

void LiDARSensorROS::update_visualizer() {
	if (!multimesh_instance || !show_point_cloud) {
		return;
	}

	const Transform3D hidden_transform(
			Basis().scaled(Vector3(0.0, 0.0, 0.0)),
			Vector3());
	for (size_t i = 0; i < hit_flags.size(); ++i) {
		const Transform3D point_transform =
				hit_flags[i] != 0
						? Transform3D(Basis(), world_hit_positions[i])
						: hidden_transform;
		multimesh->set_instance_transform(static_cast<int32_t>(i), point_transform);
	}
}

void LiDARSensorROS::_physics_process(double delta) {
	if (Engine::get_singleton()->is_editor_hint() || !points_buffer) {
		return;
	}

	const double scan_interval = 1.0 / scan_frequency_hz;
	scan_time_accumulator += delta;
	if (scan_time_accumulator < scan_interval) {
		return;
	}
	scan_time_accumulator = std::fmod(scan_time_accumulator, scan_interval);

	Ref<World3D> world = get_world_3d();
	if (world.is_null()) {
		return;
	}

	current_space_state = world->get_direct_space_state();
	if (!current_space_state) {
		return;
	}

	current_global_transform = get_global_transform();
	const uint64_t writing_sequence = ipc::begin_frame_write(header);

	const Callable task_callable = callable_mp(this, &LiDARSensorROS::raycast_worker);
	const WorkerThreadPool::GroupID group_id =
			WorkerThreadPool::get_singleton()->add_group_task(
					task_callable,
					get_total_rays(),
					64,
					true);
	WorkerThreadPool::get_singleton()->wait_for_group_task_completion(group_id);

	header->timestamp_ns = monotonic_time_ns();
	header->payload_bytes = static_cast<uint32_t>(
			static_cast<size_t>(get_total_rays()) * 4 * sizeof(float));
	header->format = LIDAR_FORMAT_XYZ_HIT_F32;
	header->point_count = static_cast<uint32_t>(
			std::count(hit_flags.begin(), hit_flags.end(), static_cast<uint8_t>(1)));
	header->flags = 0;
	ipc::finish_frame_write(header, writing_sequence);
	update_visualizer();
}

void LiDARSensorROS::raycast_worker(int64_t index) {
	const size_t point_index = static_cast<size_t>(index);
	const Vector3 origin = current_global_transform.origin;
	const Vector3 direction =
			current_global_transform.basis.xform(local_ray_dirs[point_index]);
	const Vector3 target = origin + direction * max_range;

	const Ref<PhysicsRayQueryParameters3D> query =
			PhysicsRayQueryParameters3D::create(origin, target, collision_mask);
	query->set_collide_with_areas(false);
	query->set_collide_with_bodies(true);
	const Dictionary result = current_space_state->intersect_ray(query);

	if (!result.is_empty()) {
		const Vector3 hit_position = result["position"];
		const Vector3 local_hit = current_global_transform.xform_inv(hit_position);

		world_hit_positions[point_index] = hit_position;
		hit_flags[point_index] = 1;
		const size_t offset = point_index * 4;
		points_buffer[offset] = local_hit.x;
		points_buffer[offset + 1] = local_hit.y;
		points_buffer[offset + 2] = local_hit.z;
		points_buffer[offset + 3] = 1.0f;
	} else {
		hit_flags[point_index] = 0;
		const size_t offset = point_index * 4;
		points_buffer[offset] = 0.0f;
		points_buffer[offset + 1] = 0.0f;
		points_buffer[offset + 2] = 0.0f;
		points_buffer[offset + 3] = 0.0f;
	}
}
