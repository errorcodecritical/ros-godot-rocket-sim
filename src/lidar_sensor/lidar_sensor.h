#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/multi_mesh.hpp>
#include <godot_cpp/classes/multi_mesh_instance3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/box_mesh.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include "common/sensor_ipc.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace godot {

class LiDARSensorROS : public Node3D {
	GDCLASS(LiDARSensorROS, Node3D)

private:
	int vertical_channels = 16;
	float min_vertical_angle_deg = -15.0f;
	float max_vertical_angle_deg = 15.0f;
	int horizontal_steps = 360;
	float scan_frequency_hz = 10.0f;
	double scan_time_accumulator = 0.0;
	float max_range = 100.0f;
	uint32_t collision_mask = 1;
	bool show_point_cloud = true;
	float point_size = 0.05f;
	String ipc_id = "lidar";
	String topic_name = "/velodyne_points";
	String frame_id = "velodyne";

	std::vector<Vector3> local_ray_dirs;
	std::vector<Vector3> world_hit_positions;
	std::vector<uint8_t> hit_flags;

	int shm_fd = -1;
	void *shm_ptr = nullptr;
	size_t shm_size = 0;
	ipc::DataHeader *header = nullptr;
	float *points_buffer = nullptr;
	std::string shm_name;
	ipc::Registry registry;
	bool registered = false;

	PhysicsDirectSpaceState3D *current_space_state = nullptr;
	Transform3D current_global_transform;
	Ref<MultiMesh> multimesh;
	Ref<BoxMesh> point_mesh;
	MultiMeshInstance3D *multimesh_instance = nullptr;

	void init_shared_memory();
	void cleanup_shared_memory();
	void generate_ray_directions();
	void refresh_sensor_data();
	int get_total_rays() const;
	void create_visualizer();
	void update_visualizer();
	void raycast_worker(int64_t index);
	bool initialize_sensor_ipc();
	bool update_registry_descriptor();
	ipc::IpcDescriptor make_registry_descriptor() const;

protected:
	static void _bind_methods();

public:
	~LiDARSensorROS() override;

	void _ready() override;
	void _physics_process(double delta) override;
	void _exit_tree() override;

	void set_vertical_channels(int p_value);
	int get_vertical_channels() const { return vertical_channels; }
	void set_min_vertical_angle_deg(float p_value);
	float get_min_vertical_angle_deg() const { return min_vertical_angle_deg; }
	void set_max_vertical_angle_deg(float p_value);
	float get_max_vertical_angle_deg() const { return max_vertical_angle_deg; }
	void set_horizontal_steps(int p_value);
	int get_horizontal_steps() const { return horizontal_steps; }
	void set_scan_frequency_hz(float p_value);
	float get_scan_frequency_hz() const { return scan_frequency_hz; }
	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_topic_name(const String &p_value);
	String get_topic_name() const { return topic_name; }
	void set_frame_id(const String &p_value);
	String get_frame_id() const { return frame_id; }
	void set_max_range(float p_value);
	float get_max_range() const { return max_range; }
	void set_collision_mask(int64_t p_value);
	int64_t get_collision_mask() const { return collision_mask; }
	void set_show_point_cloud(bool p_value);
	bool get_show_point_cloud() const { return show_point_cloud; }
	void set_point_size(float p_value);
	float get_point_size() const { return point_size; }
};

} // namespace godot
