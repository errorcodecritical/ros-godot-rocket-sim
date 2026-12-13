#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/core/object_id.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include "common/sensor_ipc.h"

#include <cstddef>
#include <cstdint>
#include <random>
#include <string>

namespace godot {

class RigidBody3D;

// Simulated IMU rigidly mounted somewhere below a RigidBody3D (or any Node3D).
//
// Every 1/update_rate_hz seconds of physics time it produces, in the sensor frame
// (common/frames.h axes, identical to the URDF/TF link frame of the same name):
//   * orientation of the sensor frame in the world frame,
//   * angular velocity: rotation between consecutive samples / interval (the mean
//     rate over the interval, like an integrating gyro),
//   * specific force: mean over the interval of (acceleration - gravity). With
//     use_body_velocity it integrates, every physics tick, the physics engine's
//     velocity change of the sensor point on the nearest RigidBody3D ancestor,
//     rotated into the sensor frame of that tick (no sculling error). Otherwise it
//     differences global positions (extra lag, float32 noise far from the origin).
// Optional white Gaussian noise (*_noise_std, default 0 = ideal sensor). The ROS
// covariances report max(noise std, simulation accuracy floor)^2.
// Samples are stamped with GodotClockSource simulation time and written to a ring
// buffer so the ROS bridge publishes every one of them.
class IMUSensorROS : public Node3D {
	GDCLASS(IMUSensorROS, Node3D)

private:
	static constexpr uint32_t RING_CAPACITY = 64;

	String ipc_id = "imu";
	String topic_name = "/imu/data";
	String frame_id = "imu_link";
	float update_rate_hz = 100.0f;
	Vector3 gravity = Vector3(0.0, -9.80665, 0.0);
	bool use_project_gravity = true;
	bool use_body_velocity = true;
	float orientation_noise_std = 0.0f;         // rad
	float angular_velocity_noise_std = 0.0f;    // rad/s
	float linear_acceleration_noise_std = 0.0f; // m/s^2
	int64_t noise_seed = 0;                     // 0 = derived from ipc_id

	// Sampling state.
	double phase_time = 0.0;        // time since the last sample slot, for the rate scheduler
	double since_last_sample = 0.0; // actual time covered by the next sample
	uint64_t local_time_ns = 0;
	bool previous_sample_valid = false;
	bool previous_velocity_valid = false;     // position-difference fallback only
	double previous_sample_delta = 0.0;
	Vector3 tick_previous_velocity;           // body velocity path, per tick
	bool tick_velocity_valid = false;
	Vector3 specific_force_integral;          // sum over ticks of R^T (dv - g dt), sensor frame
	double integral_time = 0.0;
	bool integral_valid = true;
	std::mt19937_64 rng;
	std::normal_distribution<double> normal { 0.0, 1.0 };
	Vector3 previous_position;
	Vector3 previous_velocity;
	Quaternion previous_orientation;
	Vector3 effective_gravity;
	ObjectID body_id;
	bool warned_local_time = false;
	bool warned_no_body = false;
	ipc::SimClockReader sim_clock;

	// IPC.
	int shm_fd = -1;
	void *shm_ptr = nullptr;
	size_t shm_size = 0;
	ipc::DataHeader *header = nullptr;
	ipc::ImuConfig *config = nullptr;
	ipc::ImuRecord *records = nullptr;
	uint64_t sample_index = 0;
	std::string shm_name;
	ipc::Registry registry;
	bool registered = false;

	bool initialize_sensor_ipc();
	void cleanup_shared_memory();
	bool update_registry_descriptor();
	ipc::IpcDescriptor make_registry_descriptor() const;
	void publish_sample(uint64_t p_time_ns, bool p_local_time, const Quaternion &p_orientation,
			const Vector3 &p_angular_velocity, const Vector3 &p_linear_acceleration, bool p_valid);
	void sample_physics(double p_delta);
	void update_effective_gravity();
	RigidBody3D *find_body() const;
	bool body_point_velocity(const Vector3 &p_global_position, Vector3 &r_velocity);
	void reset_sampling();
	void write_config();
	void seed_noise();
	Vector3 noise_vector(float p_std);

protected:
	static void _bind_methods();

public:
	~IMUSensorROS() override;

	void _ready() override;
	void _physics_process(double delta) override;
	void _exit_tree() override;

	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_topic_name(const String &p_value);
	String get_topic_name() const { return topic_name; }
	void set_frame_id(const String &p_value);
	String get_frame_id() const { return frame_id; }
	void set_update_rate_hz(float p_value);
	float get_update_rate_hz() const { return update_rate_hz; }
	void set_gravity(const Vector3 &p_value);
	Vector3 get_gravity() const { return gravity; }
	void set_use_project_gravity(bool p_value);
	bool get_use_project_gravity() const { return use_project_gravity; }
	void set_use_body_velocity(bool p_value);
	bool get_use_body_velocity() const { return use_body_velocity; }
	void set_orientation_noise_std(float p_value);
	float get_orientation_noise_std() const { return orientation_noise_std; }
	void set_angular_velocity_noise_std(float p_value);
	float get_angular_velocity_noise_std() const { return angular_velocity_noise_std; }
	void set_linear_acceleration_noise_std(float p_value);
	float get_linear_acceleration_noise_std() const { return linear_acceleration_noise_std; }
	void set_noise_seed(int64_t p_value);
	int64_t get_noise_seed() const { return noise_seed; }
};

} // namespace godot
