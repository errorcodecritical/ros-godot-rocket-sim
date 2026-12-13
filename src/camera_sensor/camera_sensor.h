#pragma once

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/sub_viewport.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include "common/sensor_ipc.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace godot {

class CameraSensorROS : public Camera3D {
	GDCLASS(CameraSensorROS, Camera3D)

private:
	String topic_name = "/camera/image_raw";
	String frame_id = "camera_link";
	String ipc_id = "camera";
	float stream_rate_hz = 30.0f;
	double elapsed_time = 0.0;
	bool capture_requested = false;
	bool render_hooked = false;
	bool warned_unsupported_format = false;
	// capture timing (ROS2GODOT_CAMERA_PROFILE=1)
	int profile_enabled = -1;
	int profile_frames = 0;
	uint64_t profile_readback_us = 0;
	uint64_t profile_copy_us = 0;
	bool warned_local_time = false;
	ipc::SimClockReader sim_clock;
	SubViewport *capture_viewport = nullptr;
	Camera3D *capture_camera = nullptr;

	int shm_fd = -1;
	void *shm_ptr = nullptr;
	size_t shm_size = 0;
	size_t data_capacity = 0;
	ipc::DataHeader *header = nullptr;
	ipc::CameraConfig *config = nullptr;
	uint8_t *image_buffer = nullptr;
	std::string shm_name;
	ipc::Registry registry;
	bool registered = false;
	Callable post_draw_callable;

	void init_shared_memory(size_t p_capacity);
	void cleanup_shared_memory();
	void capture_frame();
	void fill_config();
	void _on_frame_post_draw();
	void create_capture_viewport();
	void sync_capture_camera();
	bool update_registry_descriptor();
	ipc::IpcDescriptor make_registry_descriptor() const;

protected:
	static void _bind_methods();

public:
	~CameraSensorROS() override;

	void _ready() override;
	void _process(double delta) override;
	void _exit_tree() override;

	void set_topic_name(const String &p_value);
	String get_topic_name() const { return topic_name; }
	void set_frame_id(const String &p_value);
	String get_frame_id() const { return frame_id; }
	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_stream_rate_hz(float p_value);
	float get_stream_rate_hz() const { return stream_rate_hz; }
};

} // namespace godot
