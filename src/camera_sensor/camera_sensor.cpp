#include "camera_sensor.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/viewport_texture.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>

using namespace godot;

namespace {

constexpr size_t MINIMUM_BUFFER_SIZE = 1024 * 1024;

void copy_string(char *p_destination, size_t p_size, const String &p_value) {
	const CharString utf8 = p_value.utf8();
	std::snprintf(p_destination, p_size, "%s", utf8.get_data());
}

} // namespace

void CameraSensorROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_topic_name", "value"), &CameraSensorROS::set_topic_name);
	ClassDB::bind_method(D_METHOD("get_topic_name"), &CameraSensorROS::get_topic_name);
	ClassDB::bind_method(D_METHOD("set_frame_id", "value"), &CameraSensorROS::set_frame_id);
	ClassDB::bind_method(D_METHOD("get_frame_id"), &CameraSensorROS::get_frame_id);
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &CameraSensorROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &CameraSensorROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_stream_rate_hz", "value"), &CameraSensorROS::set_stream_rate_hz);
	ClassDB::bind_method(D_METHOD("get_stream_rate_hz"), &CameraSensorROS::get_stream_rate_hz);
	ClassDB::bind_method(D_METHOD("_on_frame_post_draw"), &CameraSensorROS::_on_frame_post_draw);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "topic_name"),
			"set_topic_name", "get_topic_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "frame_id"),
			"set_frame_id", "get_frame_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"),
			"set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "stream_rate_hz", PROPERTY_HINT_RANGE, "1,120,1,or_greater"),
			"set_stream_rate_hz", "get_stream_rate_hz");
}

CameraSensorROS::~CameraSensorROS() {
	cleanup_shared_memory();
}

void CameraSensorROS::set_topic_name(const String &p_value) {
	topic_name = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update camera registry topic");
	}
}

void CameraSensorROS::set_frame_id(const String &p_value) {
	frame_id = p_value;
	if (registered && !update_registry_descriptor()) {
		UtilityFunctions::printerr("Failed to update camera registry frame_id");
	}
}

void CameraSensorROS::set_ipc_id(const String &p_value) {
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

void CameraSensorROS::set_stream_rate_hz(float p_value) {
	if (p_value <= 0.0f) {
		UtilityFunctions::printerr("stream_rate_hz must be greater than zero");
		return;
	}
	stream_rate_hz = p_value;
	elapsed_time = 0.0;
}

void CameraSensorROS::init_shared_memory(size_t p_capacity) {
	cleanup_shared_memory();
	data_capacity = p_capacity;
	if (data_capacity > std::numeric_limits<uint32_t>::max()) {
		UtilityFunctions::printerr("Camera image buffer exceeds the shared-memory ABI limit");
		data_capacity = 0;
		return;
	}
	shm_size = sizeof(ipc::DataHeader) + sizeof(ipc::CameraConfig) + data_capacity;

	const CharString id_utf8 = ipc_id.utf8();
	if (!ipc::is_valid_ipc_id(id_utf8.get_data())) {
		UtilityFunctions::printerr("Invalid ipc_id; set a unique ASCII IPC ID");
		return;
	}
	shm_name = ipc::ipc_data_name(id_utf8.get_data());
	shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
	if (shm_fd == -1) {
		UtilityFunctions::printerr("Failed to create camera shared memory; ipc_id may already be in use");
		return;
	}

	if (ftruncate(shm_fd, static_cast<off_t>(shm_size)) == -1) {
		UtilityFunctions::printerr("Failed to resize camera shared memory");
		cleanup_shared_memory();
		return;
	}

	shm_ptr = mmap(nullptr, shm_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
	if (shm_ptr == MAP_FAILED) {
		UtilityFunctions::printerr("Failed to map camera shared memory");
		shm_ptr = nullptr;
		cleanup_shared_memory();
		return;
	}

	header = static_cast<ipc::DataHeader *>(shm_ptr);
	ipc::initialize_data_header(
			header,
			ipc::DATA_CAMERA,
			static_cast<uint32_t>(sizeof(ipc::CameraConfig) + data_capacity));
	header->format = ipc::CAMERA_FORMAT;
	config = reinterpret_cast<ipc::CameraConfig *>(
			static_cast<uint8_t *>(shm_ptr) + sizeof(ipc::DataHeader));
	image_buffer = reinterpret_cast<uint8_t *>(config) + sizeof(ipc::CameraConfig);
	if (!registry.register_ipc(make_registry_descriptor())) {
		UtilityFunctions::printerr("Failed to register camera sensor; ipc_id must be unique");
		cleanup_shared_memory();
		return;
	}
	registered = true;
}

ipc::IpcDescriptor CameraSensorROS::make_registry_descriptor() const {
	ipc::IpcDescriptor descriptor {};
	copy_string(descriptor.ipc_id, sizeof(descriptor.ipc_id), ipc_id);
	std::snprintf(descriptor.stream_type, sizeof(descriptor.stream_type), "camera");
	std::snprintf(descriptor.shm_name, sizeof(descriptor.shm_name), "%s", shm_name.c_str());
	copy_string(descriptor.topic_name, sizeof(descriptor.topic_name), topic_name);
	copy_string(descriptor.frame_id, sizeof(descriptor.frame_id), frame_id);
	descriptor.state = ipc::IPC_ACTIVE;
	return descriptor;
}

bool CameraSensorROS::update_registry_descriptor() {
	return registered && registry.update_ipc(make_registry_descriptor());
}

void CameraSensorROS::cleanup_shared_memory() {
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
	image_buffer = nullptr;
	data_capacity = 0;

	if (shm_fd != -1) {
		close(shm_fd);
		shm_unlink(shm_name.c_str());
		shm_fd = -1;
	}
	shm_name.clear();
}

void CameraSensorROS::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}

	set_process(true);

	size_t initial_capacity = MINIMUM_BUFFER_SIZE;
	Viewport *viewport = get_viewport();
	if (viewport) {
		const Vector2 size = viewport->get_visible_rect().size;
		if (size.x > 0.0 && size.y > 0.0) {
			const size_t viewport_capacity =
					static_cast<size_t>(size.x) * static_cast<size_t>(size.y) * 3;
			if (viewport_capacity > initial_capacity) {
				initial_capacity = viewport_capacity;
			}
		}
	}
	init_shared_memory(initial_capacity);
	create_capture_viewport();

	post_draw_callable = callable_mp(this, &CameraSensorROS::_on_frame_post_draw);
	const Error post_draw_result =
			RenderingServer::get_singleton()->connect("frame_post_draw", post_draw_callable);
	if (post_draw_result == OK) {
		render_hooked = true;
		if (capture_viewport) {
			// Created before the hook existed; from now on render only on capture frames.
			capture_viewport->set_update_mode(SubViewport::UPDATE_DISABLED);
		}
	} else {
		UtilityFunctions::printerr(
				"Could not connect camera frame_post_draw; capturing during process instead");
	}
}

void CameraSensorROS::create_capture_viewport() {
	if (capture_viewport) {
		sync_capture_camera();
		return;
	}
	Viewport *parent_viewport = get_viewport();
	if (!parent_viewport) {
		UtilityFunctions::printerr("Camera sensor has no parent viewport");
		return;
	}

	const Vector2 size = parent_viewport->get_visible_rect().size;
	const Vector2i capture_size(
			MAX(1, static_cast<int>(size.x)),
			MAX(1, static_cast<int>(size.y)));

	capture_viewport = memnew(SubViewport);
	capture_viewport->set_name("SensorCaptureViewport");
	capture_viewport->set_size(capture_size);
	capture_viewport->set_world_3d(get_world_3d());
	// Render only for frames that are captured (see _process); without the
	// frame_post_draw hook the fallback path needs a continuously updated texture.
	capture_viewport->set_update_mode(
			render_hooked ? SubViewport::UPDATE_DISABLED : SubViewport::UPDATE_ALWAYS);
	capture_viewport->set_clear_mode(SubViewport::CLEAR_MODE_ALWAYS);
	add_child(capture_viewport);

	capture_camera = memnew(Camera3D);
	capture_camera->set_name("SensorCaptureCamera");
	capture_camera->set_as_top_level(true);
	capture_camera->set_current(true);
	capture_viewport->add_child(capture_camera);
	sync_capture_camera();
}

void CameraSensorROS::sync_capture_camera() {
	if (!capture_camera || !capture_viewport) {
		return;
	}
	Viewport *parent_viewport = get_viewport();
	if (parent_viewport) {
		const Vector2 size = parent_viewport->get_visible_rect().size;
		const Vector2i capture_size(
				MAX(1, static_cast<int>(size.x)),
				MAX(1, static_cast<int>(size.y)));
		if (capture_viewport->get_size() != capture_size) {
			capture_viewport->set_size(capture_size);
		}
	}
	capture_viewport->set_world_3d(get_world_3d());
	capture_camera->set_global_transform(get_global_transform());
	capture_camera->set_projection(get_projection());
	capture_camera->set_fov(get_fov());
	capture_camera->set_size(get_size());
	capture_camera->set_near(get_near());
	capture_camera->set_far(get_far());
	capture_camera->set_frustum_offset(get_frustum_offset());
	capture_camera->set_h_offset(get_h_offset());
	capture_camera->set_v_offset(get_v_offset());
	capture_camera->set_cull_mask(get_cull_mask());
	capture_camera->set_keep_aspect_mode(get_keep_aspect_mode());
}

void CameraSensorROS::_process(double delta) {
	sync_capture_camera();
	elapsed_time += delta;
	const double interval = 1.0 / stream_rate_hz;
	if (elapsed_time < interval) {
		return;
	}
	elapsed_time = std::fmod(elapsed_time, interval);

	if (render_hooked) {
		// Render the capture viewport in this frame only; frame_post_draw reads it back.
		if (capture_viewport) {
			capture_viewport->set_update_mode(SubViewport::UPDATE_ONCE);
		}
		capture_requested = true;
	} else {
		capture_frame();
	}
}

void CameraSensorROS::_on_frame_post_draw() {
	if (!capture_requested) {
		return;
	}
	capture_requested = false;
	capture_frame();
}

void CameraSensorROS::capture_frame() {
	if (!capture_viewport) {
		return;
	}

	const Ref<ViewportTexture> texture = capture_viewport->get_texture();
	if (texture.is_null()) {
		return;
	}
	const uint64_t t_start = Time::get_singleton()->get_ticks_usec();
	// GPU -> CPU readback: with the Compatibility (OpenGL) renderer this waits for the GPU
	// to finish the frame (synchronous glReadPixels).
	Ref<Image> image = texture->get_image();
	if (image.is_null() || image->is_empty()) {
		return;
	}
	const uint64_t t_readback = Time::get_singleton()->get_ticks_usec();
	// Simulation time of the physics state this frame was rendered from: rendering
	// happens after the frame's physics ticks (physics interpolation off).
	uint64_t time_ns = 0;
	const bool local_time = !sim_clock.read(time_ns);
	if (local_time) {
		time_ns = Time::get_singleton()->get_ticks_usec() * 1000ULL;
		if (!warned_local_time) {
			warned_local_time = true;
			UtilityFunctions::push_warning(
					"CameraSensorROS: no GodotClockSource found; image stamps use engine "
					"ticks and will not line up with /clock");
		}
	}

	const Image::Format source_format = image->get_format();
	if (source_format != Image::FORMAT_RGB8 && source_format != Image::FORMAT_RGBA8) {
		if (!warned_unsupported_format) {
			warned_unsupported_format = true;
			UtilityFunctions::printerr(
					"Camera image format is unsupported; expected RGB8 or RGBA8");
		}
		return;
	}
	// RGBA is packed to RGB while copying into shared memory (alpha is meaningless for a
	// sensor image) - one pass, instead of Image::convert's generic per-pixel conversion
	// into a new image followed by a second copy.
	const uint32_t source_bpp = source_format == Image::FORMAT_RGBA8 ? 4 : 3;
	const uint32_t bytes_per_pixel = 3;

	const uint32_t width = static_cast<uint32_t>(image->get_width());
	const uint32_t height = static_cast<uint32_t>(image->get_height());
	const size_t pixel_count = static_cast<size_t>(width) * height;
	const size_t expected_size = pixel_count * bytes_per_pixel;
	const PackedByteArray data = image->get_data();
	if (expected_size > std::numeric_limits<uint32_t>::max() ||
			static_cast<size_t>(data.size()) < pixel_count * source_bpp) {
		UtilityFunctions::printerr("Camera image data size is invalid for the shared-memory ABI");
		return;
	}

	if (!header || expected_size > data_capacity) {
		const size_t new_capacity = std::max(expected_size, MINIMUM_BUFFER_SIZE);
		init_shared_memory(new_capacity);
		if (!header) {
			return;
		}
	}

	const uint64_t writing_sequence = ipc::begin_frame_write(header);
	fill_config();
	if (source_bpp == 3) {
		std::memcpy(image_buffer, data.ptr(), expected_size);
	} else {
		const uint8_t *src = data.ptr();
		uint8_t *dst = image_buffer;
		for (size_t i = 0; i < pixel_count; ++i, src += 4, dst += 3) {
			dst[0] = src[0];
			dst[1] = src[1];
			dst[2] = src[2];
		}
	}
	header->timestamp_ns = time_ns;
	header->payload_bytes = static_cast<uint32_t>(sizeof(ipc::CameraConfig) + expected_size);
	header->flags = local_time ? ipc::CAMERA_FLAG_LOCAL_TIME : 0;
	header->width = width;
	header->height = height;
	header->format = ipc::CAMERA_FORMAT;
	header->point_count = 0;
	header->max_points = 0;
	ipc::finish_frame_write(header, writing_sequence);

	// Timing of the capture path, averaged: ROS2GODOT_CAMERA_PROFILE=1 in the environment
	const uint64_t t_end = Time::get_singleton()->get_ticks_usec();
	profile_readback_us += t_readback - t_start;
	profile_copy_us += t_end - t_readback;
	if (++profile_frames >= 100) {
		if (profile_enabled < 0) {
			profile_enabled = OS::get_singleton()->get_environment("ROS2GODOT_CAMERA_PROFILE") == "1" ? 1 : 0;
		}
		if (profile_enabled == 1) {
			UtilityFunctions::print(String("CameraSensorROS ") + String(get_name()) + ": " + String::num_int64(width) + "x" +
					String::num_int64(height) + ", per frame: readback " +
					String::num(profile_readback_us / 100.0 / 1000.0, 2) + " ms, pack + shared-memory copy " +
					String::num(profile_copy_us / 100.0 / 1000.0, 2) + " ms");
		}
		profile_frames = 0;
		profile_readback_us = 0;
		profile_copy_us = 0;
	}
}

void CameraSensorROS::fill_config() {
	if (!config) {
		return;
	}
	// Projection parameters of the camera that rendered the frame, so the ROS bridge
	// can publish matching CameraInfo intrinsics.
	const Camera3D *source = capture_camera ? capture_camera : this;
	std::memset(config, 0, sizeof(ipc::CameraConfig));
	config->fov_deg = static_cast<float>(source->get_fov());
	config->keep_aspect = source->get_keep_aspect_mode() == Camera3D::KEEP_WIDTH
			? ipc::CAMERA_KEEP_WIDTH
			: ipc::CAMERA_KEEP_HEIGHT;
	config->projection = static_cast<uint32_t>(source->get_projection());
	config->ortho_size = static_cast<float>(source->get_size());
	config->near_m = static_cast<float>(source->get_near());
	config->far_m = static_cast<float>(source->get_far());
}

void CameraSensorROS::_exit_tree() {
	if (render_hooked && RenderingServer::get_singleton()->is_connected(
									"frame_post_draw", post_draw_callable)) {
		RenderingServer::get_singleton()->disconnect("frame_post_draw", post_draw_callable);
	}
	render_hooked = false;
	capture_requested = false;
	cleanup_shared_memory();
}
