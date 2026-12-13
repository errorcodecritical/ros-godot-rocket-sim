#include "tf_nodes.h"
#include "common/frames.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <dirent.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <vector>

using namespace godot;

namespace {

uint64_t monotonic_time_ns() {
	struct timespec now {};
	clock_gettime(CLOCK_MONOTONIC, &now);
	return static_cast<uint64_t>(now.tv_sec) * 1000000000ULL +
			static_cast<uint64_t>(now.tv_nsec);
}

bool read_fixed_string(const char *p_buffer, size_t p_capacity, std::string &r_value) {
	const void *terminator = std::memchr(p_buffer, '\0', p_capacity);
	if (!terminator) {
		return false;
	}
	r_value.assign(p_buffer, static_cast<const char *>(terminator) - p_buffer);
	return !r_value.empty();
}

// Conversions use the shared convention in common/frames.h.
Basis ros_to_godot_basis(const float *p_xyzw) {
	const Quaternion ros_rotation(p_xyzw[0], p_xyzw[1], p_xyzw[2], p_xyzw[3]);
	return frames::ros_to_godot(Basis(ros_rotation.normalized()));
}

Basis godot_to_ros_basis(const Basis &p_basis) {
	return frames::godot_to_ros(p_basis);
}

Vector3 ros_to_godot_vector(const float *p_xyz) {
	return frames::ros_to_godot(Vector3(p_xyz[0], p_xyz[1], p_xyz[2]));
}

Vector3 godot_to_ros_vector(const Vector3 &p_vector) {
	return frames::godot_to_ros(p_vector);
}

bool copy_frame_name(char *p_destination, size_t p_capacity, const String &p_name) {
	std::string name = p_name.utf8().get_data();
	while (!name.empty() && name.front() == '/') {
		name.erase(name.begin());
	}
	if (name.empty() || name.size() >= p_capacity) {
		return false;
	}
	std::memset(p_destination, 0, p_capacity);
	std::memcpy(p_destination, name.data(), name.size());
	return true;
}

bool copy_string(char *p_destination, size_t p_capacity, const String &p_value) {
	const CharString value = p_value.utf8();
	if (value.length() <= 0 || static_cast<size_t>(value.length()) >= p_capacity) {
		return false;
	}
	std::memset(p_destination, 0, p_capacity);
	std::memcpy(p_destination, value.get_data(), value.length());
	return true;
}

bool valid_ipc_id(const String &p_value) {
	const CharString value = p_value.utf8();
	if (value.length() <= 0 || value.length() > 63) {
		return false;
	}
	for (int64_t index = 0; index < value.length(); ++index) {
		const unsigned char character = static_cast<unsigned char>(value[index]);
		if (!std::isalnum(character) && character != '_' && character != '-') {
			return false;
		}
	}
	return true;
}

bool read_frame_id(Node3D *p_node, String &r_frame_id) {
	if (!p_node) {
		return false;
	}
	const TypedArray<Dictionary> properties = p_node->get_property_list();
	for (int64_t index = 0; index < properties.size(); ++index) {
		const Dictionary property = properties[index];
		if (String(property["name"]) == "frame_id") {
			const Variant value = p_node->get("frame_id");
			if (value.get_type() != Variant::STRING) {
				return false;
			}
			r_frame_id = value;
			return !r_frame_id.is_empty();
		}
	}
	return false;
}

} // namespace

void TfFramePublisher::configure(Node3D *p_owner,
		const NodePath &p_parent_node_path, const NodePath &p_child_node_path,
		const String &p_topic_name, const String &p_ipc_id, bool p_is_static) {
	owner = p_owner;
	parent_node_path = p_parent_node_path;
	child_node_path = p_child_node_path;
	topic_name = p_topic_name;
	ipc_id = p_ipc_id;
	is_static = p_is_static;
	publisher_id = owner
			? (static_cast<uint64_t>(getpid()) << 32) ^
					(owner->get_instance_id() & 0xffffffffULL)
			: 0;
}

TfFramePublisher::~TfFramePublisher() {
	close_ipc();
}

bool TfFramePublisher::open_ipc() {
	if (mapping) {
		return true;
	}
	if (!valid_ipc_id(ipc_id)) {
		UtilityFunctions::printerr("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return false;
	}
	if (!registry.open()) {
		UtilityFunctions::printerr("Could not open the process IPC registry");
		return false;
	}
	const CharString ipc_id_utf8 = ipc_id.utf8();
	const std::string shm_name = ipc::ipc_data_name(ipc_id_utf8.get_data());
	ipc::IpcDescriptor descriptor {};
	std::snprintf(descriptor.ipc_id, sizeof(descriptor.ipc_id), "%s",
			ipc_id_utf8.get_data());
	std::snprintf(descriptor.stream_type, sizeof(descriptor.stream_type), "tf");
	std::snprintf(descriptor.shm_name, sizeof(descriptor.shm_name), "%s",
			shm_name.c_str());
	descriptor.state = ipc::IPC_ACTIVE;
	if (!registry.register_ipc(descriptor)) {
		UtilityFunctions::printerr(
				"ipc_id is already registered for an incompatible IPC stream");
		return false;
	}
	registry_registered = true;
	shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_RDWR, 0666);
	if (shm_fd == -1) {
		UtilityFunctions::printerr("Could not open TF shared memory");
		release_registry_entry();
		return false;
	}
	if (flock(shm_fd, LOCK_EX) == -1) {
		UtilityFunctions::printerr("Could not lock TF shared memory");
		::close(shm_fd);
		shm_fd = -1;
		release_registry_entry();
		return false;
	}
	struct stat status {};
	if (fstat(shm_fd, &status) == -1 ||
			ftruncate(shm_fd, static_cast<off_t>(tf_ipc::SHM_SIZE)) == -1) {
		UtilityFunctions::printerr("Could not size TF shared memory");
		flock(shm_fd, LOCK_UN);
		::close(shm_fd);
		shm_fd = -1;
		release_registry_entry();
		return false;
	}
	mapping_size = tf_ipc::SHM_SIZE;
	mapping = mmap(nullptr, mapping_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
	if (mapping == MAP_FAILED) {
		mapping = nullptr;
		UtilityFunctions::printerr("Could not map TF shared memory");
		flock(shm_fd, LOCK_UN);
		::close(shm_fd);
		shm_fd = -1;
		release_registry_entry();
		return false;
	}
	auto *header = static_cast<tf_ipc::Header *>(mapping);
	if (std::memcmp(header->magic, "GDTFTREE", 8) != 0 ||
			header->abi_version != tf_ipc::ABI_VERSION ||
			header->header_size != sizeof(tf_ipc::Header) ||
			header->max_frames != tf_ipc::MAX_FRAMES ||
			header->frame_count > tf_ipc::MAX_FRAMES ||
			header->heartbeat_ns == 0 ||
			monotonic_time_ns() < header->heartbeat_ns ||
			monotonic_time_ns() - header->heartbeat_ns >
					tf_ipc::STALE_TIMEOUT_NS) {
		std::memset(mapping, 0, mapping_size);
		std::memcpy(header->magic, "GDTFTREE", 8);
		header->abi_version = tf_ipc::ABI_VERSION;
		header->header_size = sizeof(tf_ipc::Header);
		header->max_frames = tf_ipc::MAX_FRAMES;
		header->heartbeat_ns = monotonic_time_ns();
	}
	flock(shm_fd, LOCK_UN);
	return true;
}

bool TfFramePublisher::update_frame(bool p_update_transform) {
	if (!open_ipc() || !owner) {
		return false;
	}
	Node3D *parent_node = Object::cast_to<Node3D>(
			owner->get_node_or_null(parent_node_path));
	Node3D *child_node = Object::cast_to<Node3D>(
			owner->get_node_or_null(child_node_path));
	String parent_frame_id;
	String child_frame_id;
	if (!parent_node || !child_node ||
			!read_frame_id(parent_node, parent_frame_id) ||
			!read_frame_id(child_node, child_frame_id)) {
		if (!warned_invalid_links) {
			warned_invalid_links = true;
			UtilityFunctions::push_warning(
					"TF publisher requires parent and child Node3D references with non-empty frame_id properties");
		}
		return false;
	}
	parent_node->set_rotation_order(EULER_ORDER_YXZ);
	child_node->set_rotation_order(EULER_ORDER_YXZ);
	std::string child_name = child_frame_id.utf8().get_data();
	while (!child_name.empty() && child_name.front() == '/') {
		child_name.erase(child_name.begin());
	}
	std::string parent_name = parent_frame_id.utf8().get_data();
	while (!parent_name.empty() && parent_name.front() == '/') {
		parent_name.erase(parent_name.begin());
	}
	if (child_name.empty() || child_name.size() >= tf_ipc::FRAME_NAME_SIZE ||
			parent_name.empty() || parent_name.size() >= tf_ipc::FRAME_NAME_SIZE ||
			child_name == parent_name) {
		if (!warned_invalid_links) {
			warned_invalid_links = true;
			UtilityFunctions::push_warning(
					"TF publisher requires distinct, non-empty parent and child frame_id values");
		}
		return false;
	}
	warned_invalid_links = false;
	const CharString topic_utf8 = topic_name.utf8();
	if (topic_utf8.length() <= 0 || topic_utf8.length() >= 128) {
		UtilityFunctions::printerr("TF publisher topic_name must be 1-127 UTF-8 bytes");
		return false;
	}

	tf_ipc::FrameTransform record {};
	if (!copy_frame_name(record.parent_frame, sizeof(record.parent_frame),
				String::utf8(parent_name.c_str())) ||
			!copy_frame_name(record.child_frame, sizeof(record.child_frame),
					String::utf8(child_name.c_str())) ||
			!copy_string(record.topic_name, sizeof(record.topic_name), topic_name)) {
		UtilityFunctions::printerr("Could not encode TF publisher frame metadata");
		return false;
	}
	record.publisher_id = publisher_id;
	record.is_static = is_static ? 1 : 0;
	if (p_update_transform) {
		const Transform3D relative_transform = parent_node->get_global_transform()
				.affine_inverse() * child_node->get_global_transform();
		const double determinant = relative_transform.basis.determinant();
		if (!std::isfinite(relative_transform.origin.x) ||
				!std::isfinite(relative_transform.origin.y) ||
				!std::isfinite(relative_transform.origin.z) ||
				!std::isfinite(determinant) || std::abs(determinant) < 1e-8) {
			UtilityFunctions::printerr("TF publisher cannot publish a singular/non-finite transform");
			return false;
		}
		const Basis ros_basis = godot_to_ros_basis(
				relative_transform.basis.orthonormalized()).orthonormalized();
		const Quaternion rotation = ros_basis.get_rotation_quaternion().normalized();
		const Vector3 translation = godot_to_ros_vector(relative_transform.origin);
		record.translation[0] = static_cast<float>(translation.x);
		record.translation[1] = static_cast<float>(translation.y);
		record.translation[2] = static_cast<float>(translation.z);
		record.rotation_xyzw[0] = static_cast<float>(rotation.x);
		record.rotation_xyzw[1] = static_cast<float>(rotation.y);
		record.rotation_xyzw[2] = static_cast<float>(rotation.z);
		record.rotation_xyzw[3] = static_cast<float>(rotation.w);
	}

	if (flock(shm_fd, LOCK_EX) == -1) {
		UtilityFunctions::printerr("Could not lock TF shared memory for update");
		return false;
	}
	auto *header = static_cast<tf_ipc::Header *>(mapping);
	auto *transforms = reinterpret_cast<tf_ipc::FrameTransform *>(
			static_cast<uint8_t *>(mapping) + sizeof(tf_ipc::Header));
	if (header->frame_count > tf_ipc::MAX_FRAMES) {
		flock(shm_fd, LOCK_UN);
		UtilityFunctions::printerr("TF shared-memory frame count is invalid");
		return false;
	}
	uint32_t frame_index = header->frame_count;
	for (uint32_t index = 0; index < header->frame_count; ++index) {
		if (transforms[index].publisher_id == publisher_id) {
			frame_index = index;
			continue;
		}
		if (std::strncmp(transforms[index].child_frame, record.child_frame,
					tf_ipc::FRAME_NAME_SIZE) == 0) {
			flock(shm_fd, LOCK_UN);
			UtilityFunctions::printerr("Duplicate TF child frame ID in this ipc_id");
			return false;
		}
	}
	if (frame_index == header->frame_count &&
			header->frame_count >= tf_ipc::MAX_FRAMES) {
		flock(shm_fd, LOCK_UN);
		UtilityFunctions::printerr("TF shared-memory frame limit reached");
		return false;
	}

	const uint64_t sequence = __atomic_load_n(&header->sequence, __ATOMIC_RELAXED);
	const uint64_t writing_sequence = (sequence & 1) ? sequence + 2 : sequence + 1;
	__atomic_store_n(&header->sequence, writing_sequence, __ATOMIC_SEQ_CST);
	transforms[frame_index] = record;
	if (frame_index == header->frame_count) {
		++header->frame_count;
	}
	header->heartbeat_ns = monotonic_time_ns();
	__atomic_thread_fence(__ATOMIC_RELEASE);
	__atomic_store_n(&header->sequence, writing_sequence + 1, __ATOMIC_RELEASE);
	flock(shm_fd, LOCK_UN);
	return true;
}

bool TfFramePublisher::heartbeat() {
	if (!open_ipc() || flock(shm_fd, LOCK_EX) == -1) {
		return false;
	}
	auto *header = static_cast<tf_ipc::Header *>(mapping);
	header->heartbeat_ns = monotonic_time_ns();
	flock(shm_fd, LOCK_UN);
	return true;
}

void TfFramePublisher::close_ipc() {
	if (!mapping) {
		if (shm_fd != -1) {
			::close(shm_fd);
			shm_fd = -1;
		}
		release_registry_entry();
		return;
	}
	if (flock(shm_fd, LOCK_EX) == 0) {
		auto *header = static_cast<tf_ipc::Header *>(mapping);
		auto *transforms = reinterpret_cast<tf_ipc::FrameTransform *>(
				static_cast<uint8_t *>(mapping) + sizeof(tf_ipc::Header));
		if (header->frame_count <= tf_ipc::MAX_FRAMES) {
			const uint64_t sequence = __atomic_load_n(&header->sequence, __ATOMIC_RELAXED);
			const uint64_t writing_sequence = (sequence & 1) ? sequence + 2 : sequence + 1;
			__atomic_store_n(&header->sequence, writing_sequence, __ATOMIC_SEQ_CST);
			uint32_t output_index = 0;
			for (uint32_t index = 0; index < header->frame_count; ++index) {
				if (transforms[index].publisher_id != publisher_id) {
					if (output_index != index) {
						transforms[output_index] = transforms[index];
					}
					++output_index;
				}
			}
			header->frame_count = output_index;
			header->heartbeat_ns = monotonic_time_ns();
			__atomic_thread_fence(__ATOMIC_RELEASE);
			__atomic_store_n(&header->sequence, writing_sequence + 1, __ATOMIC_RELEASE);
		}
		flock(shm_fd, LOCK_UN);
	}
	munmap(mapping, mapping_size);
	mapping = nullptr;
	mapping_size = 0;
	::close(shm_fd);
	shm_fd = -1;
	release_registry_entry();
}

void TfFramePublisher::release_registry_entry() {
	if (!registry_registered) {
		return;
	}
	const CharString ipc_id_utf8 = ipc_id.utf8();
	registry.unregister_ipc(ipc_id_utf8.get_data());
	registry_registered = false;
}

void TfPublisherROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_parent_node_path", "value"), &TfPublisherROS::set_parent_node_path);
	ClassDB::bind_method(D_METHOD("get_parent_node_path"), &TfPublisherROS::get_parent_node_path);
	ClassDB::bind_method(D_METHOD("set_child_node_path", "value"), &TfPublisherROS::set_child_node_path);
	ClassDB::bind_method(D_METHOD("get_child_node_path"), &TfPublisherROS::get_child_node_path);
	ClassDB::bind_method(D_METHOD("set_topic_name", "value"), &TfPublisherROS::set_topic_name);
	ClassDB::bind_method(D_METHOD("get_topic_name"), &TfPublisherROS::get_topic_name);
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &TfPublisherROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &TfPublisherROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_is_static", "value"), &TfPublisherROS::set_is_static);
	ClassDB::bind_method(D_METHOD("get_is_static"), &TfPublisherROS::get_is_static);
	ClassDB::bind_method(D_METHOD("set_publish_rate_hz", "value"), &TfPublisherROS::set_publish_rate_hz);
	ClassDB::bind_method(D_METHOD("get_publish_rate_hz"), &TfPublisherROS::get_publish_rate_hz);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "parent_node_path",
					PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Node3D"),
			"set_parent_node_path", "get_parent_node_path");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "child_node_path",
					PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Node3D"),
			"set_child_node_path", "get_child_node_path");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "topic_name"),
			"set_topic_name", "get_topic_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"),
			"set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "is_static"),
			"set_is_static", "get_is_static");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "publish_rate_hz",
					PROPERTY_HINT_RANGE, "1,240,1,or_greater"),
			"set_publish_rate_hz", "get_publish_rate_hz");
}

void TfPublisherROS::_validate_property(PropertyInfo &p_property) const {
    if (p_property.name == String("publish_rate_hz") && is_static) {
        p_property.usage = PROPERTY_USAGE_NONE;
    }
}

TfPublisherROS::~TfPublisherROS() {
	publisher.close();
}

void TfPublisherROS::reconfigure() {
	publisher.configure(this, parent_node_path, child_node_path,
			topic_name, ipc_id, is_static);
}

void TfPublisherROS::set_parent_node_path(const NodePath &p_value) {
	parent_node_path = p_value;
	reconfigure();
}

void TfPublisherROS::set_child_node_path(const NodePath &p_value) {
	child_node_path = p_value;
	reconfigure();
}

void TfPublisherROS::set_topic_name(const String &p_value) {
	topic_name = p_value;
	reconfigure();
}

void TfPublisherROS::set_ipc_id(const String &p_value) {
	if (!Engine::get_singleton()->is_editor_hint() && is_inside_tree()) {
		UtilityFunctions::printerr("ipc_id cannot be changed while TfPublisherROS is active");
		return;
	}
	if (!valid_ipc_id(p_value)) {
		UtilityFunctions::printerr("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	ipc_id = p_value;
	reconfigure();
}

void TfPublisherROS::set_is_static(bool p_value) {
	if (p_value == is_static) {
		return;
	}
	is_static = p_value;
	reconfigure();
	elapsed_time = 0.0;
	heartbeat_elapsed = 0.0;
	if (is_inside_tree() && !Engine::get_singleton()->is_editor_hint()) {
		set_process(true);
		if (is_static) {
			// Publish the (possibly changed) transform immediately so the
			// static latched value is up to date.
			publisher.publish();
		}
	}
	notify_property_list_changed();
}

void TfPublisherROS::set_publish_rate_hz(float p_value) {
	if (!std::isfinite(p_value) || p_value <= 0.0f) {
		UtilityFunctions::printerr("publish_rate_hz must be finite and greater than zero");
		return;
	}
	publish_rate_hz = p_value;
	elapsed_time = 0.0;
}

void TfPublisherROS::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	reconfigure();
	if (publisher.publish()) {
		UtilityFunctions::print(
				String("TfPublisherROS registered topic ") + topic_name +
				(is_static ? " (static, ipc_id=" : " (ipc_id=") + ipc_id + ")");
	}
	set_process(true);
}

void TfPublisherROS::_process(double p_delta) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (is_static) {
		// Dynamic transforms are already latched on the ROS side; only keep
		// the shared-memory block's heartbeat alive.
		heartbeat_elapsed += p_delta;
		if (heartbeat_elapsed >= 1.0) {
			heartbeat_elapsed = std::fmod(heartbeat_elapsed, 1.0);
			publisher.heartbeat_only();
		}
		return;
	}
	elapsed_time += p_delta;
	const double interval = 1.0 / publish_rate_hz;
	if (elapsed_time < interval) {
		return;
	}
	elapsed_time = std::fmod(elapsed_time, interval);
	publisher.publish();
}

void TfPublisherROS::_exit_tree() {
	publisher.close();
}

void TfSubscriberROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_parent_node_path", "value"), &TfSubscriberROS::set_parent_node_path);
	ClassDB::bind_method(D_METHOD("get_parent_node_path"), &TfSubscriberROS::get_parent_node_path);
	ClassDB::bind_method(D_METHOD("set_child_node_path", "value"), &TfSubscriberROS::set_child_node_path);
	ClassDB::bind_method(D_METHOD("get_child_node_path"), &TfSubscriberROS::get_child_node_path);
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &TfSubscriberROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &TfSubscriberROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_shm_dir", "value"), &TfSubscriberROS::set_shm_dir);
	ClassDB::bind_method(D_METHOD("get_shm_dir"), &TfSubscriberROS::get_shm_dir);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "parent_node_path",
					PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Node3D"),
			"set_parent_node_path", "get_parent_node_path");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "child_node_path",
					PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Node3D"),
			"set_child_node_path", "get_child_node_path");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"),
			"set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "shm_dir"),
			"set_shm_dir", "get_shm_dir");
}

TfSubscriberROS::~TfSubscriberROS() {
	disconnect_shared_memory();
}

void TfSubscriberROS::set_parent_node_path(const NodePath &p_value) {
	parent_node_path = p_value;
}

void TfSubscriberROS::set_child_node_path(const NodePath &p_value) {
	child_node_path = p_value;
}

void TfSubscriberROS::set_ipc_id(const String &p_value) {
	if (!valid_ipc_id(p_value)) {
		UtilityFunctions::printerr("ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	if (p_value == ipc_id) {
		return;
	}
	ipc_id = p_value;
	disconnect_shared_memory();
	last_sequence = 0;
}

void TfSubscriberROS::set_shm_dir(const String &p_value) {
	if (p_value == shm_dir) {
		return;
	}
	shm_dir = p_value;
	disconnect_shared_memory();
	last_sequence = 0;
}

void TfSubscriberROS::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	set_process(true);
}

void TfSubscriberROS::_process(double p_delta) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	apply_snapshot();
}

bool TfSubscriberROS::connect_shared_memory() {
	if (mapping) {
		return true;
	}
	if (!valid_ipc_id(ipc_id)) {
		return false;
	}
	// The ROS-to-Godot block is owned by the bridge process, so its name
	// embeds the bridge's session ID. Discover it by scanning shm_dir for
	// godot_ipc_<pid>_<starttime>_<ipc_id> candidates and keep the one with
	// the freshest valid heartbeat.
	const std::string prefix = "godot_ipc_";
	const std::string suffix = "_" + std::string(ipc_id.utf8().get_data());
	const std::string directory = shm_dir.utf8().get_data();
	DIR *dir = opendir(directory.c_str());
	if (!dir) {
		return false;
	}
	std::string best_path;
	uint64_t best_heartbeat = 0;
	while (const dirent *entry = readdir(dir)) {
		const std::string name = entry->d_name;
		if (name.size() <= prefix.size() + suffix.size() ||
				name.compare(0, prefix.size(), prefix) != 0 ||
				name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
			continue;
		}
		const std::string session = name.substr(
				prefix.size(), name.size() - prefix.size() - suffix.size());
		const size_t separator = session.find('_');
		if (separator == std::string::npos || separator == 0 ||
				separator + 1 >= session.size()) {
			continue;
		}
		const std::string pid = session.substr(0, separator);
		const std::string start_time = session.substr(separator + 1);
		const auto is_digits = [](const std::string &value) {
			return !value.empty() && value.find_first_not_of("0123456789") == std::string::npos;
		};
		if (!is_digits(pid) || !is_digits(start_time)) {
			continue;
		}
		const std::string path = directory + "/" + name;
		const int fd = shm_open(("/" + name).c_str(), O_RDONLY, 0);
		if (fd == -1) {
			continue;
		}
		struct stat status {};
		uint64_t heartbeat = 0;
		if (fstat(fd, &status) != -1 &&
				status.st_size == static_cast<off_t>(tf_ipc::SHM_SIZE)) {
			void *probe = mmap(nullptr, tf_ipc::SHM_SIZE, PROT_READ, MAP_SHARED, fd, 0);
			if (probe != MAP_FAILED) {
				const auto *header = static_cast<const tf_ipc::Header *>(probe);
				if (std::memcmp(header->magic, "GDTFTREE", 8) == 0 &&
						header->abi_version == tf_ipc::ABI_VERSION &&
						header->heartbeat_ns > best_heartbeat) {
					best_heartbeat = header->heartbeat_ns;
					best_path = path;
				}
				munmap(probe, tf_ipc::SHM_SIZE);
			}
		}
		::close(fd);
	}
	closedir(dir);
	if (best_path.empty()) {
		return false;
	}

	shm_path = best_path;
	shm_fd = shm_open(("/" + best_path.substr(best_path.find_last_of('/') + 1)).c_str(),
			O_RDONLY, 0);
	if (shm_fd == -1) {
		shm_path.clear();
		return false;
	}
	struct stat status {};
	if (fstat(shm_fd, &status) == -1 ||
			status.st_size != static_cast<off_t>(tf_ipc::SHM_SIZE)) {
		UtilityFunctions::printerr("TF shared-memory block has an invalid size");
		disconnect_shared_memory();
		return false;
	}
	mapping_size = tf_ipc::SHM_SIZE;
	mapping = mmap(nullptr, mapping_size, PROT_READ, MAP_SHARED, shm_fd, 0);
	if (mapping == MAP_FAILED) {
		mapping = nullptr;
		UtilityFunctions::printerr("Could not map TF shared-memory block");
		disconnect_shared_memory();
		return false;
	}
	last_sequence = 0;
	return true;
}

void TfSubscriberROS::disconnect_shared_memory() {
	if (mapping) {
		munmap(mapping, mapping_size);
		mapping = nullptr;
		mapping_size = 0;
	}
	if (shm_fd != -1) {
		::close(shm_fd);
		shm_fd = -1;
	}
	shm_path.clear();
}

bool TfSubscriberROS::apply_snapshot() {
	if (!connect_shared_memory()) {
		return false;
	}
	Node3D *parent_node = Object::cast_to<Node3D>(
			get_node_or_null(parent_node_path));
	Node3D *child_node = Object::cast_to<Node3D>(
			get_node_or_null(child_node_path));
	String child_frame_id;
	if (!parent_node || !child_node ||
			!read_frame_id(child_node, child_frame_id)) {
		if (!warned_invalid_links) {
			warned_invalid_links = true;
			UtilityFunctions::push_warning(
					"TfSubscriberROS requires parent and child Node3D references, and the child node must expose a non-empty frame_id property");
		}
		return false;
	}
	warned_invalid_links = false;
	child_node->set_rotation_order(EULER_ORDER_YXZ);

	std::string child_frame = child_frame_id.utf8().get_data();
	while (!child_frame.empty() && child_frame.front() == '/') {
		child_frame.erase(child_frame.begin());
	}

	const auto *header = static_cast<const tf_ipc::Header *>(mapping);
	if (std::memcmp(header->magic, "GDTFTREE", 8) != 0 ||
			header->abi_version != tf_ipc::ABI_VERSION ||
			header->header_size != sizeof(tf_ipc::Header) ||
			header->max_frames != tf_ipc::MAX_FRAMES ||
			header->frame_count > tf_ipc::MAX_FRAMES) {
		if (!warned_invalid_buffer) {
			warned_invalid_buffer = true;
			UtilityFunctions::printerr("TF shared-memory header is invalid or unsupported");
		}
		return false;
	}
	warned_invalid_buffer = false;

	const uint64_t sequence = __atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE);
	if (sequence & 1) {
		return false;
	}
	const uint32_t frame_count = header->frame_count;
	const auto *transforms = reinterpret_cast<const tf_ipc::FrameTransform *>(
			static_cast<const uint8_t *>(mapping) + sizeof(tf_ipc::Header));
	std::vector<tf_ipc::FrameTransform> snapshot(frame_count);
	if (frame_count > 0) {
		std::memcpy(snapshot.data(), transforms,
				frame_count * sizeof(tf_ipc::FrameTransform));
	}
	const uint64_t completed_sequence = __atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE);
	if (sequence != completed_sequence || (completed_sequence & 1)) {
		return false;
	}
	if (sequence == last_sequence) {
		return true;
	}
	last_sequence = sequence;

	// Apply the newest data for the requested child frame, whether it was
	// published as static or dynamic: both live in the same snapshot.
	for (uint32_t index = 0; index < frame_count; ++index) {
		std::string parent_frame;
		std::string record_child;
		if (!read_fixed_string(transforms[index].parent_frame,
					tf_ipc::FRAME_NAME_SIZE, parent_frame) ||
				!read_fixed_string(transforms[index].child_frame,
						tf_ipc::FRAME_NAME_SIZE, record_child) ||
				parent_frame == record_child) {
			continue;
		}
		if (record_child != child_frame) {
			continue;
		}
		const Vector3 position = ros_to_godot_vector(transforms[index].translation);
		const Basis basis = ros_to_godot_basis(transforms[index].rotation_xyzw);
		const Transform3D relative(basis, position);
		const double determinant = relative.basis.determinant();
		if (!std::isfinite(relative.origin.x) ||
				!std::isfinite(relative.origin.y) ||
				!std::isfinite(relative.origin.z) ||
				!std::isfinite(determinant) || std::abs(determinant) < 1e-8) {
			continue;
		}
		child_node->set_global_transform(
				parent_node->get_global_transform() * relative);
		warned_missing_frame = false;
		return true;
	}
	if (!warned_missing_frame) {
		warned_missing_frame = true;
		UtilityFunctions::push_warning(
				"TfSubscriberROS child frame is not present in the current TF snapshot: " +
				child_frame_id);
	}
	return false;
}

void TfSubscriberROS::_exit_tree() {
	disconnect_shared_memory();
}

GodotClockSource::~GodotClockSource() {
	close_ipc();
}

void GodotClockSource::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (!open_ipc()) {
		UtilityFunctions::printerr("Godot clock source could not open shared memory");
		return;
	}
	set_physics_process(true);
}

void GodotClockSource::_physics_process(double p_delta) {
	if (!header || p_delta <= 0.0) {
		return;
	}
	simulation_time_ns += static_cast<uint64_t>(std::llround(p_delta * 1.0e9));
	const uint64_t writing_sequence = ipc::begin_frame_write(header);
	header->timestamp_ns = simulation_time_ns;
	header->payload_bytes = 0;
	ipc::finish_frame_write(header, writing_sequence);
}

void GodotClockSource::_exit_tree() {
	close_ipc();
}

bool GodotClockSource::open_ipc() {
	const std::string ipc_id = "ros_clock";
	const std::string shm_name = ipc::ipc_data_name(ipc_id);
	mapping_size = sizeof(ipc::DataHeader);

	shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_RDWR, 0666);
	if (shm_fd == -1 || ftruncate(shm_fd, static_cast<off_t>(mapping_size)) == -1) {
		close_ipc();
		return false;
	}
	void *mapped = mmap(nullptr, mapping_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
	if (mapped == MAP_FAILED) {
		close_ipc();
		return false;
	}
	header = static_cast<ipc::DataHeader *>(mapped);
	ipc::initialize_data_header(header, ipc::DATA_CLOCK, 0);
	header->timestamp_ns = 0;
	const uint64_t writing_sequence = ipc::begin_frame_write(header);
	ipc::finish_frame_write(header, writing_sequence);

	ipc::IpcDescriptor descriptor {};
	std::snprintf(descriptor.ipc_id, sizeof(descriptor.ipc_id), "%s", ipc_id.c_str());
	std::snprintf(descriptor.stream_type, sizeof(descriptor.stream_type), "%s", "clock");
	std::snprintf(descriptor.shm_name, sizeof(descriptor.shm_name), "%s", shm_name.c_str());
	std::snprintf(descriptor.topic_name, sizeof(descriptor.topic_name), "%s", "/clock");
	descriptor.state = ipc::IPC_ACTIVE;
	if (!registry.register_ipc(descriptor)) {
		close_ipc();
		return false;
	}
	registry_registered = true;
	return true;
}

void GodotClockSource::close_ipc() {
	if (registry_registered) {
		registry.unregister_ipc("ros_clock");
		registry_registered = false;
	}
	if (header) {
		munmap(header, mapping_size);
		header = nullptr;
	}
	if (shm_fd != -1) {
		close(shm_fd);
		shm_fd = -1;
		shm_unlink(ipc::ipc_data_name("ros_clock").c_str());
	}
	mapping_size = 0;
}
