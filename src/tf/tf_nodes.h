#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/string.hpp>

#include "common/sensor_ipc.h"
#include "common/tf_ipc.h"

#include <cstdint>
#include <string>

namespace godot {

// Shared-memory writer backing TfPublisherROS. One instance publishes a
// single (parent, child) frame pair into the process TF block.
class TfFramePublisher {
private:
	Node3D *owner = nullptr;
	NodePath parent_node_path;
	NodePath child_node_path;
	String topic_name;
	String ipc_id;
	bool is_static = false;
	bool warned_invalid_links = false;
	ipc::Registry registry;
	bool registry_registered = false;
	uint64_t publisher_id = 0;
	int shm_fd = -1;
	void *mapping = nullptr;
	size_t mapping_size = 0;

	bool open_ipc();
	bool update_frame(bool p_update_transform);
	bool heartbeat();
	void release_registry_entry();
	void close_ipc();

public:
	void configure(Node3D *p_owner, const NodePath &p_parent_node_path,
			const NodePath &p_child_node_path,
			const String &p_topic_name, const String &p_ipc_id, bool p_is_static);
	~TfFramePublisher();
	bool publish() { return update_frame(true); }
	bool heartbeat_only() { return heartbeat(); }
	void close() { close_ipc(); }
};

// Publishes the transform between two Godot nodes to ROS 2 (via the shared
// TF block). Set is_static to publish on tf_static instead of tf; the
// publish_rate_hz property only applies to dynamic publishers.
class TfPublisherROS : public Node3D {
	GDCLASS(TfPublisherROS, Node3D)

private:
	NodePath parent_node_path;
	NodePath child_node_path;
	String topic_name = "/tf";
	String ipc_id = "tf_tree";
	bool is_static = false;
	float publish_rate_hz = 30.0f;
	double elapsed_time = 0.0;
	double heartbeat_elapsed = 0.0;
	TfFramePublisher publisher;

	void reconfigure();

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;

public:
	~TfPublisherROS() override;
	void _ready() override;
	void _process(double p_delta) override;
	void _exit_tree() override;

	void set_parent_node_path(const NodePath &p_value);
	NodePath get_parent_node_path() const { return parent_node_path; }
	void set_child_node_path(const NodePath &p_value);
	NodePath get_child_node_path() const { return child_node_path; }
	void set_topic_name(const String &p_value);
	String get_topic_name() const { return topic_name; }
	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_is_static(bool p_value);
	bool get_is_static() const { return is_static; }
	void set_publish_rate_hz(float p_value);
	float get_publish_rate_hz() const { return publish_rate_hz; }
};

// Applies TF data received from ROS 2 (via the shared TF block written by
// the bridge's ROS-to-Godot direction) to the in-game transform between two
// Godot nodes. Works for both static and dynamic transforms.
class TfSubscriberROS : public Node3D {
	GDCLASS(TfSubscriberROS, Node3D)

private:
	NodePath parent_node_path;
	NodePath child_node_path;
	String ipc_id = "tf_ros";
	String shm_dir = "/dev/shm";
	int shm_fd = -1;
	void *mapping = nullptr;
	size_t mapping_size = 0;
	std::string shm_path;
	uint64_t last_sequence = 0;
	bool warned_invalid_links = false;
	bool warned_missing_frame = false;
	bool warned_invalid_buffer = false;

	bool connect_shared_memory();
	void disconnect_shared_memory();
	bool apply_snapshot();

protected:
	static void _bind_methods();

public:
	~TfSubscriberROS() override;
	void _ready() override;
	void _process(double p_delta) override;
	void _exit_tree() override;

	void set_parent_node_path(const NodePath &p_value);
	NodePath get_parent_node_path() const { return parent_node_path; }
	void set_child_node_path(const NodePath &p_value);
	NodePath get_child_node_path() const { return child_node_path; }
	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_shm_dir(const String &p_value);
	String get_shm_dir() const { return shm_dir; }
};

class GodotClockSource : public Node {
	GDCLASS(GodotClockSource, Node)

private:
	ipc::Registry registry;
	bool registry_registered = false;
	int shm_fd = -1;
	ipc::DataHeader *header = nullptr;
	size_t mapping_size = 0;
	uint64_t simulation_time_ns = 0;

	bool open_ipc();
	void close_ipc();

protected:
	static void _bind_methods() {}

public:
	~GodotClockSource() override;
	void _ready() override;
	void _physics_process(double p_delta) override;
	void _exit_tree() override;
};

} // namespace godot