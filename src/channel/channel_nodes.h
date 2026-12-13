#pragma once

#include "common/channel_ipc.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

namespace godot {

// Godot -> ROS: publishes a named float64 vector through a registered "channel"
// segment (ipc::ChannelWriter). godot_bridge's channel_bridge maps it to a ROS message
// by `schema`. The segment is created on the first publish(), so a script can set
// value_names and schema in its own _ready (which runs after this node's).
class ChannelPublisherROS : public Node {
	GDCLASS(ChannelPublisherROS, Node)

	String ipc_id = "channel";
	String topic_name = "/channel";
	String frame_id = "";
	String schema = "";
	PackedStringArray value_names;

	ipc::ChannelWriter writer;
	ipc::SimClockReader sim_clock;
	bool failed = false;

	bool ensure_open();
	void reset();

protected:
	static void _bind_methods();

public:
	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_topic_name(const String &p_value);
	String get_topic_name() const { return topic_name; }
	void set_frame_id(const String &p_value);
	String get_frame_id() const { return frame_id; }
	void set_schema(const String &p_value);
	String get_schema() const { return schema; }
	void set_value_names(const PackedStringArray &p_value);
	PackedStringArray get_value_names() const { return value_names; }

	// Writes one sample stamped with the current simulation time; `p_values` must have
	// value_names.size() entries. Returns false if the channel is unavailable.
	bool publish(const PackedFloat64Array &p_values);
	bool is_open() const { return writer.is_open(); }

	void _exit_tree() override;
};

// ROS -> Godot: reads the newest sample of a bridge-owned "channel" segment
// (ipc::ChannelReader). Call poll() once per physics tick, then use the getters.
class ChannelSubscriberROS : public Node {
	GDCLASS(ChannelSubscriberROS, Node)

	String ipc_id = "channel";
	String shm_dir = "/dev/shm";
	double rescan_interval_s = 0.5;

	ipc::ChannelReader reader;
	mutable ipc::SimClockReader sim_clock;
	PackedFloat64Array cached_values;
	PackedStringArray cached_names;
	size_t cached_names_count = static_cast<size_t>(-1);

	void reconfigure();

protected:
	static void _bind_methods();

public:
	ChannelSubscriberROS();

	void set_ipc_id(const String &p_value);
	String get_ipc_id() const { return ipc_id; }
	void set_shm_dir(const String &p_value);
	String get_shm_dir() const { return shm_dir; }
	void set_rescan_interval_s(double p_value);
	double get_rescan_interval_s() const { return rescan_interval_s; }

	// Reads the segment; true when a new sample arrived since the previous poll().
	bool poll();
	bool is_connected() const { return reader.connected(); }
	bool has_sample() const { return reader.sample_count > 0; }
	PackedFloat64Array get_values() const { return cached_values; }
	PackedStringArray get_value_names() const { return cached_names; }
	String get_schema() const { return String::utf8(reader.schema.c_str()); }
	int64_t get_stamp_ns() const { return static_cast<int64_t>(reader.stamp_ns); }
	int64_t get_sample_count() const { return static_cast<int64_t>(reader.sample_count); }
	// Wall-clock seconds since the writer last wrote (INF when nothing was received).
	double get_age_s() const;
	// Current simulation time from GodotClockSource (-1 without one), to age samples by
	// their stamps in sim time: (get_sim_time_ns() - get_stamp_ns()) * 1e-9.
	int64_t get_sim_time_ns() const;

	void _exit_tree() override;
};

} // namespace godot
