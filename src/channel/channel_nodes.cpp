#include "channel_nodes.h"

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <limits>
#include <string>
#include <vector>

using namespace godot;

namespace {

bool valid_ipc_id(const String &p_value) {
	return ipc::is_valid_ipc_id(p_value.utf8().get_data());
}

std::string utf8(const String &p_value) {
	return std::string(p_value.utf8().get_data());
}

} // namespace

// ------------------------------------------------------------------------------------
// ChannelPublisherROS
// ------------------------------------------------------------------------------------

void ChannelPublisherROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &ChannelPublisherROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &ChannelPublisherROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_topic_name", "value"), &ChannelPublisherROS::set_topic_name);
	ClassDB::bind_method(D_METHOD("get_topic_name"), &ChannelPublisherROS::get_topic_name);
	ClassDB::bind_method(D_METHOD("set_frame_id", "value"), &ChannelPublisherROS::set_frame_id);
	ClassDB::bind_method(D_METHOD("get_frame_id"), &ChannelPublisherROS::get_frame_id);
	ClassDB::bind_method(D_METHOD("set_schema", "value"), &ChannelPublisherROS::set_schema);
	ClassDB::bind_method(D_METHOD("get_schema"), &ChannelPublisherROS::get_schema);
	ClassDB::bind_method(D_METHOD("set_value_names", "value"), &ChannelPublisherROS::set_value_names);
	ClassDB::bind_method(D_METHOD("get_value_names"), &ChannelPublisherROS::get_value_names);
	ClassDB::bind_method(D_METHOD("publish", "values"), &ChannelPublisherROS::publish);
	ClassDB::bind_method(D_METHOD("is_open"), &ChannelPublisherROS::is_open);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"), "set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "topic_name"), "set_topic_name", "get_topic_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "frame_id"), "set_frame_id", "get_frame_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "schema"), "set_schema", "get_schema");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "value_names"), "set_value_names", "get_value_names");
}

void ChannelPublisherROS::reset() {
	writer.close();
	failed = false;
}

void ChannelPublisherROS::set_ipc_id(const String &p_value) {
	if (!valid_ipc_id(p_value)) {
		UtilityFunctions::printerr("ChannelPublisherROS: ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	if (p_value != ipc_id) {
		ipc_id = p_value;
		reset();
	}
}

void ChannelPublisherROS::set_topic_name(const String &p_value) {
	topic_name = p_value;
	writer.update_descriptor(utf8(topic_name), utf8(frame_id));
}

void ChannelPublisherROS::set_frame_id(const String &p_value) {
	frame_id = p_value;
	writer.update_descriptor(utf8(topic_name), utf8(frame_id));
}

void ChannelPublisherROS::set_schema(const String &p_value) {
	if (p_value != schema) {
		schema = p_value;
		reset();
	}
}

void ChannelPublisherROS::set_value_names(const PackedStringArray &p_value) {
	if (p_value != value_names) {
		value_names = p_value;
		reset();
	}
}

bool ChannelPublisherROS::ensure_open() {
	if (writer.is_open()) {
		return true;
	}
	if (failed) {
		return false;
	}
	std::vector<std::string> names;
	names.reserve(static_cast<size_t>(value_names.size()));
	for (int64_t i = 0; i < value_names.size(); ++i) {
		names.push_back(utf8(value_names[i]));
	}
	std::string error;
	if (!writer.open(utf8(ipc_id), utf8(schema), names, utf8(topic_name), utf8(frame_id), error)) {
		failed = true;   // do not retry (and print) every tick; changing a property resets this
		UtilityFunctions::printerr("ChannelPublisherROS '", ipc_id, "': ", String::utf8(error.c_str()));
		return false;
	}
	return true;
}

bool ChannelPublisherROS::publish(const PackedFloat64Array &p_values) {
	if (Engine::get_singleton()->is_editor_hint() || !ensure_open()) {
		return false;
	}
	if (static_cast<size_t>(p_values.size()) != writer.value_count()) {
		UtilityFunctions::push_error("ChannelPublisherROS '", ipc_id, "': got ", p_values.size(),
				" values, expected ", static_cast<int64_t>(writer.value_count()));
		return false;
	}
	uint64_t time_ns = 0;
	const bool sim_time = sim_clock.read(time_ns);
	if (!sim_time) {
		time_ns = ipc::monotonic_time_ns();
	}
	return writer.write(p_values.ptr(), static_cast<size_t>(p_values.size()), time_ns, !sim_time);
}

void ChannelPublisherROS::_exit_tree() {
	writer.close();
}

// ------------------------------------------------------------------------------------
// ChannelSubscriberROS
// ------------------------------------------------------------------------------------

void ChannelSubscriberROS::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_ipc_id", "value"), &ChannelSubscriberROS::set_ipc_id);
	ClassDB::bind_method(D_METHOD("get_ipc_id"), &ChannelSubscriberROS::get_ipc_id);
	ClassDB::bind_method(D_METHOD("set_shm_dir", "value"), &ChannelSubscriberROS::set_shm_dir);
	ClassDB::bind_method(D_METHOD("get_shm_dir"), &ChannelSubscriberROS::get_shm_dir);
	ClassDB::bind_method(D_METHOD("set_rescan_interval_s", "value"), &ChannelSubscriberROS::set_rescan_interval_s);
	ClassDB::bind_method(D_METHOD("get_rescan_interval_s"), &ChannelSubscriberROS::get_rescan_interval_s);
	ClassDB::bind_method(D_METHOD("poll"), &ChannelSubscriberROS::poll);
	ClassDB::bind_method(D_METHOD("is_connected"), &ChannelSubscriberROS::is_connected);
	ClassDB::bind_method(D_METHOD("has_sample"), &ChannelSubscriberROS::has_sample);
	ClassDB::bind_method(D_METHOD("get_values"), &ChannelSubscriberROS::get_values);
	ClassDB::bind_method(D_METHOD("get_value_names"), &ChannelSubscriberROS::get_value_names);
	ClassDB::bind_method(D_METHOD("get_schema"), &ChannelSubscriberROS::get_schema);
	ClassDB::bind_method(D_METHOD("get_stamp_ns"), &ChannelSubscriberROS::get_stamp_ns);
	ClassDB::bind_method(D_METHOD("get_sample_count"), &ChannelSubscriberROS::get_sample_count);
	ClassDB::bind_method(D_METHOD("get_age_s"), &ChannelSubscriberROS::get_age_s);
	ClassDB::bind_method(D_METHOD("get_sim_time_ns"), &ChannelSubscriberROS::get_sim_time_ns);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "ipc_id"), "set_ipc_id", "get_ipc_id");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "shm_dir"), "set_shm_dir", "get_shm_dir");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rescan_interval_s", PROPERTY_HINT_RANGE, "0.05,10,0.05,suffix:s"),
			"set_rescan_interval_s", "get_rescan_interval_s");
}

ChannelSubscriberROS::ChannelSubscriberROS() {
	reconfigure();
}

void ChannelSubscriberROS::reconfigure() {
	reader.configure(utf8(ipc_id), utf8(shm_dir), rescan_interval_s);
}

void ChannelSubscriberROS::set_ipc_id(const String &p_value) {
	if (!valid_ipc_id(p_value)) {
		UtilityFunctions::printerr("ChannelSubscriberROS: ipc_id must use 1-63 ASCII letters, digits, '_' or '-'");
		return;
	}
	ipc_id = p_value;
	reconfigure();
}

void ChannelSubscriberROS::set_shm_dir(const String &p_value) {
	shm_dir = p_value;
	reconfigure();
}

void ChannelSubscriberROS::set_rescan_interval_s(double p_value) {
	rescan_interval_s = p_value;
	reconfigure();
}

bool ChannelSubscriberROS::poll() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return false;
	}
	const bool fresh = reader.poll();
	if (fresh) {
		cached_values.resize(static_cast<int64_t>(reader.values.size()));
		for (size_t i = 0; i < reader.values.size(); ++i) {
			cached_values.set(static_cast<int64_t>(i), reader.values[i]);
		}
	}
	if (fresh && reader.names.size() != cached_names_count) {
		cached_names_count = reader.names.size();
		cached_names.clear();
		for (const std::string &name : reader.names) {
			cached_names.append(String::utf8(name.c_str()));
		}
	}
	return fresh;
}

double ChannelSubscriberROS::get_age_s() const {
	const double age = reader.age_s();
	return age < 0.0 ? std::numeric_limits<double>::infinity() : age;
}

int64_t ChannelSubscriberROS::get_sim_time_ns() const {
	uint64_t now = 0;
	return sim_clock.read(now) ? static_cast<int64_t>(now) : -1;
}

void ChannelSubscriberROS::_exit_tree() {
	reader.disconnect();
}
