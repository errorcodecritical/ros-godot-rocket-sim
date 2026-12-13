#pragma once
// "channel" stream (ipc::ChannelConfig in sensor_ipc.h): a named float64 vector.
// Plain C++ (no Godot types) so it can be unit-tested outside the engine; the Godot
// nodes in src/channel/ wrap these two classes.

#include "common/sensor_ipc.h"

#include <dirent.h>

#include <algorithm>
#include <string>
#include <vector>

namespace godot {
namespace ipc {

constexpr size_t CHANNEL_CONFIG_OFFSET = sizeof(DataHeader);
constexpr size_t CHANNEL_RING_OFFSET = CHANNEL_CONFIG_OFFSET + sizeof(ChannelConfig);
constexpr uint32_t CHANNEL_DEFAULT_RING = 64;

// One ring record: sample_index, stamp_ns, then the values.
inline size_t channel_record_size(size_t p_values) {
	return 2 * sizeof(uint64_t) + p_values * sizeof(double);
}

inline size_t channel_names_offset(size_t p_values, size_t p_ring) {
	return CHANNEL_RING_OFFSET + p_ring * channel_record_size(p_values);
}

inline size_t channel_segment_size(size_t p_values, size_t p_ring, size_t p_names_bytes) {
	return channel_names_offset(p_values, p_ring) + p_names_bytes;
}

// True if the mapping is a channel segment whose ring fits in it.
inline bool validate_channel_segment(const void *p_mapping, size_t p_size) {
	if (p_size < CHANNEL_RING_OFFSET) {
		return false;
	}
	const auto *header = static_cast<const DataHeader *>(p_mapping);
	const auto *config = reinterpret_cast<const ChannelConfig *>(
			static_cast<const uint8_t *>(p_mapping) + CHANNEL_CONFIG_OFFSET);
	return std::memcmp(header->magic, "GDIPCDAT", 8) == 0 && header->abi_version == ABI_VERSION &&
			header->header_size == sizeof(DataHeader) && header->data_type == DATA_CHANNEL &&
			header->format == CHANNEL_FORMAT && config->ring_capacity >= 1 &&
			channel_segment_size(header->max_points, config->ring_capacity, 0) <= p_size;
}

// Godot -> ROS: owns a registered segment /godot_ipc_<this session>_<ipc_id>.
class ChannelWriter {
	Registry registry;
	bool registered = false;
	std::string ipc_id;
	std::string shm_name;
	int shm_fd = -1;
	void *shm_ptr = nullptr;
	size_t shm_size = 0;
	DataHeader *header = nullptr;
	ChannelConfig *config = nullptr;
	uint8_t *ring = nullptr;
	IpcDescriptor descriptor {};

public:
	ChannelWriter() = default;
	ChannelWriter(const ChannelWriter &) = delete;
	ChannelWriter &operator=(const ChannelWriter &) = delete;
	~ChannelWriter() { close(); }

	bool is_open() const { return header != nullptr; }
	size_t value_count() const { return config ? config->value_count : 0; }

	bool open(const std::string &p_ipc_id, const std::string &p_schema,
			const std::vector<std::string> &p_names, const std::string &p_topic,
			const std::string &p_frame_id, std::string &r_error,
			uint32_t p_ring_capacity = CHANNEL_DEFAULT_RING) {
		close();
		if (!is_valid_ipc_id(p_ipc_id)) {
			r_error = "invalid ipc_id";
			return false;
		}
		if (p_names.empty()) {
			r_error = "no value names";
			return false;
		}
		if (p_schema.size() >= CHANNEL_SCHEMA_SIZE) {
			r_error = "schema longer than 31 bytes";
			return false;
		}
		std::string names_block;
		for (size_t i = 0; i < p_names.size(); ++i) {
			names_block += (i ? "\n" : "") + p_names[i];
		}
		ipc_id = p_ipc_id;
		shm_name = ipc_data_name(p_ipc_id);
		const uint32_t ring_capacity = std::max<uint32_t>(p_ring_capacity, 1);
		shm_size = channel_segment_size(p_names.size(), ring_capacity, names_block.size());
		shm_fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
		if (shm_fd == -1) {
			r_error = "could not create the shared memory; ipc_id may already be in use";
			shm_name.clear();
			return false;
		}
		if (ftruncate(shm_fd, static_cast<off_t>(shm_size)) == -1) {
			r_error = "could not size the shared memory";
			close();
			return false;
		}
		shm_ptr = mmap(nullptr, shm_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
		if (shm_ptr == MAP_FAILED) {
			shm_ptr = nullptr;
			r_error = "could not map the shared memory";
			close();
			return false;
		}
		std::memset(shm_ptr, 0, shm_size);
		auto *base = static_cast<uint8_t *>(shm_ptr);
		header = reinterpret_cast<DataHeader *>(base);
		config = reinterpret_cast<ChannelConfig *>(base + CHANNEL_CONFIG_OFFSET);
		ring = base + CHANNEL_RING_OFFSET;
		const uint32_t payload = static_cast<uint32_t>(shm_size - CHANNEL_CONFIG_OFFSET);
		initialize_data_header(header, DATA_CHANNEL, payload, static_cast<uint32_t>(p_names.size()));
		header->format = CHANNEL_FORMAT;
		header->payload_bytes = payload;
		std::strncpy(config->schema, p_schema.c_str(), CHANNEL_SCHEMA_SIZE - 1);
		config->value_count = static_cast<uint32_t>(p_names.size());
		config->names_bytes = static_cast<uint32_t>(names_block.size());
		config->ring_capacity = ring_capacity;
		std::memcpy(base + channel_names_offset(p_names.size(), ring_capacity),
				names_block.data(), names_block.size());

		descriptor = IpcDescriptor {};
		std::strncpy(descriptor.ipc_id, p_ipc_id.c_str(), IPC_ID_SIZE - 1);
		std::strncpy(descriptor.stream_type, "channel", STREAM_TYPE_SIZE - 1);
		std::strncpy(descriptor.shm_name, shm_name.c_str(), SHM_NAME_SIZE - 1);
		std::strncpy(descriptor.topic_name, p_topic.c_str(), TOPIC_SIZE - 1);
		std::strncpy(descriptor.frame_id, p_frame_id.c_str(), FRAME_ID_SIZE - 1);
		descriptor.state = IPC_ACTIVE;
		if (!registry.register_ipc(descriptor)) {
			r_error = "could not register; ipc_id must be unique";
			close();
			return false;
		}
		registered = true;
		return true;
	}

	// Updates topic / frame_id in the registry without recreating the segment.
	bool update_descriptor(const std::string &p_topic, const std::string &p_frame_id) {
		if (!registered) {
			return false;
		}
		std::memset(descriptor.topic_name, 0, TOPIC_SIZE);
		std::memset(descriptor.frame_id, 0, FRAME_ID_SIZE);
		std::strncpy(descriptor.topic_name, p_topic.c_str(), TOPIC_SIZE - 1);
		std::strncpy(descriptor.frame_id, p_frame_id.c_str(), FRAME_ID_SIZE - 1);
		return registry.update_ipc(descriptor);
	}

	bool write(const double *p_values, size_t p_count, uint64_t p_stamp_ns, bool p_local_time) {
		if (!header || p_count != config->value_count) {
			return false;
		}
		const uint64_t index = config->sample_count + 1;
		uint8_t *record = ring + ((index - 1) % config->ring_capacity) * channel_record_size(p_count);
		const uint64_t writing = begin_frame_write(header);
		std::memcpy(record, &index, sizeof(index));
		std::memcpy(record + sizeof(uint64_t), &p_stamp_ns, sizeof(p_stamp_ns));
		std::memcpy(record + 2 * sizeof(uint64_t), p_values, p_count * sizeof(double));
		config->write_monotonic_ns = monotonic_time_ns();
		config->sample_count = index;
		header->timestamp_ns = p_stamp_ns;
		header->point_count = static_cast<uint32_t>(std::min<uint64_t>(index, config->ring_capacity));
		header->flags = p_local_time ? CHANNEL_FLAG_LOCAL_TIME : 0u;
		finish_frame_write(header, writing);
		return true;
	}

	void close() {
		if (registered) {
			registry.unregister_ipc(ipc_id);
			registered = false;
		}
		if (shm_ptr) {
			munmap(shm_ptr, shm_size);
			shm_ptr = nullptr;
		}
		header = nullptr;
		config = nullptr;
		ring = nullptr;
		if (shm_fd != -1) {
			::close(shm_fd);
			shm_fd = -1;
			shm_unlink(shm_name.c_str());
		}
		shm_name.clear();
	}
};

// ROS -> Godot: follows the freshest /godot_ipc_<pid>_<start>_<ipc_id> segment in
// shm_dir (written by another process, not registered). A removed segment, or one
// silent for longer than the rescan interval, triggers a rescan.
class ChannelReader {
	std::string ipc_id;
	std::string shm_dir = "/dev/shm";
	uint64_t rescan_ns = 500000000ull;
	int fd = -1;
	void *mapping = nullptr;
	size_t mapping_size = 0;
	uint64_t last_sequence = 0;
	uint64_t last_scan_ns = 0;
	bool names_valid = false;
	std::string connected_name;

	static bool is_digits(const std::string &p_value) {
		return !p_value.empty() && p_value.find_first_not_of("0123456789") == std::string::npos;
	}

public:
	// Latest sample.
	std::vector<double> values;
	std::vector<std::string> names;
	std::string schema;
	uint64_t stamp_ns = 0;
	uint64_t sample_count = 0;
	uint64_t write_monotonic_ns = 0;
	bool local_time = false;

	ChannelReader() = default;
	ChannelReader(const ChannelReader &) = delete;
	ChannelReader &operator=(const ChannelReader &) = delete;
	~ChannelReader() { disconnect(); }

	void configure(const std::string &p_ipc_id, const std::string &p_shm_dir, double p_rescan_s) {
		if (p_ipc_id != ipc_id || p_shm_dir != shm_dir) {
			disconnect();
			last_scan_ns = 0;
		}
		ipc_id = p_ipc_id;
		shm_dir = p_shm_dir;
		rescan_ns = static_cast<uint64_t>(std::max(p_rescan_s, 0.01) * 1e9);
	}

	bool connected() const { return mapping != nullptr; }
	const std::string &segment_name() const { return connected_name; }

	void disconnect() {
		if (mapping) {
			munmap(mapping, mapping_size);
			mapping = nullptr;
		}
		mapping_size = 0;
		if (fd != -1) {
			::close(fd);
			fd = -1;
		}
		names_valid = false;
		connected_name.clear();
	}

	bool connect() {
		last_scan_ns = monotonic_time_ns();
		if (!is_valid_ipc_id(ipc_id)) {
			return false;
		}
		const std::string prefix = "godot_ipc_";
		const std::string suffix = "_" + ipc_id;
		DIR *dir = opendir(shm_dir.c_str());
		if (!dir) {
			return false;
		}
		std::string best;
		uint64_t best_write = 0;
		while (const dirent *entry = readdir(dir)) {
			const std::string name = entry->d_name;
			if (name.size() <= prefix.size() + suffix.size() ||
					name.compare(0, prefix.size(), prefix) != 0 ||
					name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
				continue;
			}
			// The middle must be exactly <pid>_<start time>: ids of other segments that
			// merely end in "_<ipc_id>" do not match.
			const std::string session = name.substr(prefix.size(), name.size() - prefix.size() - suffix.size());
			const size_t sep = session.find('_');
			if (sep == std::string::npos || !is_digits(session.substr(0, sep)) ||
					!is_digits(session.substr(sep + 1))) {
				continue;
			}
			const int probe_fd = shm_open(("/" + name).c_str(), O_RDONLY, 0);
			if (probe_fd == -1) {
				continue;
			}
			struct stat status {};
			if (fstat(probe_fd, &status) != -1 && status.st_size >= static_cast<off_t>(CHANNEL_RING_OFFSET)) {
				const size_t size = static_cast<size_t>(status.st_size);
				void *probe = mmap(nullptr, size, PROT_READ, MAP_SHARED, probe_fd, 0);
				if (probe != MAP_FAILED) {
					const auto *cfg = reinterpret_cast<const ChannelConfig *>(
							static_cast<const uint8_t *>(probe) + CHANNEL_CONFIG_OFFSET);
					const uint64_t written = __atomic_load_n(&cfg->write_monotonic_ns, __ATOMIC_ACQUIRE);
					if (validate_channel_segment(probe, size) && (best.empty() || written > best_write)) {
						best_write = written;
						best = name;
					}
					munmap(probe, size);
				}
			}
			::close(probe_fd);
		}
		closedir(dir);
		if (best.empty()) {
			return false;
		}
		fd = shm_open(("/" + best).c_str(), O_RDONLY, 0);
		struct stat status {};
		if (fd == -1 || fstat(fd, &status) == -1) {
			disconnect();
			return false;
		}
		mapping_size = static_cast<size_t>(status.st_size);
		mapping = mmap(nullptr, mapping_size, PROT_READ, MAP_SHARED, fd, 0);
		if (mapping == MAP_FAILED) {
			mapping = nullptr;
			disconnect();
			return false;
		}
		if (!validate_channel_segment(mapping, mapping_size)) {
			disconnect();
			return false;
		}
		connected_name = best;
		last_sequence = 0;
		return true;
	}

	// Returns true when a new sample was read.
	bool poll() {
		const uint64_t now = monotonic_time_ns();
		if (mapping) {
			struct stat status {};
			const bool removed = fstat(fd, &status) == -1 || status.st_nlink == 0;
			// A silent writer may have been replaced by a newer one (bridge restart).
			const bool stale = now > write_monotonic_ns + rescan_ns && now > last_scan_ns + rescan_ns;
			if (removed || stale) {
				disconnect();
			}
		}
		if (!mapping && (last_scan_ns == 0 || now > last_scan_ns + rescan_ns)) {
			connect();
		}
		if (!mapping) {
			return false;
		}
		bool fresh = false;
		if (!read_snapshot(fresh)) {
			disconnect();
			return false;
		}
		return fresh;
	}

	// Wall-clock seconds since the writer last wrote; negative when nothing was read.
	double age_s() const {
		if (write_monotonic_ns == 0) {
			return -1.0;
		}
		const uint64_t now = monotonic_time_ns();
		return now > write_monotonic_ns ? static_cast<double>(now - write_monotonic_ns) * 1e-9 : 0.0;
	}

private:
	// Reads the newest sample (commands only need the latest one).
	bool read_snapshot(bool &r_fresh) {
		r_fresh = false;
		const auto *base = static_cast<const uint8_t *>(mapping);
		const auto *header = reinterpret_cast<const DataHeader *>(base);
		const auto *cfg = reinterpret_cast<const ChannelConfig *>(base + CHANNEL_CONFIG_OFFSET);
		const size_t max_values = header->max_points;
		std::vector<double> buffer(max_values);
		for (int attempt = 0; attempt < 8; ++attempt) {
			const uint64_t before = __atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE);
			if (before == 0) {
				return true;                    // created, nothing written yet
			}
			if (before & 1) {
				continue;                       // write in progress
			}
			if (before == last_sequence) {
				return true;
			}
			ChannelConfig snapshot {};
			std::memcpy(&snapshot, cfg, sizeof(snapshot));
			const uint32_t flags = header->flags;
			const size_t count = snapshot.value_count;
			const size_t ring_capacity = snapshot.ring_capacity;
			const size_t names_bytes = snapshot.names_bytes;
			if (count != max_values || ring_capacity == 0 || snapshot.sample_count == 0 ||
					channel_segment_size(count, ring_capacity, names_bytes) > mapping_size) {
				return snapshot.sample_count == 0 && count == max_values;
			}
			const uint8_t *record = base + CHANNEL_RING_OFFSET +
					((snapshot.sample_count - 1) % ring_capacity) * channel_record_size(count);
			uint64_t index = 0;
			uint64_t stamp = 0;
			std::memcpy(&index, record, sizeof(index));
			std::memcpy(&stamp, record + sizeof(uint64_t), sizeof(stamp));
			std::memcpy(buffer.data(), record + 2 * sizeof(uint64_t), count * sizeof(double));
			std::string names_block;
			const bool need_names = !names_valid || names.size() != count;
			if (need_names) {
				names_block.assign(reinterpret_cast<const char *>(base + channel_names_offset(count, ring_capacity)),
						names_bytes);
			}
			__atomic_thread_fence(__ATOMIC_ACQUIRE);
			if (__atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE) != before) {
				continue;
			}
			if (index != snapshot.sample_count) {
				return false;                   // inconsistent ring
			}
			last_sequence = before;
			stamp_ns = stamp;
			local_time = (flags & CHANNEL_FLAG_LOCAL_TIME) != 0;
			write_monotonic_ns = snapshot.write_monotonic_ns;
			sample_count = snapshot.sample_count;
			snapshot.schema[CHANNEL_SCHEMA_SIZE - 1] = '\0';
			schema = snapshot.schema;
			values.assign(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(count));
			if (need_names) {
				names.clear();
				size_t start = 0;
				while (count && start <= names_block.size()) {
					const size_t end = names_block.find('\n', start);
					names.push_back(names_block.substr(start, end == std::string::npos ? std::string::npos : end - start));
					if (end == std::string::npos) {
						break;
					}
					start = end + 1;
				}
				names_valid = names.size() == count;
			}
			r_fresh = true;
			return true;
		}
		return true;                            // writer busy; try again next poll
	}
};

} // namespace ipc
} // namespace godot
