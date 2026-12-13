#pragma once

#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <fcntl.h>
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

namespace godot {
namespace ipc {

constexpr uint32_t ABI_VERSION = 2;
constexpr size_t MAX_IPC_ENTRIES = 128;
constexpr size_t IPC_ID_SIZE = 64;
constexpr size_t STREAM_TYPE_SIZE = 16;
constexpr size_t SHM_NAME_SIZE = 128;
constexpr size_t TOPIC_SIZE = 128;
constexpr size_t FRAME_ID_SIZE = 64;
constexpr uint32_t IPC_ACTIVE = 1;
constexpr uint32_t DATA_CAMERA = 1;
constexpr uint32_t DATA_LIDAR = 2;
constexpr uint32_t DATA_IMU = 3;
constexpr uint32_t DATA_CLOCK = 4;
constexpr uint32_t DATA_CHANNEL = 5;
constexpr uint32_t FLAG_INVALID = 1;

struct IpcDescriptor {
	char ipc_id[IPC_ID_SIZE];
	char stream_type[STREAM_TYPE_SIZE];
	char shm_name[SHM_NAME_SIZE];
	char topic_name[TOPIC_SIZE];
	char frame_id[FRAME_ID_SIZE];
	uint32_t state;
	uint32_t active_users;
};

struct RegistryHeader {
	char magic[8];
	uint32_t abi_version;
	uint32_t header_size;
	uint64_t process_id;
	char session_id[48];
	uint64_t generation;
	uint32_t entry_count;
	uint32_t reserved;
	IpcDescriptor entries[MAX_IPC_ENTRIES];
};

struct DataHeader {
	char magic[8];
	uint32_t abi_version;
	uint32_t header_size;
	uint64_t sequence;
	uint64_t timestamp_ns;
	uint32_t payload_bytes;
	uint32_t capacity_bytes;
	uint32_t flags;
	uint32_t data_type;
	uint32_t width;
	uint32_t height;
	uint32_t format;
	uint32_t point_count;
	uint32_t max_points;
	uint32_t reserved;
};

static_assert(sizeof(DataHeader) == 72);
static_assert(sizeof(RegistryHeader) == 88 + MAX_IPC_ENTRIES * sizeof(IpcDescriptor));

// IMU payload, format IMU_FORMAT (3): one ImuConfig block followed by a ring of
// `max_points` ImuRecords, so that a reader polling slower than the physics loop (or
// between bursts of physics ticks) still receives every sample. Record i lives in
// ring slot (sample_index - 1) % max_points. DataHeader.timestamp_ns holds the
// simulation time of the newest record and point_count the number of filled slots.
// Vectors and orientations use the frames.h convention (same axes as the URDF/TF).
// History: format 1 = single sample (pre 2026-12-08), 2 = ring without config block
// and IMU-specific axes. Readers reject other formats.
constexpr uint32_t IMU_FORMAT = 3;
constexpr uint32_t IMU_RECORD_FLAG_INVALID = 1;      // warm-up sample, do not publish
constexpr uint32_t IMU_RECORD_FLAG_LOCAL_TIME = 2;   // no GodotClockSource: time is node-local

struct ImuConfig {
	// 1-sigma uncertainty per axis reported as the ROS message covariances
	// (variance = std^2 on the diagonal). Includes any injected noise.
	float orientation_std_rad;
	float angular_velocity_std;     // rad/s
	float linear_acceleration_std;  // m/s^2
	uint32_t noise_injected;        // 1 when the node adds Gaussian noise to the samples
	uint8_t reserved[48];
};

struct ImuRecord {
	uint64_t sample_index;          // 1-based, strictly increasing
	uint64_t sim_time_ns;           // simulation time of the physics tick the sample describes
	float orientation_xyzw[4];      // ROS axes
	float angular_velocity[3];      // rad/s, ROS sensor axes
	float linear_acceleration[3];   // specific force, m/s^2, ROS sensor axes
	uint32_t flags;
	uint32_t reserved;
};

// Camera payload, format CAMERA_FORMAT (3): one CameraConfig block followed by the
// image as tightly packed RGB8 rows (width * height * 3 bytes, row 0 = top).
// DataHeader.timestamp_ns is the simulation time of the physics state the frame was
// rendered from (CAMERA_FLAG_LOCAL_TIME in flags: no GodotClockSource, engine ticks).
// History: formats 1/2 = bare RGB8/RGBA8 with a CLOCK_MONOTONIC timestamp.
constexpr uint32_t CAMERA_FORMAT = 3;
constexpr uint32_t CAMERA_FLAG_LOCAL_TIME = 2;
constexpr uint32_t CAMERA_PROJECTION_PERSPECTIVE = 0;  // Camera3D::PROJECTION_* values
constexpr uint32_t CAMERA_KEEP_WIDTH = 0;              // Camera3D::KEEP_* values: which
constexpr uint32_t CAMERA_KEEP_HEIGHT = 1;             // image dimension fov_deg spans

struct CameraConfig {
	float fov_deg;          // Camera3D.fov, across the keep_aspect dimension
	uint32_t keep_aspect;   // CAMERA_KEEP_WIDTH / CAMERA_KEEP_HEIGHT
	uint32_t projection;    // 0 perspective, 1 orthogonal, 2 frustum
	float ortho_size;       // Camera3D.size (orthogonal/frustum only)
	float near_m;
	float far_m;
	uint8_t reserved[40];
};

// Channel payload, format CHANNEL_FORMAT (2): a named vector of float64 values, for
// data that has no dedicated stream type (joint states, actuator commands and state,
// GDScript-computed sensors). Layout after the DataHeader:
//   ChannelConfig (128 B)
//   ring_capacity x record { uint64 sample_index (1-based); uint64 stamp_ns; double values[value_count] }
//   names block (names_bytes): one UTF-8 name per value, '\n'-separated, written once
// Sample i lives in slot (i - 1) % ring_capacity, so a reader polling slower than the
// writer's bursts (Godot runs several physics ticks back to back per frame) still gets
// every sample, as long as it falls less than ring_capacity behind. `schema` says how a
// bridge maps the values to a ROS message. stamp_ns = simulation time of the values
// (CHANNEL_FLAG_LOCAL_TIME in DataHeader.flags: no GodotClockSource) or, for a
// ROS-written channel, the message stamp. DataHeader: timestamp_ns = newest stamp,
// max_points = value_count, point_count = filled slots. config.write_monotonic_ns
// (CLOCK_MONOTONIC at the newest write) lets readers measure staleness and pick the
// freshest of several writers.
//   Godot -> ROS: segment owned by Godot, registered with stream_type "channel".
//   ROS -> Godot: segment owned by the bridge (/godot_ipc_<bridge session>_<ipc_id>),
//                 not registered; Godot scans shm_dir for it (like the tf_ros block)
//                 and uses the newest sample only.
// History: format 1 (2026-12-09) = single sample without the ring; no longer read.
constexpr uint32_t CHANNEL_FORMAT = 2;
constexpr uint32_t CHANNEL_FLAG_LOCAL_TIME = 2;
constexpr size_t CHANNEL_SCHEMA_SIZE = 32;

struct ChannelConfig {
	char schema[CHANNEL_SCHEMA_SIZE];
	uint32_t value_count;
	uint32_t names_bytes;
	uint64_t write_monotonic_ns;
	uint64_t sample_count;          // index of the newest sample (0 = none yet)
	uint32_t ring_capacity;         // records in the ring (>= 1)
	uint8_t reserved[68];
};

static_assert(sizeof(ImuConfig) == 64);
static_assert(sizeof(CameraConfig) == 64);
static_assert(sizeof(ChannelConfig) == 128);
static_assert(sizeof(ImuRecord) == 64);
static_assert(offsetof(ImuRecord, orientation_xyzw) == 16);
static_assert(offsetof(ImuRecord, flags) == 56);

inline std::string process_session_id() {
	static const std::string session_id = []() {
		std::ifstream stat_file("/proc/self/stat");
		std::string stat_line;
		std::getline(stat_file, stat_line);
		const size_t command_end = stat_line.rfind(')');
		if (command_end == std::string::npos) {
			return std::to_string(static_cast<uint64_t>(getpid())) + "_unknown";
		}

		std::istringstream fields(stat_line.substr(command_end + 2));
		std::string field;
		uint64_t start_ticks = 0;
		for (int index = 0; index <= 19; ++index) {
			if (!(fields >> field)) {
				return std::to_string(static_cast<uint64_t>(getpid())) + "_unknown";
			}
			if (index == 19) {
				char *end = nullptr;
				start_ticks = std::strtoull(field.c_str(), &end, 10);
				if (end == field.c_str() || *end != '\0') {
					return std::to_string(static_cast<uint64_t>(getpid())) + "_unknown";
				}
			}
		}
		return std::to_string(static_cast<uint64_t>(getpid())) + "_" +
				std::to_string(start_ticks);
	}();
	return session_id;
}

inline bool is_valid_ipc_id(const std::string &p_ipc_id) {
	if (p_ipc_id.empty() || p_ipc_id.size() >= IPC_ID_SIZE) {
		return false;
	}
	for (const unsigned char character : p_ipc_id) {
		if (!((character >= 'a' && character <= 'z') ||
					(character >= 'A' && character <= 'Z') ||
					(character >= '0' && character <= '9') ||
					character == '_' || character == '-')) {
			return false;
		}
	}
	return true;
}

inline std::string registry_name() {
	return "/godot_ipc_registry_" + process_session_id();
}

inline std::string ipc_data_name(const std::string &p_ipc_id) {
	return "/godot_ipc_" + process_session_id() + "_" + p_ipc_id;
}

class Registry {
	int fd = -1;
	RegistryHeader *header = nullptr;

	bool lock() const {
		return fd != -1 && flock(fd, LOCK_EX) == 0;
	}

	void unlock() const {
		if (fd != -1) {
			flock(fd, LOCK_UN);
		}
	}

public:
	Registry() = default;
	Registry(const Registry &) = delete;
	Registry &operator=(const Registry &) = delete;

	~Registry() {
		if (header) {
			munmap(header, sizeof(RegistryHeader));
		}
		if (fd != -1) {
			close(fd);
		}
	}

	bool open() {
		if (header) {
			return true;
		}

		const std::string name = registry_name();
		fd = shm_open(name.c_str(), O_CREAT | O_RDWR, 0666);
		if (fd == -1) {
			return false;
		}
		if (!lock()) {
			close(fd);
			fd = -1;
			return false;
		}

		struct stat status {};
		if (fstat(fd, &status) == -1 ||
				(status.st_size != 0 &&
						status.st_size != static_cast<off_t>(sizeof(RegistryHeader)))) {
			unlock();
			close(fd);
			fd = -1;
			return false;
		}
		if (status.st_size == 0 &&
				ftruncate(fd, static_cast<off_t>(sizeof(RegistryHeader))) == -1) {
			unlock();
			close(fd);
			fd = -1;
			return false;
		}

		void *mapping = mmap(nullptr, sizeof(RegistryHeader), PROT_READ | PROT_WRITE,
				MAP_SHARED, fd, 0);
		if (mapping == MAP_FAILED) {
			unlock();
			close(fd);
			fd = -1;
			return false;
		}
		header = static_cast<RegistryHeader *>(mapping);

		if (std::memcmp(header->magic, "GDIPCREG", 8) != 0 ||
				header->abi_version != ABI_VERSION ||
				std::strncmp(header->session_id, process_session_id().c_str(),
						sizeof(header->session_id)) != 0) {
			std::memset(header, 0, sizeof(RegistryHeader));
			std::memcpy(header->magic, "GDIPCREG", 8);
			header->abi_version = ABI_VERSION;
			header->header_size = sizeof(RegistryHeader);
			header->process_id = static_cast<uint64_t>(getpid());
			std::snprintf(header->session_id, sizeof(header->session_id), "%s",
					process_session_id().c_str());
			header->generation = 1;
		}
		if (header->header_size != sizeof(RegistryHeader) ||
				header->entry_count > MAX_IPC_ENTRIES ||
				header->process_id != static_cast<uint64_t>(getpid())) {
			munmap(header, sizeof(RegistryHeader));
			header = nullptr;
			unlock();
			close(fd);
			fd = -1;
			return false;
		}

		unlock();
		return true;
	}

	bool register_ipc(const IpcDescriptor &p_entry) {
		if (!open() || !lock()) {
			return false;
		}
		for (uint32_t i = 0; i < header->entry_count; ++i) {
			IpcDescriptor &entry = header->entries[i];
			if (std::strncmp(entry.ipc_id, p_entry.ipc_id, IPC_ID_SIZE) == 0) {
				if (entry.state != IPC_ACTIVE ||
						std::strncmp(entry.stream_type, p_entry.stream_type,
								STREAM_TYPE_SIZE) != 0 ||
						std::strncmp(entry.shm_name, p_entry.shm_name,
								SHM_NAME_SIZE) != 0 ||
						entry.active_users == std::numeric_limits<uint32_t>::max()) {
					unlock();
					return false;
				}
				entry.active_users++;
				header->generation++;
				unlock();
				return true;
			}
		}
		if (header->entry_count >= MAX_IPC_ENTRIES) {
			unlock();
			return false;
		}
		header->entries[header->entry_count] = p_entry;
		header->entries[header->entry_count].active_users = 1;
		header->entry_count++;
		header->generation++;
		unlock();
		return true;
	}

	bool update_ipc(const IpcDescriptor &p_entry) {
		if (!open() || !lock()) {
			return false;
		}
		for (uint32_t i = 0; i < header->entry_count; ++i) {
			if (header->entries[i].state == IPC_ACTIVE &&
					std::strncmp(header->entries[i].ipc_id, p_entry.ipc_id,
							IPC_ID_SIZE) == 0) {
				const uint32_t active_users = header->entries[i].active_users;
				header->entries[i] = p_entry;
				header->entries[i].active_users = active_users;
				header->generation++;
				unlock();
				return true;
			}
		}
		unlock();
		return false;
	}

	void unregister_ipc(const std::string &p_ipc_id) {
		if (!open() || !lock()) {
			return;
		}
		for (uint32_t i = 0; i < header->entry_count; ++i) {
			if (std::strncmp(header->entries[i].ipc_id, p_ipc_id.c_str(),
						IPC_ID_SIZE) == 0) {
				if (header->entries[i].active_users > 1) {
					header->entries[i].active_users--;
					header->generation++;
					break;
				}
				for (uint32_t j = i + 1; j < header->entry_count; ++j) {
					header->entries[j - 1] = header->entries[j];
				}
				header->entry_count--;
				std::memset(&header->entries[header->entry_count], 0,
						sizeof(IpcDescriptor));
				header->generation++;
				break;
			}
		}
		unlock();
	}
};

inline bool initialize_data_header(DataHeader *p_header, uint32_t p_data_type,
		uint32_t p_capacity_bytes, uint32_t p_max_points = 0) {
	if (!p_header) {
		return false;
	}
	std::memset(p_header, 0, sizeof(DataHeader));
	std::memcpy(p_header->magic, "GDIPCDAT", 8);
	p_header->abi_version = ABI_VERSION;
	p_header->header_size = sizeof(DataHeader);
	p_header->data_type = p_data_type;
	p_header->capacity_bytes = p_capacity_bytes;
	p_header->max_points = p_max_points;
	return true;
}

inline uint64_t begin_frame_write(DataHeader *p_header) {
	const uint64_t current = __atomic_load_n(&p_header->sequence, __ATOMIC_RELAXED);
	const uint64_t writing = (current & 1) ? current + 2 : current + 1;
	__atomic_store_n(&p_header->sequence, writing, __ATOMIC_SEQ_CST);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	return writing;
}

inline void finish_frame_write(DataHeader *p_header, uint64_t p_writing_sequence) {
	__atomic_thread_fence(__ATOMIC_RELEASE);
	__atomic_store_n(&p_header->sequence, p_writing_sequence + 1, __ATOMIC_RELEASE);
}

inline uint64_t monotonic_time_ns() {
	timespec now {};
	clock_gettime(CLOCK_MONOTONIC, &now);
	return static_cast<uint64_t>(now.tv_sec) * 1000000000ull + static_cast<uint64_t>(now.tv_nsec);
}

constexpr const char *SIM_CLOCK_IPC_ID = "ros_clock";

// Reads the simulation time published by GodotClockSource (tf module) in this
// process, so every sensor stamps samples on the same time base as /clock.
// GodotClockSource runs at physics priority -1, so within a physics tick it has
// already advanced to the current tick when sensors (priority 0) read it.
class SimClockReader {
	int fd = -1;
	const DataHeader *header = nullptr;
	uint32_t open_attempts = 0;

	void close_segment() {
		if (header) {
			munmap(const_cast<DataHeader *>(header), sizeof(DataHeader));
			header = nullptr;
		}
		if (fd != -1) {
			close(fd);
			fd = -1;
		}
	}

	bool open_segment() {
		// Retry roughly once per second at physics rates when the clock is absent.
		if (open_attempts++ % 256 != 0) {
			return false;
		}
		const std::string name = ipc_data_name(SIM_CLOCK_IPC_ID);
		fd = shm_open(name.c_str(), O_RDONLY, 0);
		if (fd == -1) {
			return false;
		}
		struct stat status {};
		if (fstat(fd, &status) == -1 ||
				status.st_size < static_cast<off_t>(sizeof(DataHeader))) {
			close_segment();
			return false;
		}
		void *mapping = mmap(nullptr, sizeof(DataHeader), PROT_READ, MAP_SHARED, fd, 0);
		if (mapping == MAP_FAILED) {
			close_segment();
			return false;
		}
		header = static_cast<const DataHeader *>(mapping);
		if (std::memcmp(header->magic, "GDIPCDAT", 8) != 0 ||
				header->abi_version != ABI_VERSION || header->data_type != DATA_CLOCK) {
			close_segment();
			return false;
		}
		open_attempts = 0;
		return true;
	}

public:
	SimClockReader() = default;
	SimClockReader(const SimClockReader &) = delete;
	SimClockReader &operator=(const SimClockReader &) = delete;
	~SimClockReader() { close_segment(); }

	// Returns true and the current simulation time when GodotClockSource is running.
	bool read(uint64_t &r_time_ns) {
		if (header) {
			// The clock node unlinks its segment on exit; follow a re-created one.
			struct stat status {};
			if (fstat(fd, &status) == -1 || status.st_nlink == 0) {
				close_segment();
				open_attempts = 0;
			}
		}
		if (!header && !open_segment()) {
			return false;
		}
		for (int attempt = 0; attempt < 8; ++attempt) {
			const uint64_t before = __atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE);
			if (before == 0 || (before & 1)) {
				continue;
			}
			const uint64_t value = __atomic_load_n(&header->timestamp_ns, __ATOMIC_RELAXED);
			__atomic_thread_fence(__ATOMIC_ACQUIRE);
			if (__atomic_load_n(&header->sequence, __ATOMIC_ACQUIRE) == before) {
				r_time_ns = value;
				return true;
			}
		}
		return false;
	}
};

} // namespace ipc
} // namespace godot
