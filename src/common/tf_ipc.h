#pragma once

#include <cstddef>
#include <cstdint>

namespace godot {
namespace tf_ipc {

constexpr uint32_t ABI_VERSION = 3;
constexpr size_t MAX_FRAMES = 256;
constexpr size_t FRAME_NAME_SIZE = 64;
constexpr size_t SHM_NAME_SIZE = 64;
constexpr uint64_t STALE_TIMEOUT_NS = 2000000000ULL;

struct Header {
	char magic[8];
	uint32_t abi_version;
	uint32_t header_size;
	uint64_t sequence;
	uint64_t heartbeat_ns;
	uint32_t frame_count;
	uint32_t max_frames;
};

struct FrameTransform {
	char parent_frame[FRAME_NAME_SIZE];
	char child_frame[FRAME_NAME_SIZE];
	char topic_name[128];
	float translation[3];
	float rotation_xyzw[4];
	uint64_t publisher_id;
	uint32_t is_static;
	uint32_t reserved;
};

static_assert(sizeof(Header) == 40);
static_assert(sizeof(FrameTransform) == 304);
static_assert(offsetof(Header, sequence) == 16);
static_assert(offsetof(Header, heartbeat_ns) == 24);
static_assert(offsetof(FrameTransform, translation) == 256);
static_assert(offsetof(FrameTransform, publisher_id) == 288);
static_assert(offsetof(FrameTransform, is_static) == 296);

constexpr size_t SHM_SIZE = sizeof(Header) + MAX_FRAMES * sizeof(FrameTransform);

} // namespace tf_ipc
} // namespace godot
