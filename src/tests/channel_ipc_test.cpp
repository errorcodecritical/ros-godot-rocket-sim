// Tests for common/channel_ipc.h, the core of ChannelPublisherROS / ChannelSubscriberROS,
// without the Godot engine. Built with -DROS2GODOT_BUILD_TESTS=ON (pixi run test-ipc).
//
//   channel_ipc_test selftest
//       writer -> reader round trip in this process: values, names, schema, seqlock,
//       writer removal and replacement.
//   channel_ipc_test publish <ipc_id> <schema> <topic> <names_file> <hz> <seconds>
//       act as a Godot ChannelPublisherROS (registered segment); value i of sample k is
//       k + i / 1000. Used to test godot_bridge's channel_bridge.
//   channel_ipc_test read <ipc_id> <seconds>
//       act as ChannelSubscriberROS and print every new sample (tests the bridge's
//       ROS -> Godot writer).

#include "common/channel_ipc.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <thread>

using namespace godot;

namespace {

int failures = 0;

void expect(bool p_ok, const char *p_what) {
	std::printf("  %s %s\n", p_ok ? "ok  " : "FAIL", p_what);
	failures += p_ok ? 0 : 1;
}

void sleep_s(double p_s) {
	std::this_thread::sleep_for(std::chrono::duration<double>(p_s));
}

int selftest() {
	std::printf("selftest\n");
	const std::string id = "selftest_" + std::to_string(getpid());
	ipc::ChannelWriter writer;
	std::string error;
	expect(writer.open(id, "joint_state", {"a/position", "b/position", "a/velocity"}, "/t", "f", error),
			"writer opens and registers");
	ipc::ChannelWriter duplicate;
	expect(!duplicate.open(id, "x", {"v"}, "/t", "", error), "a second writer with the same ipc_id is refused");

	ipc::ChannelReader reader;
	reader.configure(id, "/dev/shm", 0.2);
	expect(!reader.poll(), "nothing to read before the first write");
	expect(reader.connected(), "reader found the segment");

	const double v1[3] = {1.5, -2.25, 3.0};
	expect(writer.write(v1, 3, 123456789ull, false), "write");
	expect(reader.poll(), "new sample read");
	expect(reader.values.size() == 3 && reader.values[0] == 1.5 && reader.values[1] == -2.25 && reader.values[2] == 3.0,
			"values round-trip");
	expect(reader.names.size() == 3 && reader.names[0] == "a/position" && reader.names[2] == "a/velocity",
			"names round-trip");
	expect(reader.schema == "joint_state" && reader.stamp_ns == 123456789ull && !reader.local_time,
			"schema, stamp and flags");
	expect(reader.sample_count == 1 && reader.age_s() >= 0.0 && reader.age_s() < 0.1, "sample count and age");
	expect(!reader.poll(), "no new sample without a write");
	for (int k = 0; k < 5; ++k) {    // a burst between two polls: the reader gets the newest
		const double v[3] = {10.0 + k, 0, 0};
		writer.write(v, 3, 1000 + k, false);
	}
	expect(reader.poll() && reader.values[0] == 14.0 && reader.stamp_ns == 1004 && reader.sample_count == 6,
			"after a burst the newest sample is read");
	const double wrong[2] = {0, 0};
	expect(!writer.write(wrong, 2, 0, false), "a write with the wrong count is refused");

	// Many writes while reading: every read must be one consistent sample (v, v+1, v+2).
	bool consistent = true;
	std::atomic<bool> done {false};
	std::thread hammer([&]() {
		for (int k = 0; k < 2000000; ++k) {
			const double v[3] = {double(k), double(k) + 1, double(k) + 2};
			writer.write(v, 3, k, true);
		}
		done = true;
	});
	int reads = 0;
	while (!done) {
		if (reader.poll()) {
			++reads;
			consistent = consistent && reader.values[1] == reader.values[0] + 1 && reader.values[2] == reader.values[0] + 2;
		}
	}
	hammer.join();
	std::printf("  (%d concurrent reads)\n", reads);
	expect(consistent && reads > 0, "seqlock: concurrent reads are never torn");

	writer.close();
	reader.poll();
	expect(!reader.connected(), "reader drops a removed segment");
	ipc::ChannelWriter replacement;
	expect(replacement.open(id, "joint_state", {"a/position", "b/position", "a/velocity"}, "/t", "f", error),
			"replacement writer opens");
	const double v2[3] = {7, 8, 9};
	replacement.write(v2, 3, 1, false);
	sleep_s(0.25);   // > rescan interval
	bool got = false;
	for (int k = 0; k < 50 && !got; ++k) {
		got = reader.poll() && reader.values[0] == 7;
		sleep_s(0.01);
	}
	expect(got, "reader follows the replacement writer");
	std::printf(failures ? "selftest FAILED (%d)\n" : "selftest passed\n", failures);
	return failures ? 1 : 0;
}

int publish(const std::string &p_id, const std::string &p_schema, const std::string &p_topic,
		const std::string &p_names_file, double p_hz, double p_seconds) {
	std::vector<std::string> names;
	std::ifstream in(p_names_file);
	for (std::string line; std::getline(in, line);) {
		if (!line.empty()) {
			names.push_back(line);
		}
	}
	ipc::ChannelWriter writer;
	std::string error;
	if (!writer.open(p_id, p_schema, names, p_topic, "", error)) {
		std::fprintf(stderr, "open failed: %s\n", error.c_str());
		return 1;
	}
	std::vector<double> values(names.size());
	const int samples = static_cast<int>(p_hz * p_seconds);
	for (int k = 1; k <= samples; ++k) {
		for (size_t i = 0; i < values.size(); ++i) {
			values[i] = k + static_cast<double>(i) / 1000.0;
		}
		writer.write(values.data(), values.size(), static_cast<uint64_t>(k) * 10000000ull, false);
		sleep_s(1.0 / p_hz);
	}
	std::printf("published %d samples of %zu values on %s\n", samples, names.size(), p_id.c_str());
	return 0;
}

int read(const std::string &p_id, double p_seconds) {
	ipc::ChannelReader reader;
	reader.configure(p_id, "/dev/shm", 0.5);
	const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(p_seconds);
	int count = 0;
	while (std::chrono::steady_clock::now() < end) {
		if (reader.poll()) {
			++count;
			std::printf("sample %llu schema=%s stamp=%llu n=%zu age=%.3f |", static_cast<unsigned long long>(reader.sample_count),
					reader.schema.c_str(), static_cast<unsigned long long>(reader.stamp_ns), reader.values.size(), reader.age_s());
			for (size_t i = 0; i < reader.values.size(); ++i) {
				std::printf(" %s=%g", reader.names.size() > i ? reader.names[i].c_str() : "?", reader.values[i]);
			}
			std::printf("\n");
		}
		sleep_s(1.0 / 300.0);
	}
	std::printf("read %d samples from %s\n", count, reader.segment_name().c_str());
	return count ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
	const std::string mode = argc > 1 ? argv[1] : "selftest";
	if (mode == "selftest") {
		return selftest();
	}
	if (mode == "publish" && argc == 8) {
		return publish(argv[2], argv[3], argv[4], argv[5], std::atof(argv[6]), std::atof(argv[7]));
	}
	if (mode == "read" && argc == 4) {
		return read(argv[2], std::atof(argv[3]));
	}
	std::fprintf(stderr, "usage: see the comment at the top of channel_ipc_test.cpp\n");
	return 2;
}
