#pragma once

// The one Godot <-> ROS axis convention used by every module (matches the URDF):
//
//     ROS (x, y, z) = Godot (x, -z, y)          Godot (x, y, z) = ROS (x, z, -y)
//
// It applies to world frames and to every node/link frame alike: a Godot node
// whose local axes are (X, Y, Z) corresponds to a ROS frame with x = X, y = -Z,
// z = Y. Sensor data (IMU vectors, LiDAR points) is expressed in that frame, so it
// agrees with the TF tree built from the URDF. Keep ros/tools/check_imu.py
// (M_TF) and ros/nodes/ros_lidar_publisher.py in sync with this file.

#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace godot {
namespace frames {

inline Vector3 godot_to_ros(const Vector3 &p_godot) {
	return Vector3(p_godot.x, -p_godot.z, p_godot.y);
}

inline Vector3 ros_to_godot(const Vector3 &p_ros) {
	return Vector3(p_ros.x, p_ros.z, -p_ros.y);
}

// M with ros = M * godot (rows).
inline Basis godot_to_ros_matrix() {
	return Basis(
			1.0, 0.0, 0.0,
			0.0, 0.0, -1.0,
			0.0, 1.0, 0.0);
}

// A rotation/orientation written in Godot axes, re-expressed in ROS axes.
inline Basis godot_to_ros(const Basis &p_godot) {
	const Basis m = godot_to_ros_matrix();
	return m * p_godot * m.transposed();
}

inline Basis ros_to_godot(const Basis &p_ros) {
	const Basis m = godot_to_ros_matrix();
	return m.transposed() * p_ros * m;
}

} // namespace frames
} // namespace godot
