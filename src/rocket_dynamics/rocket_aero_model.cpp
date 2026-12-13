#include "rocket_aero_model.h"

#include <godot_cpp/core/class_db.hpp>

#include <algorithm>
#include <cmath>

using namespace godot;

namespace {

constexpr double G0 = 9.80665;
constexpr double R_AIR = 287.053;
constexpr double PI_D = 3.14159265358979323846;

// ISA layers: base altitude m, base temperature K, lapse K/m, base pressure Pa (as rocket_physics.gd)
constexpr double ISA[7][4] = {
	{ 0.0, 288.15, -0.0065, 101325.0 },
	{ 11000.0, 216.65, 0.0, 22632.06 },
	{ 20000.0, 216.65, 0.001, 5474.889 },
	{ 32000.0, 228.65, 0.0028, 868.0187 },
	{ 47000.0, 270.65, 0.0, 110.9063 },
	{ 51000.0, 270.65, -0.0028, 66.93887 },
	{ 71000.0, 214.65, -0.002, 3.95642 },
};

constexpr double CD_MACH[8] = { 0.0, 0.6, 0.9, 1.1, 1.5, 2.0, 3.0, 5.0 };
constexpr double CD_NOSE_FIRST[8] = { 0.30, 0.30, 0.50, 0.60, 0.55, 0.45, 0.35, 0.30 };
constexpr double CD_BASE_FIRST[8] = { 0.90, 0.90, 1.10, 1.30, 1.30, 1.20, 1.10, 1.00 };
constexpr double PG_MACH[3] = { 0.8, 1.0, 1.2 };
constexpr double PG_VALUE[3] = { 1.667, 1.9, 1.508 };

template <size_t N>
double table(const double (&xs)[N], const double (&ys)[N], double x) {
	if (x <= xs[0]) {
		return ys[0];
	}
	for (size_t i = 1; i < N; ++i) {
		if (x <= xs[i]) {
			return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
		}
	}
	return ys[N - 1];
}

double smoothstep(double from, double to, double x) {
	if (from == to) {
		return x < from ? 0.0 : 1.0;
	}
	const double t = std::clamp((x - from) / (to - from), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

double compress(double m) {
	if (m < 0.8) {
		return 1.0 / std::sqrt(1.0 - m * m);
	}
	if (m < 1.2) {
		return table(PG_MACH, PG_VALUE, m);
	}
	return std::min(1.0 / std::sqrt(m * m - 1.0), 1.508);
}

struct V {
	double x, y, z;
	V() : x(0), y(0), z(0) {}
	V(double a, double b, double c) : x(a), y(b), z(c) {}
	explicit V(const Vector3 &v) : x(v.x), y(v.y), z(v.z) {}
	V operator+(const V &o) const { return { x + o.x, y + o.y, z + o.z }; }
	V operator-(const V &o) const { return { x - o.x, y - o.y, z - o.z }; }
	V operator*(double s) const { return { x * s, y * s, z * s }; }
	V &operator+=(const V &o) {
		x += o.x;
		y += o.y;
		z += o.z;
		return *this;
	}
	double dot(const V &o) const { return x * o.x + y * o.y + z * o.z; }
	V cross(const V &o) const { return { y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x }; }
	double length() const { return std::sqrt(dot(*this)); }
};

} // namespace

void RocketAeroModel::_bind_methods() {
	ClassDB::bind_method(D_METHOD("configure_body", "seg_y", "seg_d", "seg_dsdy", "seg_dl", "reference_radius",
								 "crossflow_cd"),
			&RocketAeroModel::configure_body);
	ClassDB::bind_method(D_METHOD("configure_fins", "area", "cn_alpha", "cd_cross", "cd0"),
			&RocketAeroModel::configure_fins);
	ClassDB::bind_static_method("RocketAeroModel", D_METHOD("atmosphere", "altitude_m"), &RocketAeroModel::atmosphere);
	ClassDB::bind_method(D_METHOD("compute", "body", "com_world", "linear_velocity", "angular_velocity", "wind",
								 "rho", "speed_of_sound", "body_aero", "fin_positions", "fin_normals"),
			&RocketAeroModel::compute);
}

void RocketAeroModel::configure_body(const PackedFloat64Array &p_seg_y, const PackedFloat64Array &p_seg_d,
		const PackedFloat64Array &p_seg_dsdy, double p_seg_dl, double p_reference_radius, double p_crossflow_cd) {
	seg_y = p_seg_y;
	seg_d = p_seg_d;
	seg_dsdy = p_seg_dsdy;
	seg_dl = p_seg_dl;
	reference_radius = p_reference_radius;
	crossflow_cd = p_crossflow_cd;
}

void RocketAeroModel::configure_fins(double p_area, double p_cn_alpha, double p_cd_cross, double p_cd0) {
	fin_area = p_area;
	fin_cn_alpha = p_cn_alpha;
	fin_cd_cross = p_cd_cross;
	fin_cd0 = p_cd0;
}

PackedFloat64Array RocketAeroModel::atmosphere(double p_altitude_m) {
	const double h = std::max(p_altitude_m, -1000.0);
	double t, p;
	if (h >= 86000.0) {
		t = 186.87;
		p = 0.3734 * std::exp(-(h - 86000.0) / 5500.0);
	} else {
		const double *layer = ISA[0];
		for (const auto &l : ISA) {
			if (h >= l[0]) {
				layer = l;
			}
		}
		const double dh = h - layer[0];
		t = layer[1] + layer[2] * dh;
		if (std::abs(layer[2]) < 1e-9) {
			p = layer[3] * std::exp(-G0 * dh / (R_AIR * layer[1]));
		} else {
			p = layer[3] * std::pow(t / layer[1], -G0 / (R_AIR * layer[2]));
		}
	}
	PackedFloat64Array out;
	out.resize(4);
	out[0] = p;
	out[1] = t;
	out[2] = p / (R_AIR * t);
	out[3] = std::sqrt(1.4 * R_AIR * t);
	return out;
}

PackedFloat64Array RocketAeroModel::compute(const Transform3D &p_body, const Vector3 &p_com_world,
		const Vector3 &p_linear_velocity, const Vector3 &p_angular_velocity, const Vector3 &p_wind, double p_rho,
		double p_speed_of_sound, bool p_body_aero, const PackedVector3Array &p_fin_positions,
		const PackedVector3Array &p_fin_normals) const {
	const V com(p_com_world), vel(p_linear_velocity), omega(p_angular_velocity), wind(p_wind);
	V force, torque;

	if (p_body_aero) {
		const Vector3 axis_g = p_body.basis.get_column(1).normalized();
		const V axis(axis_g);
		const V origin(p_body.origin);
		const V col_y(p_body.basis.get_column(1));               // to_global(0, y, 0) = origin + basis.y * y
		const double a_ref = PI_D * reference_radius * reference_radius;
		const int64_t n_seg = seg_y.size();
		for (int64_t i = 0; i < n_seg; ++i) {
			const V p = origin + col_y * seg_y[i];
			const V w = wind - (vel + omega.cross(p - com));      // relative wind at this strip
			const double speed = w.length();
			if (speed < 0.05) {
				continue;
			}
			const double mach = speed / p_speed_of_sound;
			const double w_ax = w.dot(axis);
			const V w_pr = w - axis * w_ax;
			V f;
			// 1) axial drag, shared uniformly over the strips
			const double cd_ax = w_ax < 0.0 ? table(CD_MACH, CD_NOSE_FIRST, mach) : table(CD_MACH, CD_BASE_FIRST, mach);
			f += axis * (0.5 * p_rho * cd_ax * (a_ref / double(n_seg)) * std::abs(w_ax) * w_ax);
			// 2) crossflow drag
			const double cdc = crossflow_cd * (1.0 + 0.25 * smoothstep(0.6, 1.2, mach));
			f += w_pr * (0.5 * p_rho * cdc * seg_d[i] * seg_dl * w_pr.length());
			// 3) slender-body normal force from the area change along the flow
			const double sgn = w_ax >= 0.0 ? 1.0 : -1.0;
			f += w_pr * (p_rho * std::abs(w_ax) * sgn * seg_dsdy[i] * seg_dl);
			force += f;
			torque += (p - com).cross(f);
		}
	}

	const int64_t n_fins = std::min(p_fin_positions.size(), p_fin_normals.size());
	for (int64_t i = 0; i < n_fins; ++i) {
		const V p(p_fin_positions[i]);
		const V n(p_fin_normals[i].normalized());
		const V w = wind - (vel + omega.cross(p - com));
		const double speed = w.length();
		if (speed < 0.05) {
			continue;
		}
		const double mach = speed / p_speed_of_sound;
		const double w_n = w.dot(n);
		const V w_p = w - n * w_n;
		const double alpha = std::atan2(std::abs(w_n), w_p.length());
		const double q = 0.5 * p_rho * speed * speed;
		const double cn = fin_cn_alpha * compress(mach) * std::sin(alpha) * std::cos(alpha) +
				fin_cd_cross * std::sin(alpha) * std::sin(alpha);
		const double sign_n = w_n > 0.0 ? 1.0 : (w_n < 0.0 ? -1.0 : 0.0);
		const V f_n = n * (sign_n * q * fin_area * cn);
		const double cd0 = fin_cd0 * (1.0 + 1.2 * std::exp(-std::pow((mach - 1.0) / 0.2, 2.0)));
		const V f_d = w_p * (0.5 * p_rho * speed * fin_area * cd0);
		const V f = f_n + f_d;
		force += f;
		torque += (p - com).cross(f);
	}

	PackedFloat64Array out;
	out.resize(6);
	out[0] = force.x;
	out[1] = force.y;
	out[2] = force.z;
	out[3] = torque.x;
	out[4] = torque.y;
	out[5] = torque.z;
	return out;
}
