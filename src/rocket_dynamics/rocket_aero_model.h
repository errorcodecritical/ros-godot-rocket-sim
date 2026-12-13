#pragma once

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace godot {

// The per-tick force model of RocketPhysics (rocket/rocket_physics.gd) in C++: ISA
// atmosphere, body strip theory (axial drag, crossflow drag, slender-body normal force) and
// grid fins - the same formulas as the GDScript, which stays the reference and the fallback.
// compute() returns the net aerodynamic force and the torque about the centre of mass, so the
// body applies them with one apply_central_force + apply_torque instead of one apply_force per
// strip (the sum of point forces is the same force and moment).
class RocketAeroModel : public RefCounted {
	GDCLASS(RocketAeroModel, RefCounted)

protected:
	static void _bind_methods();

public:
	void configure_body(const PackedFloat64Array &p_seg_y, const PackedFloat64Array &p_seg_d,
			const PackedFloat64Array &p_seg_dsdy, double p_seg_dl, double p_reference_radius,
			double p_crossflow_cd);
	void configure_fins(double p_area, double p_cn_alpha, double p_cd_cross, double p_cd0);

	// [pressure Pa, temperature K, density kg/m^3 (unscaled), speed of sound m/s]
	static PackedFloat64Array atmosphere(double p_altitude_m);

	// [fx, fy, fz, tx, ty, tz] in world axes; torque about com_world
	PackedFloat64Array compute(const Transform3D &p_body, const Vector3 &p_com_world,
			const Vector3 &p_linear_velocity, const Vector3 &p_angular_velocity, const Vector3 &p_wind,
			double p_rho, double p_speed_of_sound, bool p_body_aero, const PackedVector3Array &p_fin_positions,
			const PackedVector3Array &p_fin_normals) const;

private:
	PackedFloat64Array seg_y, seg_d, seg_dsdy;
	double seg_dl = 1.0;
	double reference_radius = 1.5;
	double crossflow_cd = 1.2;
	double fin_area = 1.68;
	double fin_cn_alpha = 2.4;
	double fin_cd_cross = 1.2;
	double fin_cd0 = 0.5;
};

} // namespace godot
