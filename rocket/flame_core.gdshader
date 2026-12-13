shader_type spatial;
// Open-tube plume mesh: +Y of the mesh is the nozzle end (top), -Y is the tip.
// Used by RocketEffects on a CylinderMesh (cap_top/cap_bottom disabled, height 1, origin at mid-height).
render_mode unshaded, blend_add, cull_disabled, depth_draw_never, fog_disabled;

uniform float throttle : hint_range(0.0, 1.0) = 1.0;
// 0 = sea level, 1 = vacuum. Plume balloons outward along its length as pressure drops.
uniform float expansion : hint_range(0.0, 1.0) = 0.0;
uniform vec3 core_color : source_color = vec3(1.0, 0.95, 0.80);
uniform vec3 edge_color : source_color = vec3(1.0, 0.45, 0.12);
uniform float intensity = 3.0;                 // HDR multiplier (feeds WorldEnvironment glow)
uniform float diamond_strength : hint_range(0.0, 1.0) = 0.5;
uniform float diamond_count = 6.0;
uniform float flicker_speed = 30.0;
uniform float noise_scale = 3.0;

varying float v_t;     // 0 at nozzle, 1 at plume tip
varying vec3 v_obj;

float hash(vec3 p) {
	p = fract(p * 0.3183099 + vec3(0.1, 0.2, 0.3));
	p *= 17.0;
	return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}

float vnoise(vec3 x) {
	vec3 i = floor(x);
	vec3 f = fract(x);
	f = f * f * (3.0 - 2.0 * f);
	return mix(
		mix(mix(hash(i + vec3(0, 0, 0)), hash(i + vec3(1, 0, 0)), f.x),
			mix(hash(i + vec3(0, 1, 0)), hash(i + vec3(1, 1, 0)), f.x), f.y),
		mix(mix(hash(i + vec3(0, 0, 1)), hash(i + vec3(1, 0, 1)), f.x),
			mix(hash(i + vec3(0, 1, 1)), hash(i + vec3(1, 1, 1)), f.x), f.y),
		f.z);
}

void vertex() {
	v_t = clamp(0.5 - VERTEX.y, 0.0, 1.0);
	v_obj = VERTEX;
	VERTEX.xz *= 1.0 + expansion * 3.0 * v_t;
}

void fragment() {
	float t = v_t;
	float fade = pow(1.0 - t, 1.2);

	// Soft silhouette: bright where the surface faces the camera
	float rim = pow(abs(dot(normalize(NORMAL), normalize(VIEW))), 1.5);

	// Turbulence scrolling toward the tip
	float n1 = vnoise(vec3(v_obj.x, v_obj.z, t * noise_scale * 2.0 - TIME * flicker_speed * 0.15) * noise_scale);
	float n2 = vnoise(vec3(v_obj.x, v_obj.z, t * noise_scale * 4.0 - TIME * flicker_speed * 0.30) * noise_scale * 2.0);
	float turb = mix(0.65, 1.0, n1 * 0.6 + n2 * 0.4);

	// Shock diamonds: standing brightness bands, weaker in vacuum
	float d = 0.5 + 0.5 * cos(t * diamond_count * 6.2831853);
	float diamonds = mix(1.0, 0.45 + 0.8 * d,
			diamond_strength * (1.0 - expansion * 0.5) * smoothstep(0.05, 0.3, t));

	float core = pow(1.0 - t, 2.5) * rim;
	vec3 col = mix(edge_color, core_color, clamp(core * 1.5, 0.0, 1.0));

	float a = fade * rim * turb * diamonds * throttle;
	ALBEDO = col * intensity;       // blend_add: result = dst + ALBEDO * ALPHA
	ALPHA = clamp(a, 0.0, 1.0);
}