shader_type spatial;
// Darkens the corners before tonemapping, with the same formula as Filament, the renderer of SuperDex Studio.
render_mode unshaded, blend_mul, depth_test_disabled, depth_draw_never, cull_disabled, shadows_disabled, fog_disabled;

// Higher values keep the vignette closer to the corners.
uniform float mid_point : hint_range(0.0, 1.0) = 0.75;
uniform float feather : hint_range(0.0, 1.0) = 0.5;

void vertex() {
	POSITION = vec4(VERTEX.xy, 1.0, 1.0);
}

void fragment() {
	vec2 offset = abs(SCREEN_UV - 0.5) * (1.0 - mid_point) * 3.0 * (1.0 - 0.1 * feather);
	ALBEDO = vec3(pow(clamp(1.0 - dot(offset, offset), 0.0, 1.0), feather * 5.0));
}
