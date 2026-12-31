shader_type spatial;
// SuperDex Studio draws a line every 10 cm around what is simulated, and a stronger one every meter further out.
render_mode unshaded, cull_disabled, shadows_disabled, fog_disabled, depth_draw_never;

// Studio's sun shines on the lines, so their colors depend on the direction.
uniform vec3 line_color_x : source_color = vec3(0.72);
uniform vec3 line_color_z : source_color = vec3(0.48);
uniform float line_alpha : hint_range(0.0, 0.5) = 0.25;
uniform float line_width = 0.002;
uniform float spacing = 0.1;
// Half of the width of each area in meters.
uniform vec2 fine_extents = vec2(1.0);
uniform vec2 meter_extents = vec2(3.0);

varying vec2 position;

// How much of a pixel is covered by lines along one axis.
float get_lines(float coordinate, float distance_between, float pixel) {
	float to_line = abs(fract(coordinate / distance_between - 0.5) - 0.5) * distance_between;
	float half_width = line_width * 0.5;
	float half_pixel = pixel * 0.5;
	return clamp(min(half_width, to_line + half_pixel) - max(-half_width, to_line - half_pixel), 0.0, pixel) / pixel;
}

// Returns how visible lines along the X and Z axes are.
vec2 get_grid(float distance_between, vec2 extents, vec2 pixel) {
	vec2 lines = vec2(
			get_lines(position.y, distance_between, pixel.y),
			get_lines(position.x, distance_between, pixel.x));
	vec2 inside = step(abs(position), extents + line_width * 0.5);
	return lines * inside.x * inside.y;
}

void vertex() {
	position = VERTEX.xz;
}

void fragment() {
	vec2 pixel = max(fwidth(position), vec2(0.00001));
	vec2 fine = get_grid(spacing, fine_extents, pixel) * line_alpha;
	vec2 meters = get_grid(1.0, meter_extents, pixel) * line_alpha * 2.0;
	vec2 lines = max(fine, meters);
	ALBEDO = lines.x > lines.y ? line_color_x : line_color_z;
	ALPHA = max(lines.x, lines.y);
}
