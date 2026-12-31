shader_type spatial;
// The ground itself is invisible. It only gets darker where something blocks the sun, like in SuperDex Studio.
render_mode ambient_light_disabled, specular_disabled, cull_disabled, fog_disabled;

uniform float strength : hint_range(0.0, 1.0) = 0.75;

void fragment() {
	ALBEDO = vec3(0.0);
	ALPHA = 0.0;
}

void light() {
	if (LIGHT_IS_DIRECTIONAL) {
		ALPHA = max(ALPHA, (1.0 - ATTENUATION) * strength);
	}
}
