# Creates studio_filmic.exr. Run it again after changing the curve:
#   godot --headless --path . --script studio/make_color_correction.gd
#
# SuperDex Studio uses the filmic curve by Krzysztof Narkowicz in the Rec. 2020 color space, which Godot doesn't have.
# The environment uses Reinhard with a white of 8 instead, whose results can be turned back into the original colors.
# This texture does that, and applies the filmic curve to them. It has to be imported as a Texture3D with 64 horizontal
# slices.
extends SceneTree

const SIZE = 64
const WHITE = 8.0
const REC709_TO_REC2020 = Basis(
		Vector3(0.6274039, 0.0690973, 0.0163914),
		Vector3(0.3292830, 0.9195404, 0.0880133),
		Vector3(0.0433131, 0.0113623, 0.8955953))


func _init():
	var image = Image.create_empty(SIZE * SIZE, SIZE, false, Image.FORMAT_RGBH)
	for b in SIZE:
		for g in SIZE:
			for r in SIZE:
				var color = Vector3(get_scene_value(r), get_scene_value(g), get_scene_value(b))
				color = REC709_TO_REC2020 * color
				color = Vector3(filmic(color.x), filmic(color.y), filmic(color.z))
				color = REC709_TO_REC2020.inverse() * color
				image.set_pixel(b * SIZE + r, g, Color(to_srgb(color.x), to_srgb(color.y), to_srgb(color.z)))
	image.save_exr("res://studio/studio_filmic.exr")
	quit()


# Returns the color before tonemapping that Reinhard turns into the one at this position of the texture.
func get_scene_value(index: int) -> float:
	var value = to_linear((index + 0.5) / SIZE)
	# Solves value = x * (1 + x / WHITE^2) / (1 + x) for x.
	var a = 1.0 / (WHITE * WHITE)
	var b = 1.0 - value
	return (-b + sqrt(b * b + 4.0 * a * value)) / (2.0 * a)


func filmic(x: float) -> float:
	return clampf((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0)


func to_linear(value: float) -> float:
	return value / 12.92 if value <= 0.04045 else pow((value + 0.055) / 1.055, 2.4)


func to_srgb(value: float) -> float:
	value = clampf(value, 0.0, 1.0)
	return value * 12.92 if value <= 0.0031308 else 1.055 * pow(value, 1.0 / 2.4) - 0.055
