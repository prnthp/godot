@tool
class_name OrbitCamera
extends Camera3D
## Turns around a point with the right mouse button, moves with the middle one, and zooms with the wheel.

@export var target := Vector3.ZERO
@export_range(0.05, 20.0, 0.01, "suffix:m") var distance := 2.0
@export_range(-180.0, 180.0, 0.1, "degrees") var yaw := 45.0
@export_range(-89.0, 89.0, 0.1, "degrees") var pitch := 25.0

var _shown_target: Vector3
var _shown_distance: float
var _shown_angles: Vector2


func _ready() -> void:
	set_process(not Engine.is_editor_hint())
	set_process_unhandled_input(not Engine.is_editor_hint())
	jump()


## Moves there at once.
func jump() -> void:
	_shown_target = target
	_shown_distance = distance
	_shown_angles = Vector2(yaw, pitch)
	_update()


func _process(delta: float) -> void:
	var weight := 1.0 - exp(-delta * 18.0)
	_shown_target = _shown_target.lerp(target, weight)
	_shown_distance = lerpf(_shown_distance, distance, weight)
	_shown_angles = _shown_angles.lerp(Vector2(yaw, pitch), weight)
	_update()


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseMotion:
		if event.button_mask & MOUSE_BUTTON_MASK_MIDDLE or (event.button_mask & MOUSE_BUTTON_MASK_RIGHT and event.shift_pressed):
			var scale := 2.0 * distance * tan(deg_to_rad(fov) * 0.5) / get_viewport().get_visible_rect().size.y
			target += global_basis * Vector3(-event.relative.x, event.relative.y, 0.0) * scale
		elif event.button_mask & MOUSE_BUTTON_MASK_RIGHT:
			yaw -= event.relative.x * 0.3
			pitch = clampf(pitch + event.relative.y * 0.3, -89.0, 89.0)
	elif event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			distance = maxf(distance * 0.9, 0.05)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			distance = minf(distance / 0.9, 20.0)
	elif event is InputEventMagnifyGesture:
		distance = clampf(distance / event.factor, 0.05, 20.0)
	elif event is InputEventPanGesture:
		yaw += event.delta.x * 2.0
		pitch = clampf(pitch + event.delta.y * 2.0, -89.0, 89.0)


func _update() -> void:
	var direction := Basis.from_euler(Vector3(deg_to_rad(-_shown_angles.y), deg_to_rad(_shown_angles.x), 0.0)).z
	look_at_from_position(_shown_target + direction * _shown_distance, _shown_target)
