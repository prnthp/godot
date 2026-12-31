@tool
class_name StudioEnvironment
extends Node3D
## The light, colors and ground of SuperDex Studio's 3D view. The node's height is that of the ground.

## Half of the width of the area with a line every 10 cm.
@export var fine_grid_extents := Vector2(1.0, 1.0):
	set(value):
		fine_grid_extents = value
		_update()

## Half of the width of the area with a line every meter.
@export var grid_extents := Vector2(3.0, 3.0):
	set(value):
		grid_extents = value
		_update()

@export var show_grid := true:
	set(value):
		show_grid = value
		_update()

## Whether objects can lie on the ground.
@export var ground_collision := true:
	set(value):
		ground_collision = value
		_update()


func _ready() -> void:
	_update()


func _update() -> void:
	if not is_node_ready():
		return
	var grid: MeshInstance3D = $GroundGrid
	grid.visible = show_grid
	grid.mesh.size = Vector2(grid_extents.max(fine_grid_extents) * 2.0) + Vector2(0.1, 0.1)
	grid.mesh.material.set_shader_parameter("fine_extents", fine_grid_extents)
	grid.mesh.material.set_shader_parameter("meter_extents", grid_extents)
	$Ground/CollisionShape3D.disabled = not ground_collision
