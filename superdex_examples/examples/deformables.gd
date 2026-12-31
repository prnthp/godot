extends Node3D

@onready var _example: Example = $Example
@onready var _shirt: SuperdexDeformable3D = $Shirt.get_actor("tshirt")


func _ready() -> void:
	_example.add_button("Let go of the shirt", _shirt.unpin_all_points)
	_example.add_button("Let go of the hammock", $Hammock.unpin_all_points)

	# Points can be fixed in the editor with "initial_pins", or by a script. This hangs up the shirt by its shoulders.
	while not _shirt.is_active():
		await get_tree().physics_frame
	for x: float in [-0.17, 0.17]:
		_shirt.pin_point(_shirt.find_closest_point($Shirt.global_transform * Vector3(x, 0.84, 0.0)))
