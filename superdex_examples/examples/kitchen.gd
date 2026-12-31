extends Node3D
## Reads and moves the joints of the cabinet, which is an articulation in the prefab.

@onready var _example: Example = $Example
@onready var _cabinet: SuperdexArticulation3D = $Kitchen.get_actor("cabinet/cabinet")
@onready var _faucet: SuperdexArticulation3D = $Kitchen.get_actor("faucet/faucet")

var _open := false
var _label: Label


func _ready() -> void:
	_example.add_toggle("Open the cabinet", _open, func(value): _open = value)
	_example.add_button("Put everything back", $Kitchen.reset)
	_label = _example.add_label("")


func _physics_process(_delta: float) -> void:
	if not _cabinet.is_active():
		return
	var positions := _cabinet.get_dof_positions()
	var velocities := _cabinet.get_dof_velocities()
	var lower := _cabinet.get_dof_lower_limits()
	var upper := _cabinet.get_dof_upper_limits()
	if _open:
		var forces := PackedFloat64Array()
		for i in positions.size():
			# The closed position is zero, and the doors open in opposite directions.
			var goal := upper[i] if absf(upper[i]) > absf(lower[i]) else lower[i]
			forces.append(clampf(4.0 * (goal * 0.8 - positions[i]) - 1.5 * velocities[i], -2.0, 2.0))
		_cabinet.set_dof_forces(forces)

	var text := ""
	for articulation: SuperdexArticulation3D in [_cabinet, _faucet]:
		var angles := articulation.get_dof_positions()
		for i in articulation.get_joint_count():
			if articulation.get_joint_dof_count(i) == 1:
				text += "%s: %.0f°\n" % [articulation.get_joint_name(i), rad_to_deg(angles[articulation.get_joint_first_dof(i)])]
	_label.text = text.strip_edges()
