extends Node3D
## Scrambles the cube with random turns, and then takes them back.

## How stiff the motors of the faces are, in newton meters per radian.
@export var stiffness := 0.02
@export var damping := 0.0006
@export var max_torque := 0.03
## In radians per second.
@export var speed := 5.0
@export var hold_stiffness := 0.03
@export var hold_damping := 0.001

# Each move is the number of the face and the direction.
var _moves: Array[Vector2i]
var _solving := false
var _running := true
var _face_dofs: PackedInt32Array
var _goals: PackedFloat64Array
# These move to the goals smoothly.
var _targets: PackedFloat64Array
var _time := 0.0
var _start: Transform3D
var _label: Label

@onready var _example: Example = $Example
@onready var _cube: SuperdexArticulation3D = $Cube.get_actor("speed_cube_3x3")
@onready var _center: SuperdexActor3D = $Cube.get_actor("speed_cube_3x3/center_link")


func _ready() -> void:
	_example.add_toggle("Turn", _running, func(value): _running = value)
	_label = _example.add_label("")
	seed(3)


func _physics_process(delta: float) -> void:
	if not _cube.is_active():
		return
	if _face_dofs.is_empty():
		_start = _center.global_transform
		for i in 6:
			_face_dofs.append(_cube.get_joint_first_dof(_cube.find_joint("face%d_joint" % (i + 1))))
			_goals.append(0.0)
			_targets.append(0.0)

	var positions := _cube.get_dof_positions()
	var velocities := _cube.get_dof_velocities()

	# The motors only act on the middle piece of each face. It pushes the other eight along.
	var largest_error := 0.0
	var forces := PackedFloat64Array()
	forces.resize(positions.size())
	for i in 6:
		var dof := _face_dofs[i]
		_targets[i] = move_toward(_targets[i], _goals[i], speed * delta)
		var error := _targets[i] - positions[dof]
		largest_error = maxf(largest_error, absf(_goals[i] - positions[dof]))
		forces[dof] = clampf(stiffness * error - damping * velocities[dof], -max_torque, max_torque)
	_cube.set_dof_forces(forces)
	_hold_center()

	_time += delta
	if _running and largest_error < 0.05 and _time > 0.4:
		_time = 0.0
		_turn_next()
	_label.text = "%s, %d turns from the start" % ["Solving" if _solving else "Scrambling", _moves.size()]


func _turn_next() -> void:
	if not _solving:
		var move := Vector2i(randi() % 6, 1 if randf() < 0.5 else -1)
		# Don't take back the last turn.
		if not _moves.is_empty() and _moves[-1].x == move.x:
			move.x = (move.x + 1) % 6
		_moves.append(move)
		_goals[move.x] += move.y * PI / 2.0
		_solving = _moves.size() == 10
	elif not _moves.is_empty():
		var move: Vector2i = _moves.pop_back()
		_goals[move.x] -= move.y * PI / 2.0
	else:
		_solving = false


## Holds the core in the air like an invisible hand.
func _hold_center() -> void:
	var pull := _start.origin - _center.global_position
	_center.apply_central_force(20.0 * pull - 1.5 * _center.get_linear_velocity() + Vector3.UP * 0.8)
	var rotation_error := (_start.basis * _center.global_basis.orthonormalized().inverse()).get_rotation_quaternion()
	_center.apply_torque(hold_stiffness * rotation_error.get_axis() * wrapf(rotation_error.get_angle(), -PI, PI) - hold_damping * _center.get_angular_velocity())
