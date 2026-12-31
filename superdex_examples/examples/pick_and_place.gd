extends Node3D
## Stacks cubes and puts them back. The gripper holds them only with friction.

## The size of the cubes.
const SIZE := 0.045
const SPEED := 0.45
const OPEN := 0.3
const CLOSED := 0.75

@export var tower: Node3D

var _gripper := OPEN
var _label: Label

@onready var _example: Example = $Example
@onready var _robot: SuperdexBot3D = $Robot
@onready var _goal: SuperdexIKGoal3D = $Robot/IK/Gripper
@onready var _cubes: Array[Node] = $Cubes.get_children()


func _ready() -> void:
	_label = _example.add_label("")
	var starts: Array[Transform3D]
	for cube: Node3D in _cubes:
		starts.append(cube.global_transform)
	await get_tree().create_timer(0.5, true, true).timeout
	while true:
		for i in _cubes.size():
			_label.text = "Stacking cube %d" % (i + 1)
			await _carry(_cubes[i], tower.global_position + Vector3.UP * SIZE * (i + 0.5))
		await _move(tower.global_position + Vector3(0.0, 0.3, 0.0))
		for i in range(_cubes.size() - 1, -1, -1):
			_label.text = "Putting back cube %d" % (i + 1)
			await _carry(_cubes[i], starts[i].origin)


func _physics_process(_delta: float) -> void:
	# The real gripper has one motor and moves these joints with a linkage.
	for side in ["left", "right"]:
		var angle := _gripper if side == "left" else -_gripper
		_robot.set_target_position("2f_85_%s_knuckle_joint" % side, angle)
		_robot.set_target_position("2f_85_%s_inner_knuckle_joint" % side, angle)
		_robot.set_target_position("2f_85_%s_finger_tip_joint" % side, -angle)


func _carry(cube: Node3D, to: Vector3) -> void:
	var above := Vector3.UP * 0.1
	await _move(cube.global_position + above)
	await _move(cube.global_position)
	await _set_gripper(CLOSED)
	await _move(cube.global_position + above)
	await _move(to + above)
	await _move(to + Vector3.UP * 0.001)
	await _set_gripper(OPEN)
	await _move(to + above)


## Moves the goal in a straight line. The robot follows it.
func _move(to: Vector3) -> void:
	while is_inside_tree():
		var delta := get_physics_process_delta_time()
		_goal.global_position = _goal.global_position.move_toward(to, SPEED * delta)
		await get_tree().physics_frame
		if _goal.global_position.is_equal_approx(to):
			break
	await get_tree().create_timer(0.15, true, true).timeout


func _set_gripper(angle: float) -> void:
	_gripper = angle
	await get_tree().create_timer(0.5, true, true).timeout
