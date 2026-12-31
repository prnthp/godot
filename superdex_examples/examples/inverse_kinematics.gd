extends Node3D
## The tip of the index finger follows a ball. "SuperdexBotIK3D" finds the joint angles, this only moves the goal.

var _moving := true
var _time := 0.0
var _label: Label

@onready var _example: Example = $Example
@onready var _ball: RigidBody3D = $Ball
@onready var _center: Vector3 = _ball.position
@onready var _solver: SuperdexBotIK3D = $Robot/IK
@onready var _goal: SuperdexIKGoal3D = $Robot/IK/FingerTip


func _ready() -> void:
	_example.add_toggle("Move the ball", _moving, _set_moving)
	_label = _example.add_label("")
	_set_moving(_moving)


func _physics_process(delta: float) -> void:
	if _moving:
		_time += delta
		_ball.global_position = _center + Vector3(0.1 * sin(_time * 0.7), 0.13 * sin(_time * 2.4), 0.25 * sin(_time * 1.2))
	_goal.global_position = _ball.global_position
	_label.text = "The robot can reach it" if _solver.are_goals_reached() else "Out of reach"


func _input(event: InputEvent) -> void:
	# Hand it over to the mouse.
	if _moving and event is InputEventMouseButton and event.pressed and event.button_index == MOUSE_BUTTON_LEFT:
		var camera := get_viewport().get_camera_3d()
		if camera.unproject_position(_ball.global_position).distance_to(event.position) < 40.0:
			_set_moving(false)


func _set_moving(value: bool) -> void:
	_moving = value
	_ball.freeze = value
