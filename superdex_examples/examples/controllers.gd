extends Node3D
## Pushes three robots with the same force. How they react depends on what controls their joints.

const FORCE := Vector3(0.0, -25.0, 0.0)

var _pushing := true
var _time := 0.0
var _starts: Dictionary
var _label: Label

@onready var _example: Example = $Example
@onready var _robots: Array[SuperdexBot3D] = [$StiffDrive, $SoftDrive, $TaskSpace]


func _ready() -> void:
	_example.add_toggle("Push with 25 N", _pushing, func(value): _pushing = value)
	_label = _example.add_label("")


func _physics_process(delta: float) -> void:
	_time += delta
	var push := _pushing and fmod(_time, 4.0) > 2.0
	var text := ""
	for robot in _robots:
		var hand := robot.get_link("fr3_link8")
		if not hand.is_active():
			return
		if not _starts.has(robot):
			_starts[robot] = hand.global_transform
			if not robot.controllers.is_empty():
				# This controller holds a link in place instead of joints.
				robot.set_controller_target("hand", hand.global_transform)
		if push:
			hand.apply_force(FORCE)
		var arrow: Node3D = robot.get_node("Arrow")
		arrow.visible = push
		arrow.global_position = hand.global_position + Vector3(0.13, 0.05, 0.0)
		arrow.global_basis = Basis()
		var start: Transform3D = _starts[robot]
		var tilt := start.basis.get_rotation_quaternion().angle_to(hand.global_basis.get_rotation_quaternion())
		text += "%s: %.0f mm, %.1f°\n" % [robot.name.capitalize(), start.origin.distance_to(hand.global_position) * 1000.0, rad_to_deg(tilt)]
	_label.text = text.strip_edges()
