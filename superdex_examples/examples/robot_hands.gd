extends Node3D
## Moves two hands between poses by setting the target of each joint.

# How far each finger is bent from 0 to 1: thumb, index, middle, ring and little finger.
const POSES := {
	"Open": [0.0, 0.0, 0.0, 0.0, 0.0],
	"Fist": [0.8, 1.0, 1.0, 1.0, 1.0],
	"Point": [0.8, 0.0, 1.0, 1.0, 1.0],
	"Victory": [0.8, 0.0, 0.0, 1.0, 1.0],
	"Pinch": [0.65, 0.55, 0.1, 0.05, 0.0],
	"Thumbs up": [0.0, 1.0, 1.0, 1.0, 1.0],
}
const FINGERS := ["thumb", "index", "middle", "ring", "pinky"]
# The angle of each kind of joint when a finger is bent completely.
const ANGLES := { "cmc_flex": 0.9, "cmc_abd": -0.6, "thumb_mcp": 0.7, "thumb_ip": 0.9, "mcp_flex": 1.35, "pip": 1.7, "dip": 0.9 }

var _changing := true
var _time := 0.0
var _pose := 0

@onready var _example: Example = $Example
@onready var _hands: Array[SuperdexBot3D] = [$LeftHand, $RightHand]


func _ready() -> void:
	_example.add_toggle("Change by itself", _changing, func(value): _changing = value)
	for pose: String in POSES:
		_example.add_button(pose, set_pose.bind(pose))
	set_pose("Open")


func _physics_process(delta: float) -> void:
	_time += delta
	if _changing and _time > 1.5:
		_time = 0.0
		_pose = (_pose + 1) % POSES.size()
		set_pose(POSES.keys()[_pose])


func set_pose(pose: String) -> void:
	for hand in _hands:
		for joint in hand.get_joint_names():
			var target := 0.0
			for i in FINGERS.size():
				if FINGERS[i] in joint:
					for kind: String in ANGLES:
						if joint.ends_with(kind):
							target = ANGLES[kind] * POSES[pose][i]
			# Spread the fingers.
			if pose == "Victory" and joint.ends_with("index_finger_mcp_abd"):
				target = 0.25
			elif pose == "Victory" and joint.ends_with("middle_finger_mcp_abd"):
				target = -0.15
			hand.set_target_position(joint, target)
