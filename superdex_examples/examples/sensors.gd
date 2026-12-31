extends Node3D
## Shows the forces that sensors in the fingers measure.

# Each of these links has a sensor called "force".
const LINKS := {
	"Thumb": ["link_04_thumb_middle", "link_05_thumb_distal"],
	"Index finger": ["link_13_index_finger_middle", "link_14_index_finger_distal"],
	"Middle finger": ["link_23_middle_finger_middle", "link_24_middle_finger_distal"],
	"Ring finger": ["link_33_ring_finger_middle", "link_34_ring_finger_distal"],
	"Little finger": ["link_43_pinky_middle", "link_44_pinky_distal"],
}

var _bars: Dictionary
var _labels: Dictionary
var _closing := true
var _time := 0.0

@onready var _example: Example = $Example
@onready var _hand: SuperdexBot3D = $Hand


func _ready() -> void:
	_example.add_toggle("Squeeze", _closing, func(value): _closing = value)
	for title: String in LINKS:
		_labels[title] = _example.add_label(title)
		_bars[title] = _example.add_bar(10.0)


func _physics_process(delta: float) -> void:
	_time += delta
	var bend := 0.5 - 0.5 * cos(_time * 1.6) if _closing else 0.0
	for joint in _hand.get_joint_names():
		if joint.ends_with("mcp_flex"):
			_hand.set_target_position(joint, 0.15 + 1.15 * bend)
		elif joint.ends_with("pip") or joint.ends_with("dip"):
			_hand.set_target_position(joint, 0.25 + 0.75 * bend)
		elif joint.ends_with("cmc_flex"):
			_hand.set_target_position(joint, 0.5 + 0.6 * bend)
		elif joint.ends_with("cmc_abd"):
			_hand.set_target_position(joint, -0.3)
		elif "thumb" in joint:
			_hand.set_target_position(joint, 0.1 + 0.9 * bend)

	for title: String in LINKS:
		var total := 0.0
		for link: String in LINKS[title]:
			var force := _hand.get_sensor_values(link + "/force")
			if force.size() == 3:
				total += Vector3(force[0], force[1], force[2]).length()
		_bars[title].value = lerpf(_bars[title].value, total, 0.2)
		_labels[title].text = "%s: %.1f N" % [title, _bars[title].value]
