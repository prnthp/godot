extends Node3D
## Colors everything that the hand touches with, and lists what starts and stops touching.

const FULL_FORCE := 3.0
const MAX_BALLS := 12

var _closing := true
var _time := 0.0
var _overlays: Dictionary[SuperdexActor3D, StandardMaterial3D]
var _events: PackedStringArray
var _balls: Array[RigidBody3D]

@onready var _example: Example = $Example
@onready var _hand: SuperdexBot3D = $Hand
@onready var _duck: SuperdexActor3D = $Duck.get_actor("rubber_duck")
var _duck_label: Label
var _event_label: Label


func _ready() -> void:
	_example.add_toggle("Squeeze", _closing, func(value): _closing = value)
	_example.add_button("Drop a ball", drop_ball)
	_duck_label = _example.add_label("")
	_event_label = _example.add_label("")

	# With "contact_monitor" on the whole hand, one signal is enough for all of its links.
	_hand.actor_body_entered.connect(_on_contact_changed.bind(true))
	_hand.actor_body_exited.connect(_on_contact_changed.bind(false))
	for link: SuperdexActor3D in _hand.find_children("*", "SuperdexActor3D", true, false):
		if link is SuperdexArticulation3D:
			continue
		var overlay := StandardMaterial3D.new()
		overlay.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		overlay.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		overlay.albedo_color = Color(1.0, 0.25, 0.05, 0.0)
		_overlays[link] = overlay
		for mesh: MeshInstance3D in link.find_children("*", "MeshInstance3D", true, false):
			mesh.material_overlay = overlay


func _physics_process(delta: float) -> void:
	_time += delta
	var bend := 0.5 - 0.5 * cos(_time * 1.2) if _closing else 0.0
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

	for link in _overlays:
		var strength := clampf(link.get_contact_force().length() / FULL_FORCE, 0.0, 1.0)
		if not link.get_colliding_bodies().is_empty():
			strength = maxf(strength, 0.15)
		var overlay := _overlays[link]
		overlay.albedo_color.a = lerpf(overlay.albedo_color.a, 0.85 * strength, 0.3)

	# Deformable actors tell what they touch as well.
	var pressing := 0.0
	for body in _duck.get_colliding_bodies():
		pressing += _duck.get_contact_force(body).length()
	_duck_label.text = "The duck touches %d parts, which press on it with %.1f N." % [_duck.get_colliding_bodies().size(), pressing]
	_event_label.text = "\n".join(_events)


func drop_ball() -> void:
	var ball: RigidBody3D = $Ball.duplicate()
	ball.name = "ball"
	ball.position = Vector3(randf_range(-0.03, 0.05), 0.42, randf_range(-0.05, 0.02))
	ball.freeze = false
	ball.show()
	add_child(ball, true)
	_balls.append(ball)
	if _balls.size() > MAX_BALLS:
		_balls.pop_front().queue_free()


func _on_contact_changed(link: SuperdexActor3D, body: Node, is_touching: bool) -> void:
	_events.append("%s %s %s" % [_get_title(link), "touches" if is_touching else "lets go of", _get_title(body)])
	if _events.size() > 7:
		_events.remove_at(0)


## Links have names such as "link_13_index_finger_middle".
func _get_title(node: Node) -> String:
	var words := Array(String(node.name).to_lower().split("_"))
	return " ".join(words.filter(func(word): return word != "link" and not word.is_valid_int()))
