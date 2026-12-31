extends Node3D
## Ties cloth, ropes and cables to other objects, and lets go of them while the simulation runs.

## The rope lets go of the ball if it takes more force than this.
const TEAR_FORCE := 14.0
const BALL_RADIUS := 0.06

var _swinging := true
var _time := 0.0

@onready var _example: Example = $Example
@onready var _hook: SuperdexAttachment3D = $Ball/Hook
@onready var _crane_start: Vector3 = $Crane.position
var _force_bar: ProgressBar
var _label: Label


func _ready() -> void:
	_example.add_button("Open a clip", open_clip)
	_example.add_toggle("Move the crane", _swinging, func(value): _swinging = value)
	_example.add_slider("Weight of the ball", 0.2, 2.0, $Ball.mass, func(value): $Ball.mass = value)
	_example.add_button("Hang up the ball", hang_up_ball)
	_example.add_toggle("Hold the direction of the cable", true, func(value):
		$Plug/Cable.keep_direction = value
		$Socket/Cable.keep_direction = value)
	_force_bar = _example.add_bar(TEAR_FORCE)
	_label = _example.add_label("")

	# Attached objects collide again after they are released. The clips go through the towel, so it would get
	# caught on them.
	for clip in get_tree().get_nodes_in_group("clips"):
		$Towel.add_collision_exception_with(clip)


func _physics_process(delta: float) -> void:
	# The upper end of the rope follows an attachment without a target.
	if _swinging:
		_time += delta
		$Crane.position.x = _crane_start.x + 0.12 * sin(_time * 2.0)

	var force := _hook.get_force().length()
	_force_bar.value = force
	if force > TEAR_FORCE:
		_hook.enabled = false
	_label.text = "The rope holds the ball with %.1f N." % force if _hook.enabled else "The rope lost the ball."


func open_clip() -> void:
	for clip in get_tree().get_nodes_in_group("clips"):
		var attachment: SuperdexAttachment3D = clip.get_node("Towel")
		if attachment.enabled:
			attachment.enabled = false
			return


func hang_up_ball() -> void:
	if _hook.enabled:
		return
	var end: Vector3 = $Rope.get_point_position($Rope.get_point_count() - 1)
	# It mustn't fall before the rope holds it.
	$Ball.freeze = true
	$Ball.global_transform = Transform3D(Basis.IDENTITY, end - Vector3(0.0, BALL_RADIUS, 0.0))
	_hook.enabled = true
	while not _hook.is_attached():
		await get_tree().physics_frame
	$Ball.freeze = false
