extends Node3D
## Turns the nut and the largest gear with a torque. Everything else happens because of contacts.

const NUT_BOTTOM := -0.018
const NUT_TOP := -0.005

## In radians per second.
var nut_speed := 6.0
var gear_speed := 1.5

var _nut_direction := -1.0
var _nut_correction := 0.0
var _gear_correction := 0.0
var _label: Label

@onready var _example: Example = $Example
@onready var _nut: SuperdexActor3D = $Screw.get_actor("nut/nut_m16x2")
@onready var _gears: Array[SuperdexActor3D] = [
	$Gears.get_actor("gear_t20/gear_mod1_t20"),
	$Gears.get_actor("gear_t40/gear_mod1_t40"),
	$Gears.get_actor("gear_t60/gear_mod1_t60"),
]


func _ready() -> void:
	_example.add_slider("Speed of the nut", 0.0, 12.0, nut_speed, func(value): nut_speed = value)
	_example.add_slider("Speed of the large gear", -4.0, 4.0, gear_speed, func(value): gear_speed = value)
	_label = _example.add_label("")


func _physics_process(delta: float) -> void:
	if not _nut.is_active() or not _gears[2].is_active():
		return

	# Up and down along the thread.
	if _nut.position.y < NUT_BOTTOM:
		_nut_direction = 1.0
	elif _nut.position.y > NUT_TOP:
		_nut_direction = -1.0

	# How strongly a torque may react to an error depends on how hard it is to turn the part. These are tiny.
	_nut_correction = _turn(_nut, nut_speed * _nut_direction, 0.00007, _nut_correction, delta)
	_gear_correction = _turn(_gears[2], gear_speed, 0.0005, _gear_correction, delta)

	_label.text = "Nut: %.1f mm\nGears: %.1f, %.1f and %.1f rad/s" % [
		_nut.position.y * 1000.0,
		_gears[0].get_angular_velocity().y,
		_gears[1].get_angular_velocity().y,
		_gears[2].get_angular_velocity().y,
	]


## Returns the sum of all errors so far, which makes up for friction.
func _turn(actor: SuperdexActor3D, speed: float, stiffness: float, correction: float, delta: float) -> float:
	var error := speed - actor.get_angular_velocity().y
	correction = clampf(correction + 4.0 * error * delta, -40.0, 40.0)
	actor.apply_torque(Vector3.UP * stiffness * (error + correction))
	return correction
