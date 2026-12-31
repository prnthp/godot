extends Node3D
## Drops more and more objects until the simulation can't keep up with real time.

const COLORS := ["blue", "orange", "yellow", "green", "white"]

@export var shape: Shape3D
@export var mesh: Mesh

@onready var _example: Example = $Example

var _count := 0
var _label: Label


func _ready() -> void:
	var is_async: bool = ProjectSettings.get_setting("physics/superdex_physics_3d/simulation/async_stepping")
	_example.add_button("Drop 100 more", drop.bind(100))
	_example.add_button("Remove all", clear)
	_example.add_label("Async stepping is %s. Change \"Async Stepping\" in Project Settings > Physics > Superdex Physics 3D and restart to compare." % ("on" if is_async else "off"))
	_label = _example.add_label("")
	drop(200)


func _process(delta: float) -> void:
	$Spinner.rotate_y(delta * 2.0)
	_label.text = "%d objects" % _count


func drop(count: int) -> void:
	for i in count:
		var body := RigidBody3D.new()
		body.mass = 0.05
		var collision := CollisionShape3D.new()
		collision.shape = shape
		body.add_child(collision)
		var instance := MeshInstance3D.new()
		instance.mesh = mesh
		instance.material_override = load("res://common/materials/%s.tres" % COLORS[_count % COLORS.size()])
		body.add_child(instance)
		# In layers of 5 × 5, with enough space that they don't start inside of each other.
		body.position = Vector3(i % 5 - 2, 0.0, i / 5 % 5 - 2) * 0.1 + Vector3(randf_range(-0.005, 0.005), 0.4 + 0.1 * (i / 25), randf_range(-0.005, 0.005))
		body.basis = Basis(Quaternion(Vector3.UP, Vector3(randf(), randf(), randf()).normalized()))
		$Objects.add_child(body)
		_count += 1


func clear() -> void:
	for body in $Objects.get_children():
		body.queue_free()
	_count = 0
