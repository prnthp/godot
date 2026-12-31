extends Node3D
## Opens a scene from SuperDex Studio, and spawns one of the objects that belong to it.

var _cube: Node3D
var _time := 0.0
var _playing := true

@onready var _example: Example = $Example
@onready var _scene: Node3D = $Scene
@onready var _robot: SuperdexBot3D = _scene.find_children("*", "SuperdexBot3D", true, false)[0]
@onready var _start := _robot.get_target_positions()


func _ready() -> void:
	_example.add_button("Drop the cube again", spawn_cube)
	_example.add_toggle("Move the fingers", _playing, func(value): _playing = value)
	spawn_cube()


func spawn_cube() -> void:
	if _cube != null:
		_cube.queue_free()
	# The importer keeps the list of objects that the scene can spawn.
	_cube = load(_scene.get_meta("spawnable_prefabs")["cube"]).instantiate()
	_cube.transform = $CubeStart.transform
	add_child(_cube)


func _physics_process(delta: float) -> void:
	if not _playing:
		return
	_time += delta
	var names := _robot.get_joint_names()
	for i in names.size():
		var phase := 0.0
		for finger in 4:
			if ["index", "middle", "ring", "pinky"][finger] in names[i]:
				phase = finger * PI / 2.0
		if names[i].ends_with("mcp_flex"):
			_robot.set_target_position(names[i], _start[i] + 0.25 * sin(_time * 4.0 + phase))
		elif names[i].ends_with("pip"):
			_robot.set_target_position(names[i], _start[i] + 0.2 * cos(_time * 4.0 + phase))
