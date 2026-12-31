class_name DragTool
extends Node3D
## Pulls whatever is under the mouse with a spring while the left mouse button is pressed. This works with Godot's rigid
## bodies, with actors from Superdex prefabs, with links of robots, and with cloth, cables and soft objects.

## How quickly an object follows the mouse. The force is proportional to its mass.
@export var frequency := 3.0
## This stays below 1 because the force only changes once per physics tick, so more damping would make light parts shake.
@export var damping_ratio := 0.5

var _object: Node3D
var _local_point: Vector3
var _soft_point := -1
var _target: Vector3
var _plane: Plane

@onready var _line: MeshInstance3D = $Line


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		if event.pressed:
			_pick(event.position)
		else:
			_release()
	elif event is InputEventMouseMotion and _object != null:
		_move(event.position)


func _physics_process(_delta: float) -> void:
	if _object == null:
		return
	if not is_instance_valid(_object):
		_object = null
		return
	if _soft_point >= 0:
		# Deformable objects don't have a mass at each point, so the point moves with the mouse instead.
		_object.move_pinned_point(_soft_point, _target)
		return

	var mass: float = _object.mass if _object is RigidBody3D else _object.get_mass()
	var offset := _object.global_basis.orthonormalized() * _local_point
	var linear_velocity: Vector3 = _object.linear_velocity if _object is RigidBody3D else _object.get_linear_velocity()
	var angular_velocity: Vector3 = _object.angular_velocity if _object is RigidBody3D else _object.get_angular_velocity()
	var velocity := linear_velocity + angular_velocity.cross(offset)
	var speed := TAU * frequency
	var pull := _target - (_object.global_position + offset)
	_object.apply_force(mass * (speed * speed * pull - 2.0 * damping_ratio * speed * velocity), offset)


func _process(_delta: float) -> void:
	_line.visible = is_instance_valid(_object)
	if not _line.visible:
		return
	var start := _get_point()
	var length := start.distance_to(_target)
	if length > 0.0001:
		var y := (_target - start) / length
		var x := y.cross(Vector3.RIGHT if absf(y.x) < 0.9 else Vector3.UP).normalized()
		_line.global_transform = Transform3D(Basis(x, y * length, x.cross(y)), (start + _target) * 0.5)


func _get_point() -> Vector3:
	if _soft_point >= 0:
		return _object.get_point_position(_soft_point)
	return _object.global_position + _object.global_basis.orthonormalized() * _local_point


func _pick(mouse: Vector2) -> void:
	var camera := get_viewport().get_camera_3d()
	var origin := camera.project_ray_origin(mouse)
	var direction := camera.project_ray_normal(mouse)
	var closest := INF

	var hit := get_world_3d().direct_space_state.intersect_ray(PhysicsRayQueryParameters3D.create(origin, origin + direction * 50.0))
	if not hit.is_empty():
		closest = origin.distance_to(hit.position)
		if hit.collider is RigidBody3D or (hit.collider is SuperdexActor3D and hit.collider.get_mass() > 0.0):
			_object = hit.collider
			_soft_point = -1
			_local_point = _object.global_basis.orthonormalized().inverse() * (hit.position - _object.global_position)

	# Raycasts don't find deformable objects, so this looks for the first point that is close to the ray.
	for node in get_tree().current_scene.find_children("*", "SuperdexDeformable3D", true, false):
		# Soft parts of a robot or an articulation belong to a link, and have no mass of their own.
		if node.get_mass() == 0.0:
			continue
		var points: PackedVector3Array = node.get_point_positions()
		for i in points.size():
			var along := direction.dot(points[i] - origin)
			if along > 0.0 and along < closest - 0.005 and points[i].distance_to(origin + direction * along) < along * 0.015 + 0.005:
				closest = along
				_object = node
				_soft_point = i

	if _object != null:
		_plane = Plane(camera.global_basis.z, _get_point())
		_move(mouse)


func _move(mouse: Vector2) -> void:
	var camera := get_viewport().get_camera_3d()
	var point = _plane.intersects_ray(camera.project_ray_origin(mouse), camera.project_ray_normal(mouse))
	if point != null:
		_target = point


func _release() -> void:
	if is_instance_valid(_object) and _soft_point >= 0:
		_object.unpin_point(_soft_point)
	_object = null
	_soft_point = -1
