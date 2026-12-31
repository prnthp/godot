# Creates the models in this folder. Run it again after changing something:
#   godot --headless --path . --script examples/models/make_models.gd
#
# In the editor, the same is possible without a script: add a SuperdexSDFShape3D with a new SuperdexModel to a body, set
# the model's source mesh and press its "Bake" button.
extends SceneTree


func _initialize() -> void:
	var ring := TorusMesh.new()
	ring.inner_radius = 0.036
	ring.outer_radius = 0.05
	ring.rings = 48
	ring.ring_segments = 16
	save(ring, "ring")

	# Half of a sphere with a smaller one cut out of it.
	var bowl := CSGCombiner3D.new()
	bowl.add_child(make_sphere(0.09, CSGShape3D.OPERATION_UNION))
	bowl.add_child(make_sphere(0.082, CSGShape3D.OPERATION_SUBTRACTION))
	var lid := CSGBox3D.new()
	lid.operation = CSGShape3D.OPERATION_SUBTRACTION
	lid.size = Vector3(0.3, 0.2, 0.3)
	lid.position.y = 0.1
	bowl.add_child(lid)
	root.add_child(bowl)
	await process_frame
	save(bowl.bake_static_mesh(), "bowl", 0.003)

	# A cross that gets caught on others.
	var jack := CSGCombiner3D.new()
	for axis: Vector3 in [Vector3.RIGHT, Vector3.UP, Vector3.BACK]:
		var bar := CSGCylinder3D.new()
		bar.radius = 0.009
		bar.height = 0.1
		bar.sides = 16
		bar.basis = Basis(Quaternion(Vector3.UP, axis))
		jack.add_child(bar)
	root.add_child(jack)
	await process_frame
	save(jack.bake_static_mesh(), "jack")
	quit()


func make_sphere(radius: float, operation: CSGShape3D.Operation) -> CSGSphere3D:
	var sphere := CSGSphere3D.new()
	sphere.radius = radius
	sphere.radial_segments = 48
	sphere.rings = 24
	sphere.operation = operation
	return sphere


func save(mesh: Mesh, file: String, cell_size := 0.002) -> void:
	var model := SuperdexModel.new()
	var start := Time.get_ticks_msec()
	model.create_from_mesh(mesh, cell_size)
	print("%s: SDF baked in %d ms" % [file, Time.get_ticks_msec() - start])
	var shape := SuperdexSDFShape3D.new()
	shape.model = model
	ResourceSaver.save(shape, "res://examples/models/%s_shape.res" % file, ResourceSaver.FLAG_COMPRESS)
	if mesh is ArrayMesh:
		ResourceSaver.save(mesh, "res://examples/models/%s_mesh.res" % file, ResourceSaver.FLAG_COMPRESS)
