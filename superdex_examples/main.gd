extends Control
## The menu, with a card for each example.


func _ready() -> void:
	if not DirAccess.dir_exists_absolute("res://assets/prefabs"):
		%Missing.show()
	for example in ExampleList.EXAMPLES:
		var card := Button.new()
		card.text = example.title
		card.icon = load("res://thumbnails/%s.webp" % example.scene.get_file().get_basename())
		card.icon_alignment = HORIZONTAL_ALIGNMENT_CENTER
		card.vertical_icon_alignment = VERTICAL_ALIGNMENT_TOP
		card.expand_icon = true
		card.custom_minimum_size = Vector2(0.0, 150.0)
		card.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		card.pressed.connect(get_tree().change_scene_to_file.bind(example.scene))
		get_node("%" + example.module).add_child(card)


func _unhandled_key_input(event: InputEvent) -> void:
	if event.is_action_pressed("ui_cancel"):
		get_tree().quit()
