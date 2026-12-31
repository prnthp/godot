@tool
class_name Example
extends Node3D
## What all examples have in common: the look of SuperDex Studio, a camera, a tool to pull on things, and a description.

@export var title := "":
	set(value):
		title = value
		_update()
@export_multiline var description := "":
	set(value):
		description = value
		_update()

@export_group("Simulation")
## Small and hard parts need shorter simulation steps than large ones. This overrides the project setting.
@export_range(1, 32) var substeps := 1
## Chains of joints need more iterations. This overrides the project setting.
@export_range(1, 50) var max_solver_iterations := 12

@export_group("Camera", "camera_")
@export var camera_target := Vector3.ZERO:
	set(value):
		camera_target = value
		_update()
@export var camera_distance := 2.0:
	set(value):
		camera_distance = value
		_update()
@export var camera_yaw := 45.0:
	set(value):
		camera_yaw = value
		_update()
@export var camera_pitch := 25.0:
	set(value):
		camera_pitch = value
		_update()

@onready var camera: OrbitCamera = $Camera
@onready var environment: StudioEnvironment = $StudioEnvironment
@onready var _options: VBoxContainer = %Options


func _enter_tree() -> void:
	_update()


func _ready() -> void:
	_update()
	if Engine.is_editor_hint():
		return
	ProjectSettings.set_setting("physics/superdex_physics_3d/simulation/substeps", substeps)
	ProjectSettings.set_setting("physics/superdex_physics_3d/simulation/max_solver_iterations", max_solver_iterations)
	%Previous.pressed.connect(func(): open(-1))
	%Menu.pressed.connect(_open_menu)
	%Next.pressed.connect(func(): open(1))
	%Restart.pressed.connect(get_tree().reload_current_scene)


func _process(_delta: float) -> void:
	if not Engine.is_editor_hint():
		%Speed.text = "%d frames per second" % Engine.get_frames_per_second()


func _unhandled_key_input(event: InputEvent) -> void:
	if Engine.is_editor_hint() or not event.pressed or event.is_echo():
		return
	match event.keycode:
		KEY_R:
			get_tree().reload_current_scene()
		KEY_ESCAPE:
			_open_menu()
		KEY_BRACKETLEFT:
			open(-1)
		KEY_BRACKETRIGHT:
			open(1)


## Opens an example relative to this one in the list.
func open(offset: int) -> void:
	var path := get_tree().current_scene.scene_file_path
	var paths := ExampleList.EXAMPLES.map(func(example): return example.scene)
	get_tree().change_scene_to_file(paths[posmod(paths.find(path) + offset, paths.size())])


func add_button(text: String, pressed: Callable) -> Button:
	var button := Button.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE
	button.pressed.connect(pressed)
	_options.add_child(button)
	return button


func add_toggle(text: String, value: bool, toggled: Callable) -> CheckBox:
	var button := CheckBox.new()
	button.text = text
	button.focus_mode = Control.FOCUS_NONE
	button.button_pressed = value
	button.toggled.connect(toggled)
	_options.add_child(button)
	return button


func add_slider(text: String, from: float, to: float, value: float, changed: Callable) -> HSlider:
	add_label(text)
	var slider := HSlider.new()
	slider.min_value = from
	slider.max_value = to
	slider.step = (to - from) / 1000.0
	slider.value = value
	slider.focus_mode = Control.FOCUS_NONE
	slider.value_changed.connect(changed)
	_options.add_child(slider)
	return slider


func add_bar(to: float) -> ProgressBar:
	var bar := ProgressBar.new()
	bar.max_value = to
	bar.step = 0.0
	bar.show_percentage = false
	bar.custom_minimum_size.y = 8.0
	_options.add_child(bar)
	return bar


func add_label(text: String) -> Label:
	var label := Label.new()
	label.text = text
	label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_options.add_child(label)
	return label


func _open_menu() -> void:
	get_tree().change_scene_to_file("res://main.tscn")


func _update() -> void:
	if not has_node("Camera"):
		return
	$Camera.target = camera_target
	$Camera.distance = camera_distance
	$Camera.yaw = camera_yaw
	$Camera.pitch = camera_pitch
	if Engine.is_editor_hint() and is_inside_tree():
		$Camera.jump()
	%Title.text = title
	%Description.text = description
