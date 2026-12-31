class_name DebugMenu
extends PanelContainer
## Chooses what [SuperdexDebugger3D] draws. The choice stays the same in the next example.

## The most useful features of Superdex, some of them combined.
const VIEWS: Array[Dictionary] = [
	{ "name": "Collision shapes", "features": ["actor_collider", "actor_mesh"], "about": "What objects look like to Superdex. SDF shapes are drawn as the mesh that they were made from." },
	{ "name": "Contact points", "features": ["actor_active_contact_positions"], "about": "Where objects touch each other or are about to." },
	{ "name": "Contact forces", "features": ["actor_active_contact_forces"], "about": "The force at each contact point, in blue. Light blue is the same for the other object." },
	{ "name": "Velocities", "features": ["rigid_velocity"], "about": "Light blue is the linear velocity, and magenta is the angular velocity." },
	{ "name": "Axes of objects", "features": ["actor_root_transform"], "about": "The origin and the axes of each object: X is red, Y is green and Z is blue." },
	{ "name": "Targets of robots", "features": ["articulated_target_pose"], "about": "Where the drives of robots try to move the links." },
	{ "name": "Bounding boxes", "features": ["actor_aabb_world_tight_fit"], "about": "A box around each object." },
	{ "name": "Islands", "features": ["island_aabb_world_tight_fit"], "about": "Boxes around objects that affect each other, so Superdex solves them together." },
]

## These stay when another scene is opened.
static var _is_open := false
static var _is_drawing := false
static var _is_on_top := true
static var _force_scale := 0.1
static var _features: Dictionary[String, bool] = { "actor_collider": true, "actor_mesh": true, "actor_active_contact_positions": true }

## Set by [Example].
var debugger: SuperdexDebugger3D

var _view_boxes: Array[CheckBox] = []
var _feature_boxes: Dictionary[String, CheckBox] = {}


func _ready() -> void:
	if get_tree().debug_collisions_hint:
		# "Visible Collision Shapes" in the editor leaves this to the debugger if there is one.
		_is_drawing = true
	for view in VIEWS:
		var box := _add_box(%Views, view.name, view.about)
		box.toggled.connect(func(value): _choose(view.features, value))
		_view_boxes.push_back(box)
	for feature in SuperdexDebugger3D.get_feature_list():
		var title := feature.capitalize().replace("Aabb", "AABB").replace("Bsh", "BSH").replace("Sdf", "SDF").replace("Bcs", "BCs")
		var box := _add_box(%Features, title, title + "\n" + _describe(feature))
		box.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
		box.toggled.connect(func(value): _choose([feature], value))
		_feature_boxes[feature] = box

	%Open.toggled.connect(_open)
	%Draw.toggled.connect(func(value): _is_drawing = value; _apply())
	%OnTop.toggled.connect(func(value): _is_on_top = value; _apply())
	%ForceScale.value_changed.connect(func(value): _force_scale = value; _apply())
	%All.toggled.connect(_show_all)
	%Pause.toggled.connect(func(value): debugger.paused = value)
	%Step.pressed.connect(_step)
	get_viewport().size_changed.connect(_fit)
	_apply()
	_show_all(false)
	_open(_is_open)


func _unhandled_key_input(event: InputEvent) -> void:
	if not event.pressed:
		return
	match event.keycode:
		KEY_V when not event.is_echo():
			%Draw.button_pressed = not %Draw.button_pressed
		KEY_P when not event.is_echo():
			%Pause.button_pressed = not %Pause.button_pressed
		KEY_PERIOD:
			_step()


func _open(value: bool) -> void:
	_is_open = value
	%Open.set_pressed_no_signal(value)
	%Open.text = "Debug view  %s" % ("▴" if value else "▾")
	%Content.visible = value
	_fit()


func _show_all(value: bool) -> void:
	%Views.visible = not value
	%Scroll.visible = value
	%All.text = "Fewer options" if value else "All %d options" % _feature_boxes.size()
	_fit()


func _step() -> void:
	%Pause.button_pressed = true
	debugger.step()


func _choose(features: Array, value: bool) -> void:
	for feature in features:
		if value:
			_features[feature] = true
		else:
			_features.erase(feature)
	if value:
		_is_drawing = true
	_apply()


func _apply() -> void:
	for feature in _feature_boxes:
		_feature_boxes[feature].set_pressed_no_signal(feature in _features)
		if debugger.is_feature_enabled(feature) != (feature in _features):
			debugger.set_feature_enabled(feature, feature in _features)
	for i in VIEWS.size():
		_view_boxes[i].set_pressed_no_signal(VIEWS[i].features.all(func(feature): return feature in _features))
	debugger.draw_enabled = _is_drawing
	debugger.draw_on_top = _is_on_top
	debugger.force_scale = _force_scale
	%Draw.set_pressed_no_signal(_is_drawing)
	%OnTop.set_pressed_no_signal(_is_on_top)
	%ForceScale.set_value_no_signal(_force_scale)
	%ForceLabel.text = "Length of forces: %s m/N" % String.num(_force_scale, 3)
	# They can be chosen before they are drawn.
	%Choices.modulate.a = 1.0 if _is_drawing else 0.6


func _describe(feature: String) -> String:
	for view in VIEWS:
		if view.features == [feature]:
			return view.about
	return SuperdexDebugger3D.get_feature_description(feature)


func _add_box(parent: Control, text: String, about: String) -> CheckBox:
	var box := CheckBox.new()
	box.text = text
	box.tooltip_text = about
	box.focus_mode = Control.FOCUS_NONE
	parent.add_child(box)
	return box


## Makes the list as high as possible without covering the buttons at the bottom.
func _fit() -> void:
	%Scroll.custom_minimum_size.y = 0.0
	if %Scroll.is_visible_in_tree():
		%Scroll.custom_minimum_size.y = maxf(get_viewport_rect().size.y - global_position.y - get_combined_minimum_size().y - 80.0, 60.0)
