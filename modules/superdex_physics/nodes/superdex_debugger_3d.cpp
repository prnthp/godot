/**************************************************************************/
/*  superdex_debugger_3d.cpp                                              */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "superdex_debugger_3d.h"

#include "../superdex_context.h"
#include "../superdex_physics_server_3d.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/main/scene_tree.h"
#include "scene/main/viewport.h"
#include "scene/resources/3d/world_3d.h"
#include "servers/rendering/rendering_server.h"

#include <mochi_physics/mochi_physics.h>
#include <mochi_physics/mochi_physics_experimental.h>

#include <string>

static const char *FEATURE_PREFIX = "features/";

// The debuggers that show the space they're in. There's one for each at most.
static HashMap<RID, SuperdexDebugger3D *> debuggers;

// Shared with the simulation.
class SuperdexRecording : public RefCounted {
	GDSOFTCLASS(SuperdexRecording, RefCounted);

public:
	SafeFlag active;
};

// "Actor AABB World (tight fit)" becomes "actor_aabb_world_tight_fit".
static String get_feature_id(const String &p_name) {
	return p_name.to_lower().remove_chars("()").replace_char(' ', '_');
}

bool SuperdexDebugger3D::_is_default_feature(const String &p_feature) {
	// The first one doesn't include SDF colliders, but the mesh that they were made from is the same.
	return p_feature == "actor_collider" || p_feature == "actor_mesh" || p_feature == "actor_active_contact_positions";
}

PackedStringArray SuperdexDebugger3D::get_feature_list() {
	PackedStringArray names;
	for (const SuperdexContext::DebugFeature &feature : SuperdexContext::get_debug_features()) {
		names.push_back(get_feature_id(feature.name));
	}
	return names;
}

String SuperdexDebugger3D::get_feature_description(const String &p_feature) {
	for (const SuperdexContext::DebugFeature &feature : SuperdexContext::get_debug_features()) {
		if (get_feature_id(feature.name) == p_feature) {
			return feature.description;
		}
	}
	return String();
}

SuperdexDebugger3D *SuperdexDebugger3D::_find(RID p_space) {
	SuperdexDebugger3D **debugger = debuggers.getptr(p_space);
	return debugger != nullptr ? *debugger : nullptr;
}

void SuperdexDebugger3D::show_collisions(Node3D *p_node) {
	if (Engine::get_singleton()->is_editor_hint() || !p_node->is_inside_tree() || !p_node->get_tree()->is_debugging_collisions_hint()) {
		return;
	}
	Viewport *viewport = p_node->get_viewport();
	if (_find(p_node->get_world_3d()->get_space()) != nullptr || viewport->has_node(NodePath("SuperdexCollisions"))) {
		return;
	}
	SuperdexDebugger3D *debugger = memnew(SuperdexDebugger3D);
	debugger->is_automatic = true;
	debugger->draw_on_top = false;
	debugger->set_name("SuperdexCollisions");
	// The viewport may be busy adding the node that needs this.
	callable_mp((Node *)viewport, &Node::add_child).call_deferred(debugger, false, INTERNAL_MODE_BACK);
}

/* Simulation */

SuperdexSpace3D *SuperdexDebugger3D::_get_space() const {
	SuperdexPhysicsServer3D *server = SuperdexPhysicsServer3D::get_singleton();
	return server != nullptr && space.is_valid() ? server->get_space(space) : nullptr;
}

void SuperdexDebugger3D::_attach() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() == nullptr) {
		WARN_PRINT_ONCE("SuperdexDebugger3D only works if Superdex is selected as the 3D physics engine in the project settings.");
		return;
	}
	const RID world_space = get_world_3d()->get_space();
	SuperdexDebugger3D *other = _find(world_space);
	if (other != nullptr) {
		if (is_automatic) {
			// Several nodes can ask for one before the first is there.
			queue_free();
			return;
		}
		if (!other->is_automatic) {
			WARN_PRINT(vformat("'%s' has no effect, because there can only be one SuperdexDebugger3D in each world and '%s' is already there.", get_name(), other->get_name()));
			return;
		}
		// Something that the user added replaces it.
		other->_detach();
		other->queue_free();
	}

	space = world_space;
	debuggers[space] = this;
	SuperdexSpace3D *superdex_space = _get_space();
	ERR_FAIL_NULL(superdex_space);
	// Godot already shows the shapes of its bodies in this case.
	superdex_space->set_bodies_drawn(!is_automatic);
	superdex_space->set_paused(paused);
	drawing.instantiate();
	drawing->set_updated_callback(callable_mp(this, &SuperdexDebugger3D::_update_mesh));
	superdex_space->add_object(drawing);

	mesh.instantiate();
	material.instantiate();
	material->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
	material->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	material->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
	material->set_flag(BaseMaterial3D::FLAG_SRGB_VERTEX_COLOR, true);
	material->set_flag(BaseMaterial3D::FLAG_DISABLE_FOG, true);
	_update_material();
	instance = RS::get_singleton()->instance_create2(mesh->get_rid(), get_world_3d()->get_scenario());
	RS::get_singleton()->instance_geometry_set_cast_shadows_setting(instance, RSE::SHADOW_CASTING_SETTING_OFF);
	RS::get_singleton()->instance_set_visible(instance, is_visible_in_tree());

	_update_drawing();
}

void SuperdexDebugger3D::_detach() {
	if (_find(space) != this) {
		return;
	}
	stop_recording();
	debuggers.erase(space);
	drawing->set_updated_callback(Callable());
	SuperdexSpace3D *superdex_space = _get_space();
	if (superdex_space != nullptr) {
		superdex_space->remove_object(drawing);
		superdex_space->set_bodies_drawn(true);
		superdex_space->set_paused(false);
	}
	drawing.unref();
	space = RID();
	RS::get_singleton()->free_rid(instance);
	instance = RID();
	mesh.unref();
	material.unref();
}

void SuperdexDebugger3D::_update_drawing() {
	SuperdexSpace3D *superdex_space = _get_space();
	if (drawing.is_null() || superdex_space == nullptr) {
		return;
	}
	SuperdexDebugDrawing::Settings settings;
	settings.enabled = draw_enabled && is_visible_in_tree();
	settings.line_scale = line_scale;
	settings.force_scale = force_scale;
	settings.mesh_color = is_automatic ? Color(get_tree()->get_debug_collisions_color(), 1.0) : mesh_color;
	const LocalVector<SuperdexContext::DebugFeature> &available = SuperdexContext::get_debug_features();
	for (uint32_t i = 0; i < available.size(); i++) {
		if (features.has(get_feature_id(available[i].name))) {
			settings.features.push_back(i);
		}
	}
	// Doesn't wait for the next step, so that it also works while the simulation is paused.
	superdex_space->run_command([object = drawing, settings](mochi::Scene *p_scene) {
		object->apply_settings(p_scene, settings);
		object->draw(p_scene);
	});
}

void SuperdexDebugger3D::set_paused(bool p_paused) {
	paused = p_paused;
	SuperdexSpace3D *superdex_space = _get_space();
	if (superdex_space != nullptr) {
		superdex_space->set_paused(paused);
	}
}

void SuperdexDebugger3D::step() {
	SuperdexSpace3D *superdex_space = _get_space();
	ERR_FAIL_NULL_MSG(superdex_space, "The simulation can only be stepped while the game runs with Superdex as the 3D physics engine.");
	set_paused(true);
	superdex_space->request_tick();
}

void SuperdexDebugger3D::start_recording(const String &p_path, bool p_all_data) {
	ERR_FAIL_COND_MSG(p_path.is_empty(), "A recording needs a path.");
	SuperdexSpace3D *superdex_space = _get_space();
	ERR_FAIL_NULL_MSG(superdex_space, "The simulation can only be recorded while the game runs with Superdex as the 3D physics engine.");

	Ref<SuperdexRecording> new_recording;
	new_recording.instantiate();
	new_recording->active.set();
	recording = new_recording;
	const String path = ProjectSettings::get_singleton()->globalize_path(p_path);
	superdex_space->run_command([new_recording, path, p_all_data](mochi::Scene *p_scene) {
		mochi::Error error;
		const mochi::experimental::RecordingParams params = p_all_data ? mochi::experimental::RecordingParams::All() : mochi::experimental::RecordingParams();
		mochi::experimental::StartRecording(p_scene, std::string(path.utf8().get_data()), params, error);
		if (!error.IsOK()) {
			new_recording->active.clear();
			ERR_FAIL_MSG(vformat("Superdex failed to record to '%s': %s", path, error.GetDescription()));
		}
	});
}

void SuperdexDebugger3D::stop_recording() {
	if (recording.is_null()) {
		return;
	}
	recording.unref();
	SuperdexSpace3D *superdex_space = _get_space();
	if (superdex_space != nullptr) {
		superdex_space->run_command([](mochi::Scene *p_scene) {
			mochi::Error error;
			mochi::experimental::StopRecording(p_scene, error);
		});
	}
}

bool SuperdexDebugger3D::is_recording() const {
	const Ref<SuperdexRecording> current = recording;
	return current.is_valid() && current->active.is_set();
}

Dictionary SuperdexDebugger3D::get_statistics() const {
	Dictionary result;
	const SuperdexSpace3D *superdex_space = _get_space();
	if (superdex_space != nullptr) {
		const SuperdexSpaceStatistics &statistics = superdex_space->get_statistics();
		result["time_per_tick"] = statistics.tick_time;
		result["solver_time_per_tick"] = statistics.solver_time;
		result["solver_iterations"] = statistics.solver_iterations;
		result["simulated_time"] = statistics.simulated_time;
		result["steps"] = statistics.steps;
		result["skipped_ticks"] = statistics.skipped_ticks;
		result["actors"] = statistics.actors;
		result["constraints"] = statistics.constraints;
	}
	return result;
}

/* Drawing */

void SuperdexDebugger3D::_update_material() {
	if (material.is_valid()) {
		material->set_flag(BaseMaterial3D::FLAG_DISABLE_DEPTH_TEST, draw_on_top);
	}
}

void SuperdexDebugger3D::_update_mesh() {
	if (drawing.is_null()) {
		return;
	}
	const SuperdexDebugDrawing::Lines lines = drawing->get_lines();
	mesh->clear_surfaces();
	if (lines.points.is_empty()) {
		return;
	}
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = lines.points;
	arrays[Mesh::ARRAY_COLOR] = lines.colors;
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_LINES, arrays);
	mesh->surface_set_material(0, material);
}

void SuperdexDebugger3D::set_draw_enabled(bool p_enabled) {
	draw_enabled = p_enabled;
	_update_drawing();
}

void SuperdexDebugger3D::set_draw_on_top(bool p_on_top) {
	draw_on_top = p_on_top;
	_update_material();
}

void SuperdexDebugger3D::set_line_scale(real_t p_scale) {
	line_scale = p_scale;
	_update_drawing();
}

void SuperdexDebugger3D::set_force_scale(real_t p_scale) {
	force_scale = p_scale;
	_update_drawing();
}

void SuperdexDebugger3D::set_mesh_color(const Color &p_color) {
	mesh_color = p_color;
	_update_drawing();
}

void SuperdexDebugger3D::set_feature_enabled(const String &p_feature, bool p_enabled) {
	const PackedStringArray available = get_feature_list();
	ERR_FAIL_COND_MSG(!available.is_empty() && !available.has(p_feature), vformat("Superdex has no debug feature called '%s'.", p_feature));
	if (p_enabled) {
		features.insert(p_feature);
	} else {
		features.erase(p_feature);
	}
	_update_drawing();
}

bool SuperdexDebugger3D::is_feature_enabled(const String &p_feature) const {
	return features.has(p_feature);
}

bool SuperdexDebugger3D::_set(const StringName &p_name, const Variant &p_value) {
	const String name = p_name;
	if (!name.begins_with(FEATURE_PREFIX)) {
		return false;
	}
	set_feature_enabled(name.trim_prefix(FEATURE_PREFIX), p_value);
	return true;
}

bool SuperdexDebugger3D::_get(const StringName &p_name, Variant &r_value) const {
	const String name = p_name;
	if (!name.begins_with(FEATURE_PREFIX)) {
		return false;
	}
	r_value = is_feature_enabled(name.trim_prefix(FEATURE_PREFIX));
	return true;
}

void SuperdexDebugger3D::_get_property_list(List<PropertyInfo> *p_list) const {
	PackedStringArray names = get_feature_list();
	if (names.is_empty()) {
		// Another physics engine is selected. Don't lose what's enabled when the scene is saved.
		for (const String &name : features) {
			names.push_back(name);
		}
		names.sort();
	}
	for (const String &name : names) {
		p_list->push_back(PropertyInfo(Variant::BOOL, FEATURE_PREFIX + name));
	}
}

bool SuperdexDebugger3D::_property_can_revert(const StringName &p_name) const {
	return String(p_name).begins_with(FEATURE_PREFIX);
}

bool SuperdexDebugger3D::_property_get_revert(const StringName &p_name, Variant &r_value) const {
	const String name = p_name;
	if (!name.begins_with(FEATURE_PREFIX)) {
		return false;
	}
	r_value = _is_default_feature(name.trim_prefix(FEATURE_PREFIX));
	return true;
}

/* Node */

PackedStringArray SuperdexDebugger3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (SuperdexContext::get_debug_features().is_empty()) {
		warnings.push_back(RTR("This node only works if Superdex is selected as the 3D physics engine in the project settings."));
	}
	return warnings;
}

void SuperdexDebugger3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_WORLD: {
			_attach();
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			_detach();
		} break;
		case NOTIFICATION_VISIBILITY_CHANGED: {
			if (instance.is_valid()) {
				RS::get_singleton()->instance_set_visible(instance, is_visible_in_tree());
				_update_drawing();
			}
		} break;
	}
}

void SuperdexDebugger3D::_bind_methods() {
	ClassDB::bind_static_method("SuperdexDebugger3D", D_METHOD("get_feature_list"), &SuperdexDebugger3D::get_feature_list);
	ClassDB::bind_static_method("SuperdexDebugger3D", D_METHOD("get_feature_description", "feature"), &SuperdexDebugger3D::get_feature_description);
	ClassDB::bind_method(D_METHOD("set_draw_enabled", "enabled"), &SuperdexDebugger3D::set_draw_enabled);
	ClassDB::bind_method(D_METHOD("is_draw_enabled"), &SuperdexDebugger3D::is_draw_enabled);
	ClassDB::bind_method(D_METHOD("set_draw_on_top", "on_top"), &SuperdexDebugger3D::set_draw_on_top);
	ClassDB::bind_method(D_METHOD("is_draw_on_top"), &SuperdexDebugger3D::is_draw_on_top);
	ClassDB::bind_method(D_METHOD("set_line_scale", "scale"), &SuperdexDebugger3D::set_line_scale);
	ClassDB::bind_method(D_METHOD("get_line_scale"), &SuperdexDebugger3D::get_line_scale);
	ClassDB::bind_method(D_METHOD("set_force_scale", "scale"), &SuperdexDebugger3D::set_force_scale);
	ClassDB::bind_method(D_METHOD("get_force_scale"), &SuperdexDebugger3D::get_force_scale);
	ClassDB::bind_method(D_METHOD("set_mesh_color", "color"), &SuperdexDebugger3D::set_mesh_color);
	ClassDB::bind_method(D_METHOD("get_mesh_color"), &SuperdexDebugger3D::get_mesh_color);
	ClassDB::bind_method(D_METHOD("set_feature_enabled", "feature", "enabled"), &SuperdexDebugger3D::set_feature_enabled);
	ClassDB::bind_method(D_METHOD("is_feature_enabled", "feature"), &SuperdexDebugger3D::is_feature_enabled);
	ClassDB::bind_method(D_METHOD("set_paused", "paused"), &SuperdexDebugger3D::set_paused);
	ClassDB::bind_method(D_METHOD("is_paused"), &SuperdexDebugger3D::is_paused);
	ClassDB::bind_method(D_METHOD("step"), &SuperdexDebugger3D::step);
	ClassDB::bind_method(D_METHOD("start_recording", "path", "all_data"), &SuperdexDebugger3D::start_recording, DEFVAL(false));
	ClassDB::bind_method(D_METHOD("stop_recording"), &SuperdexDebugger3D::stop_recording);
	ClassDB::bind_method(D_METHOD("is_recording"), &SuperdexDebugger3D::is_recording);
	ClassDB::bind_method(D_METHOD("get_statistics"), &SuperdexDebugger3D::get_statistics);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "paused"), "set_paused", "is_paused");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "draw_enabled"), "set_draw_enabled", "is_draw_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "draw_on_top"), "set_draw_on_top", "is_draw_on_top");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "line_scale", PROPERTY_HINT_RANGE, "0.01,10,0.01,or_greater"), "set_line_scale", "get_line_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "force_scale", PROPERTY_HINT_RANGE, "0.001,10,0.001,or_greater,exp,suffix:m/N"), "set_force_scale", "get_force_scale");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "mesh_color"), "set_mesh_color", "get_mesh_color");
}

SuperdexDebugger3D::SuperdexDebugger3D() {
	features.insert("actor_collider");
	features.insert("actor_mesh");
	features.insert("actor_active_contact_positions");
}
