/**************************************************************************/
/*  superdex_sdf_bake_plugin.cpp                                          */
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

#include "superdex_sdf_bake_plugin.h"

#include "../resources/superdex_sdf_shape_3d.h"
#include "../superdex_physics_server_3d.h"

#include "core/io/file_access.h"
#include "core/io/resource_saver.h"
#include "core/object/callable_mp.h"
#include "editor/editor_node.h"
#include "editor/editor_undo_redo_manager.h"
#include "editor/file_system/editor_file_system.h"
#include "editor/gui/editor_toaster.h"
#include "editor/inspector/editor_properties.h"
#include "editor/inspector/editor_properties_vector.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/physics/collision_polygon_3d.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/3d/physics/rigid_body_3d.h"
#include "scene/3d/physics/static_body_3d.h"

static bool is_uniform(const Vector3 &p_scale) {
	const Vector3 scale = p_scale.abs();
	return Math::is_equal_approx(scale.x, scale.y) && Math::is_equal_approx(scale.y, scale.z);
}

static bool can_edit(const Node *p_node, const Node *p_scene) {
	return p_node == p_scene || p_node->get_owner() == p_scene || (p_node->get_owner() != nullptr && p_scene->is_editable_instance(p_node->get_owner()));
}

// The triangles of all meshes that belong to the body, relative to it.
static void find_mesh_faces(const Node *p_node, const Transform3D &p_to_body, PackedVector3Array &r_faces) {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		const Node *child = p_node->get_child(i);
		if (Object::cast_to<CollisionObject3D>(child) != nullptr) {
			continue;
		}
		const MeshInstance3D *instance = Object::cast_to<MeshInstance3D>(child);
		if (instance != nullptr && instance->get_mesh().is_valid()) {
			const Transform3D transform = p_to_body * instance->get_global_transform();
			const bool flipped = transform.basis.determinant() < 0.0;
			for (const Face3 &face : instance->get_mesh()->get_faces()) {
				r_faces.push_back(transform.xform(face.vertex[0]));
				r_faces.push_back(transform.xform(face.vertex[flipped ? 2 : 1]));
				r_faces.push_back(transform.xform(face.vertex[flipped ? 1 : 2]));
			}
		}
		find_mesh_faces(child, p_to_body, r_faces);
	}
}

static constexpr const char *SETTINGS[] = { "sdf_resolution_mode", "sdf_resolution_delta", "sdf_boundary_padding", "sdf_min_grid_resolution" };

static void copy_settings(const Ref<SuperdexModel> &p_from, const Ref<SuperdexModel> &p_to) {
	for (const char *property : SETTINGS) {
		p_to->set(property, p_from->get(property));
	}
}

// In its own file, because it would make the scene much larger.
static Ref<SuperdexSDFShape3D> bake_shape(const PackedVector3Array &p_faces, const String &p_base_path, const Ref<SuperdexModel> &p_settings) {
	Ref<SuperdexModel> model;
	model.instantiate();
	copy_settings(p_settings, model);
	if (model->create_from_faces(p_faces) != OK) {
		return Ref<SuperdexSDFShape3D>();
	}
	String path = p_base_path + ".sdmodel";
	for (int i = 2; FileAccess::exists(path); i++) {
		path = vformat("%s_%d.sdmodel", p_base_path, i);
	}
	const Error error = ResourceSaver::save(model, path, ResourceSaver::FLAG_COMPRESS);
	ERR_FAIL_COND_V_MSG(error != OK, Ref<SuperdexSDFShape3D>(), vformat("Failed to save '%s'.", path));
	model->set_path(path);
	EditorFileSystem::get_singleton()->update_file(path);

	Ref<SuperdexSDFShape3D> shape;
	shape.instantiate();
	shape->set_model(model);
	return shape;
}

// The model of a shape that has been baked before. Imported ones would lose their changes.
static Ref<SuperdexModel> get_baked_model(const CollisionShape3D *p_node) {
	const Ref<SuperdexSDFShape3D> shape = p_node->get_shape();
	if (shape.is_null() || shape->get_model().is_null() || SuperdexModel::needs_baking(shape, p_node->get_transform().basis.get_scale())) {
		return Ref<SuperdexModel>();
	}
	const Ref<SuperdexModel> model = shape->get_model();
	return model->has_sdf() && !FileAccess::exists(model->get_path().get_slice("::", 0) + ".import") ? model : Ref<SuperdexModel>();
}

void SuperdexSDFBakeControls::_bake_pressed() {
	CollisionObject3D *body = ObjectDB::get_instance<CollisionObject3D>(body_id);
	if (body != nullptr && body->is_inside_tree()) {
		_bake(body);
	}
}

void SuperdexSDFBakeControls::_bake(CollisionObject3D *p_body) {
	Node *scene = EditorNode::get_singleton()->get_edited_scene();
	if (scene == nullptr || !can_edit(p_body, scene)) {
		return;
	}
	const String scene_path = scene->get_scene_file_path();
	if (scene_path.is_empty()) {
		EditorNode::get_singleton()->show_warning(TTR("Save the scene first. The baked SDFs are saved next to it."));
		return;
	}

	struct Job {
		LocalVector<CollisionShape3D *> nodes;
		Ref<Shape3D> source;
		// Only if it differs between the axes, because the SDF has to include it then.
		Vector3 scale = Vector3(1, 1, 1);
		PackedVector3Array faces;
		Ref<SuperdexSDFShape3D> result;
	};
	LocalVector<Job> jobs;
	LocalVector<Ref<SuperdexModel>> baked_models;
	bool has_shapes = false;
	int locked = 0;
	for (int i = 0; i < p_body->get_child_count(); i++) {
		has_shapes |= Object::cast_to<CollisionPolygon3D>(p_body->get_child(i)) != nullptr;
		CollisionShape3D *node = Object::cast_to<CollisionShape3D>(p_body->get_child(i));
		if (node == nullptr || node->get_shape().is_null()) {
			continue;
		}
		has_shapes = true;
		Vector3 scale = node->get_transform().basis.get_scale();
		const Ref<SuperdexModel> baked_model = get_baked_model(node);
		if (baked_model.is_null() && !SuperdexModel::needs_baking(node->get_shape(), scale)) {
			continue;
		}
		if (!can_edit(node, scene)) {
			locked++;
			continue;
		}
		if (baked_model.is_valid()) {
			if (!baked_models.has(baked_model)) {
				baked_models.push_back(baked_model);
			}
			continue;
		}
		if (is_uniform(scale)) {
			scale = Vector3(1, 1, 1);
		}
		Job *job = nullptr;
		for (Job &other : jobs) {
			if (other.source == node->get_shape() && other.scale.is_equal_approx(scale)) {
				job = &other;
			}
		}
		if (job == nullptr) {
			jobs.push_back(Job());
			job = &jobs[jobs.size() - 1];
			job->source = node->get_shape();
			job->scale = scale;
			job->faces = SuperdexModel::get_shape_faces(node->get_shape(), scale);
		}
		job->nodes.push_back(node);
	}
	if (!has_shapes) {
		Job job;
		find_mesh_faces(p_body, p_body->get_global_transform().affine_inverse(), job.faces);
		if (job.faces.is_empty()) {
			EditorToaster::get_singleton()->popup_str(TTR("There is nothing to bake. Add a collision shape or a mesh to the body first."), EditorToaster::SEVERITY_WARNING);
			return;
		}
		jobs.push_back(job);
	}

	int baked = 0;
	int failed = 0;
	LocalVector<Ref<SuperdexModel>> new_models;
	if (!jobs.is_empty() || !baked_models.is_empty()) {
		EditorProgress progress("superdex_bake_sdf", TTR("Baking SDFs"), jobs.size() + baked_models.size());
		for (uint32_t i = 0; i < jobs.size(); i++) {
			Job &job = jobs[i];
			String name = scene_path.get_file().get_basename() + "_" + String(p_body->get_name());
			if (jobs.size() > 1) {
				name += "_" + String(job.nodes[0]->get_name());
			}
			progress.step(name, i);
			job.result = bake_shape(job.faces, scene_path.get_base_dir().path_join(name.validate_filename()), settings);
			if (job.result.is_valid()) {
				baked++;
			} else {
				failed++;
			}
		}
		for (uint32_t i = 0; i < baked_models.size(); i++) {
			progress.step(baked_models[i]->get_path().get_file(), jobs.size() + i);
			Ref<SuperdexModel> model;
			model.instantiate();
			model->set_data(baked_models[i]->get_data());
			copy_settings(settings, model);
			if (model->bake_sdf() == OK) {
				baked++;
			} else {
				failed++;
				model.unref();
			}
			new_models.push_back(model);
		}
	}

	if (baked > 0) {
		EditorUndoRedoManager *undo_redo = EditorUndoRedoManager::get_singleton();
		undo_redo->create_action(TTR("Bake SDFs"), UndoRedo::MERGE_DISABLE, p_body);
		for (const Job &job : jobs) {
			if (job.result.is_null()) {
				continue;
			}
			if (job.nodes.is_empty()) {
				CollisionShape3D *node = memnew(CollisionShape3D);
				node->set_name("CollisionShape3D");
				node->set_shape(job.result);
				undo_redo->add_do_method(p_body, "add_child", node, true);
				undo_redo->add_do_method(node, "set_owner", scene);
				undo_redo->add_do_reference(node);
				undo_redo->add_undo_method(p_body, "remove_child", node);
			}
			for (CollisionShape3D *node : job.nodes) {
				undo_redo->add_do_property(node, "shape", job.result);
				undo_redo->add_undo_property(node, "shape", job.source);
				if (job.scale != Vector3(1, 1, 1)) {
					const Transform3D transform = node->get_transform();
					undo_redo->add_do_property(node, "transform", Transform3D(Basis(transform.basis.get_rotation_quaternion()), transform.origin));
					undo_redo->add_undo_property(node, "transform", transform);
				}
			}
		}
		// The files are saved together with the scene.
		for (uint32_t i = 0; i < baked_models.size(); i++) {
			if (new_models[i].is_valid()) {
				const auto change = [&](const char *p_property) {
					undo_redo->add_do_property(baked_models[i].ptr(), p_property, new_models[i]->get(p_property));
					undo_redo->add_undo_property(baked_models[i].ptr(), p_property, baked_models[i]->get(p_property));
				};
				for (const char *property : SETTINGS) {
					change(property);
				}
				change("data");
			}
		}
		undo_redo->commit_action();
	}

	EditorToaster *toaster = EditorToaster::get_singleton();
	if (baked > 0) {
		toaster->popup_str(vformat(TTRN("Baked %d SDF.", "Baked %d SDFs.", baked), baked));
	} else if (failed == 0 && locked == 0) {
		toaster->popup_str(TTR("There is nothing to bake. The collision shapes don't need an SDF, or it was imported."));
	}
	if (failed > 0) {
		toaster->popup_str(TTR("Some SDFs couldn't be baked. See the output for details."), EditorToaster::SEVERITY_ERROR);
	}
	if (locked > 0) {
		toaster->popup_str(TTR("Some collision shapes belong to another scene. Bake them there, or enable Editable Children."), EditorToaster::SEVERITY_WARNING);
	}
}

void SuperdexSDFBakeControls::_add_editor(EditorProperty *p_editor, const StringName &p_property, const String &p_label) {
	p_editor->set_object_and_property(settings.ptr(), p_property);
	p_editor->set_label(p_label);
	p_editor->set_doc_path("class_property|SuperdexModel|" + p_property);
	p_editor->set_h_size_flags(SIZE_EXPAND_FILL);
	p_editor->connect("property_changed", callable_mp(this, &SuperdexSDFBakeControls::_setting_changed));
	add_child(p_editor);
	editors.push_back(p_editor);
}

void SuperdexSDFBakeControls::_update_editors() {
	EditorPropertyRangeHint delta_hint;
	delta_hint.min = 0.0001;
	delta_hint.max = 2.0;
	delta_hint.step = 0.0001;
	if (settings->get_sdf_resolution_mode() == SuperdexModel::SDF_RESOLUTION_EXPLICIT) {
		delta_hint.suffix = " m";
	}
	delta_editor->setup(delta_hint, true);
	for (EditorProperty *editor : editors) {
		editor->update_property();
		editor->update_editor_property_status();
	}
}

void SuperdexSDFBakeControls::_setting_changed(const StringName &p_property, const Variant &p_value, const StringName &p_field, bool p_changing) {
	deltas[settings->get_sdf_resolution_mode()] = settings->get_sdf_resolution_delta();
	settings->set(p_property, p_value);
	if (p_property == SNAME("sdf_resolution_mode")) {
		settings->set_sdf_resolution_delta(deltas[settings->get_sdf_resolution_mode()]);
	}
	_update_editors();
}

SuperdexSDFBakeControls::SuperdexSDFBakeControls(const CollisionObject3D *p_body) {
	body_id = p_body->get_instance_id();
	settings.instantiate();
	for (int i = 0; i < SuperdexModel::SDF_RESOLUTION_MAX; i++) {
		deltas[i] = SuperdexModel::get_default_sdf_resolution_delta((SuperdexModel::SDFResolutionMode)i);
	}
	// Start with what was used before.
	for (int i = 0; i < p_body->get_child_count(); i++) {
		const CollisionShape3D *node = Object::cast_to<CollisionShape3D>(p_body->get_child(i));
		const Ref<SuperdexModel> model = node != nullptr ? get_baked_model(node) : Ref<SuperdexModel>();
		if (model.is_valid()) {
			copy_settings(model, settings);
			break;
		}
	}

	EditorInspectorActionButton *button = memnew(EditorInspectorActionButton(TTRC("Bake SDF"), SNAME("Bake")));
	button->set_tooltip_text(TTRC("Bakes the signed distance fields (SDFs) of the body's collision shapes, so that this doesn't happen while the game runs.\nBoxes, spheres and world boundaries don't need one. The other shapes are replaced by a SuperdexSDFShape3D, or baked again if they already are one.\nIf the body has no collision shapes, one is created from its meshes."));
	button->connect(SceneStringName(pressed), callable_mp(this, &SuperdexSDFBakeControls::_bake_pressed));
	add_child(button);

	const auto create_editor = [this](Variant::Type p_type, const String &p_property, PropertyHint p_hint, const String &p_hint_string) {
		return EditorInspector::instantiate_property_editor(settings.ptr(), p_type, p_property, p_hint, p_hint_string, PROPERTY_USAGE_DEFAULT);
	};
	_add_editor(create_editor(Variant::INT, "sdf_resolution_mode", PROPERTY_HINT_ENUM, SuperdexModel::SDF_RESOLUTION_MODE_HINT), "sdf_resolution_mode", TTRC("Resolution Mode"));
	// Has a button to change all axes together, which isn't available for ranges.
	delta_editor = memnew(EditorPropertyVector3);
	_add_editor(delta_editor, "sdf_resolution_delta", TTRC("Resolution Delta"));
	_add_editor(create_editor(Variant::FLOAT, "sdf_boundary_padding", PROPERTY_HINT_RANGE, SuperdexModel::SDF_BOUNDARY_PADDING_HINT), "sdf_boundary_padding", TTRC("Boundary Padding"));
	_add_editor(create_editor(Variant::VECTOR3I, "sdf_min_grid_resolution", PROPERTY_HINT_RANGE, SuperdexModel::SDF_MIN_GRID_RESOLUTION_HINT), "sdf_min_grid_resolution", TTRC("Min Grid Resolution"));
	_update_editors();
}

bool EditorInspectorPluginSuperdexSDF::can_handle(Object *p_object) {
	// Areas and characters don't use SDFs.
	return SuperdexPhysicsServer3D::get_singleton() != nullptr && (Object::cast_to<RigidBody3D>(p_object) != nullptr || Object::cast_to<StaticBody3D>(p_object) != nullptr);
}

void EditorInspectorPluginSuperdexSDF::parse_begin(Object *p_object) {
	add_custom_control(memnew(SuperdexSDFBakeControls(Object::cast_to<CollisionObject3D>(p_object))));
}

SuperdexSDFBakePlugin::SuperdexSDFBakePlugin() {
	Ref<EditorInspectorPluginSuperdexSDF> plugin;
	plugin.instantiate();
	add_inspector_plugin(plugin);
}
