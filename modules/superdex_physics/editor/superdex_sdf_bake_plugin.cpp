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
#include "editor/gui/editor_spin_slider.h"
#include "editor/gui/editor_toaster.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/physics/collision_polygon_3d.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/3d/physics/rigid_body_3d.h"
#include "scene/3d/physics/static_body_3d.h"
#include "scene/gui/label.h"
#include "scene/gui/option_button.h"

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

// In its own file, because it would make the scene much larger.
static Ref<SuperdexSDFShape3D> bake_shape(const PackedVector3Array &p_faces, const String &p_base_path, real_t p_cell_size, real_t p_relative_cell_size) {
	Ref<SuperdexModel> model;
	model.instantiate();
	model->set_relative_cell_size(p_relative_cell_size);
	if (model->create_from_faces(p_faces, p_cell_size) != OK) {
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

void SuperdexSDFBakeControls::_unit_selected(int p_unit) {
	const bool relative = p_unit == UNIT_EDGES;
	size->set_visible(!relative);
	relative_size->set_visible(relative);
}

void SuperdexSDFBakeControls::_bake_pressed() {
	CollisionObject3D *body = ObjectDB::get_instance<CollisionObject3D>(body_id);
	if (body != nullptr && body->is_inside_tree()) {
		_bake(body);
	}
}

void SuperdexSDFBakeControls::_bake(CollisionObject3D *p_body) {
	const real_t cell_size = unit->get_selected() == UNIT_METERS ? size->get_value() : 0.0;
	const real_t relative_cell_size = relative_size->get_value();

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
			job.result = bake_shape(job.faces, scene_path.get_base_dir().path_join(name.validate_filename()), cell_size, relative_cell_size);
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
			model->set_relative_cell_size(relative_cell_size);
			if (model->bake_sdf(cell_size) == OK) {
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
				for (const char *property : { "cell_size", "relative_cell_size", "data" }) {
					undo_redo->add_do_property(baked_models[i].ptr(), property, new_models[i]->get(property));
					undo_redo->add_undo_property(baked_models[i].ptr(), property, baked_models[i]->get(property));
				}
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

SuperdexSDFBakeControls::SuperdexSDFBakeControls(const CollisionObject3D *p_body) {
	body_id = p_body->get_instance_id();

	EditorInspectorActionButton *button = memnew(EditorInspectorActionButton(TTRC("Bake SDF"), SNAME("Bake")));
	button->set_tooltip_text(TTRC("Bakes the signed distance fields (SDFs) of the body's collision shapes, so that this doesn't happen while the game runs.\nBoxes, spheres and world boundaries don't need one. The other shapes are replaced by a SuperdexSDFShape3D, or baked again if they already are one.\nIf the body has no collision shapes, one is created from its meshes."));
	button->connect(SceneStringName(pressed), callable_mp(this, &SuperdexSDFBakeControls::_bake_pressed));
	add_child(button);

	const auto add_row = [this](const String &p_name) {
		HBoxContainer *row = memnew(HBoxContainer);
		row->set_tooltip_text(TTRC("The size of the SDF's cells. Smaller cells are more accurate, but take longer to bake and to load.\nIt's either relative to the average length of the mesh's edges or in meters."));
		add_child(row);
		Label *label = memnew(Label(p_name));
		label->set_h_size_flags(SIZE_EXPAND_FILL);
		label->set_clip_text(true);
		row->add_child(label);
		return row;
	};
	HBoxContainer *size_row = add_row(TTRC("SDF Cell Size"));

	relative_size = memnew(EditorSpinSlider);
	relative_size->set_min(0.05);
	relative_size->set_max(2.0);
	relative_size->set_step(0.01);
	relative_size->set_value(SuperdexModel::DEFAULT_RELATIVE_CELL_SIZE);
	size = memnew(EditorSpinSlider);
	size->set_min(0.0001);
	size->set_max(1.0);
	size->set_step(0.0001);
	size->set_value(0.01);
	for (EditorSpinSlider *slider : { relative_size, size }) {
		slider->set_allow_greater(true);
		slider->set_h_size_flags(SIZE_EXPAND_FILL);
		slider->set_accessibility_name(TTRC("SDF Cell Size"));
		size_row->add_child(slider);
	}
	unit = memnew(OptionButton);
	unit->add_item(TTRC("x Mean Edge"), UNIT_EDGES);
	unit->add_item(TTRC("Meters"), UNIT_METERS);
	unit->set_accessibility_name(TTRC("SDF Cell Unit"));
	unit->connect(SceneStringName(item_selected), callable_mp(this, &SuperdexSDFBakeControls::_unit_selected));
	unit->set_h_size_flags(SIZE_EXPAND_FILL);
	unit->set_clip_text(true);
	add_row(TTRC("SDF Cell Unit"))->add_child(unit);

	// Start with what was used before.
	for (int i = 0; i < p_body->get_child_count(); i++) {
		const CollisionShape3D *node = Object::cast_to<CollisionShape3D>(p_body->get_child(i));
		const Ref<SuperdexModel> model = node != nullptr ? get_baked_model(node) : Ref<SuperdexModel>();
		if (model.is_valid()) {
			relative_size->set_value(model->get_relative_cell_size());
			if (model->get_cell_size() > 0.0) {
				size->set_value(model->get_cell_size());
				unit->select(UNIT_METERS);
			}
			break;
		}
	}
	_unit_selected(unit->get_selected());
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
