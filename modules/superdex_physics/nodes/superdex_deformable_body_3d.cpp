/**************************************************************************/
/*  superdex_deformable_body_3d.cpp                                       */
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

#include "superdex_deformable_body_3d.h"

#include "../misc/superdex_model_utils.h"
#include "../superdex_physics_server_3d.h"
#include "superdex_debugger_3d.h"

#include "core/config/engine.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/physics/collision_object_3d.h"
#include "scene/3d/physics/soft_body_3d.h"
#include "scene/resources/3d/world_3d.h"
#include "scene/resources/surface_tool.h"

#define SET_AND_REBUILD(m_member, m_value, m_condition) \
	ERR_FAIL_COND(!(m_condition)); \
	if (m_member == m_value) { \
		return; \
	} \
	m_member = m_value; \
	settings_changed();

static PackedVector3Array get_model_points(const Ref<SuperdexModel> &p_model) {
	PackedVector3Array points;
	mochi::ModelData data;
	if (p_model.is_valid() && !p_model->get_data().is_empty() && SuperdexModelUtils::load(p_model->get_data(), data) && data.mesh.has_value()) {
		for (size_t i = 0; i + 2 < data.mesh->coordinates.size(); i += 3) {
			points.push_back(Vector3(data.mesh->coordinates[i], data.mesh->coordinates[i + 1], data.mesh->coordinates[i + 2]));
		}
	}
	return points;
}

static SuperdexDeformableBuilder::Surface weld_mesh(const Ref<Mesh> &p_mesh) {
	PackedVector3Array vertices;
	for (const Face3 &face : p_mesh->get_faces()) {
		for (const Vector3 &vertex : face.vertex) {
			vertices.push_back(vertex);
		}
	}
	return SuperdexDeformableBuilder::weld(vertices, PackedInt32Array());
}

/* Simulation */

Ref<SuperdexActorGroup> SuperdexDeformableBody3D::_create_group(Transform3D &r_transform, real_t &r_scale) {
	const Transform3D transform = get_global_transform();
	const Vector3 scale = transform.basis.get_scale().abs();
	if (!Math::is_equal_approx(scale.x, scale.y) || !Math::is_equal_approx(scale.y, scale.z)) {
		WARN_PRINT(vformat("'%s' has a different scale along each axis, which Superdex doesn't support. The first one is used for all.", get_name()));
	}
	r_transform = transform.orthonormalized();
	r_scale = scale.x;
	const SuperdexActorGroup::Builder builder = create_builder(r_transform, r_scale);
	return builder ? Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(builder))) : Ref<SuperdexActorGroup>();
}

void SuperdexDeformableBody3D::_create() {
	created = true;
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() == nullptr) {
		WARN_PRINT_ONCE("Deformable Superdex nodes only move if Superdex is selected as the 3D physics engine in the project settings.");
		return;
	}
	if (preview_queued) {
		_update_preview();
	}
	Transform3D transform;
	real_t scale;
	const Ref<SuperdexActorGroup> new_group = _create_group(transform, scale);
	if (new_group.is_null()) {
		return;
	}
	new_group->set_updated_callback(callable_mp(this, &SuperdexDeformableBody3D::_update_actor));
	new_group->set_colliders({ get_instance_id() });
	new_group->enable_contact_filter();
	new_group->set_contact_filter(filter);
	initial_pins_known = false;
	const int point_count = get_point_positions().size();
	bind_actor(new_group, 0, scale);
	for (const int point : initial_pins) {
		ERR_CONTINUE_MSG(point < 0 || point >= point_count, vformat("'%s' has no point %d to pin.", get_name(), point));
		group->pin_point_in_place(0, point);
	}

	space = get_world_3d()->get_space();
	SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
	ERR_FAIL_NULL(superdex_space);
	superdex_space->add_object(group);
	SuperdexDebugger3D::show_collisions(this);
}

void SuperdexDeformableBody3D::_destroy() {
	created = false;
	if (group.is_null()) {
		return;
	}
	group->set_updated_callback(Callable());
	if (SuperdexPhysicsServer3D::get_singleton() != nullptr) {
		SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
		if (superdex_space != nullptr) {
			superdex_space->remove_object(group);
		}
	}
	unbind_actor();
}

void SuperdexDeformableBody3D::_update_actor() {
	if (is_inside_tree() && is_active() && group->get_actor_count() == 1) {
		update_state(group->get_state(0));
		update_contacts();
	}
}

void SuperdexDeformableBody3D::update_state(const SuperdexActorGroup::ActorState &p_state) {
	SuperdexDeformable3D::update_state(p_state);
	if (!initial_pins_known) {
		// They were pinned wherever the simulation created them.
		initial_pins_known = true;
		for (const int point : initial_pins) {
			if (point >= 0 && point < get_point_count() && !is_point_pinned(point)) {
				remember_pin(point, get_point_position(point));
			}
		}
	}
}

void SuperdexDeformableBody3D::reset() {
	ERR_FAIL_COND_MSG(group.is_null(), "Deformable Superdex nodes can only be reset in the scene tree while the game runs.");
	_destroy();
	_create();
}

void SuperdexDeformableBody3D::shape_changed() {
	rest_points_known = false;
	if (created && !Engine::get_singleton()->is_editor_hint()) {
		_destroy();
		_create();
	}
	if (!preview_queued) {
		preview_queued = true;
		callable_mp(this, &SuperdexDeformableBody3D::_update_preview).call_deferred();
	}
	update_configuration_warnings();
}

void SuperdexDeformableBody3D::settings_changed() {
	if (group.is_valid()) {
		// The scale can't change, or it wouldn't fit to its current shape anymore.
		const SuperdexActorGroup::Builder builder = create_builder(get_global_transform().orthonormalized(), actor_scale);
		if (builder) {
			group->rebuild_actors(builder, true);
		}
	}
}

void SuperdexDeformableBody3D::_update_preview() {
	if (!preview_queued) {
		return;
	}
	preview_queued = false;
	const Ref<Mesh> mesh = create_preview();
	// Other meshes replace it.
	bool has_mesh = mesh.is_null();
	for (int i = 0; i < get_child_count(false) && !has_mesh; i++) {
		has_mesh = Object::cast_to<MeshInstance3D>(get_child(i, false)) != nullptr;
	}
	if (preview != nullptr) {
		// The one that's being deformed belongs to the previous shape.
		remove_child(preview);
		preview->queue_free();
		preview = nullptr;
	}
	if (!has_mesh) {
		preview = memnew(MeshInstance3D);
		preview->set_mesh(mesh);
		add_child(preview, false, INTERNAL_MODE_BACK);
	}
}

void SuperdexDeformableBody3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
		case NOTIFICATION_ENTER_WORLD: {
			// The child nodes have to be there already.
			if (is_ready() && is_inside_world() && !created) {
				if (preview == nullptr) {
					preview_queued = true;
				}
				_update_preview();
				_create();
			}
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			_destroy();
		} break;
	}
}

void SuperdexDeformableBody3D::_validate_property(PropertyInfo &p_property) const {
	if (p_property.name == "actor_path") {
		// There's no prefab.
		p_property.usage = PROPERTY_USAGE_NONE;
	}
}

/* Settings */

void SuperdexDeformableBody3D::apply_settings(SuperdexDeformableSettings &r_settings) const {
	r_settings.name = get_name();
	r_settings.friction = friction;
	r_settings.damping = damping;
	r_settings.internal_damping = internal_damping;
	r_settings.has_gravity = affected_by_gravity;
	r_settings.thickness = contact_margin;
	r_settings.self_collision = self_collision;
}

void SuperdexDeformableBody3D::set_collision_layer(uint32_t p_layer) {
	filter.layer = p_layer;
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexDeformableBody3D::set_collision_mask(uint32_t p_mask) {
	filter.mask = p_mask;
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

static RID get_collider_rid(const Node *p_node) {
	if (const CollisionObject3D *object = Object::cast_to<CollisionObject3D>(p_node)) {
		return object->get_rid();
	}
	if (const SoftBody3D *soft_body = Object::cast_to<SoftBody3D>(p_node)) {
		return soft_body->get_physics_rid();
	}
	return RID();
}

void SuperdexDeformableBody3D::add_collision_exception_with(Node *p_node) {
	ERR_FAIL_NULL(p_node);
	const RID rid = get_collider_rid(p_node);
	ERR_FAIL_COND_MSG(rid.is_null(), "Collision exceptions only work with physics bodies and soft bodies.");
	filter.exceptions.insert(rid);
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexDeformableBody3D::remove_collision_exception_with(Node *p_node) {
	ERR_FAIL_NULL(p_node);
	filter.exceptions.erase(get_collider_rid(p_node));
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexDeformableBody3D::set_friction(real_t p_friction) {
	SET_AND_REBUILD(friction, p_friction, p_friction >= 0.0);
}

void SuperdexDeformableBody3D::set_damping(real_t p_damping) {
	SET_AND_REBUILD(damping, p_damping, p_damping >= 0.0);
}

void SuperdexDeformableBody3D::set_internal_damping(real_t p_damping) {
	SET_AND_REBUILD(internal_damping, p_damping, p_damping >= 0.0);
}

void SuperdexDeformableBody3D::set_contact_margin(real_t p_margin) {
	SET_AND_REBUILD(contact_margin, p_margin, p_margin >= 0.0);
}

void SuperdexDeformableBody3D::set_affected_by_gravity(bool p_enabled) {
	SET_AND_REBUILD(affected_by_gravity, p_enabled, true);
}

void SuperdexDeformableBody3D::set_self_collision_enabled(bool p_enabled) {
	SET_AND_REBUILD(self_collision, p_enabled, true);
}

void SuperdexDeformableBody3D::set_initial_pins(const PackedInt32Array &p_points) {
	// These only matter when it gets created, everything else can be pinned separately.
	initial_pins = p_points;
}

PackedVector3Array SuperdexDeformableBody3D::get_point_positions() const {
	if (is_active()) {
		return SuperdexDeformable3D::get_point_positions();
	}
	if (!rest_points_known) {
		rest_points_known = true;
		rest_points = create_rest_points();
	}
	return (is_inside_tree() ? get_global_transform() : get_transform()).xform(rest_points);
}

void SuperdexDeformableBody3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &SuperdexDeformableBody3D::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &SuperdexDeformableBody3D::get_collision_layer);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "mask"), &SuperdexDeformableBody3D::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &SuperdexDeformableBody3D::get_collision_mask);
	ClassDB::bind_method(D_METHOD("add_collision_exception_with", "node"), &SuperdexDeformableBody3D::add_collision_exception_with);
	ClassDB::bind_method(D_METHOD("remove_collision_exception_with", "node"), &SuperdexDeformableBody3D::remove_collision_exception_with);
	ClassDB::bind_method(D_METHOD("set_friction", "friction"), &SuperdexDeformableBody3D::set_friction);
	ClassDB::bind_method(D_METHOD("get_friction"), &SuperdexDeformableBody3D::get_friction);
	ClassDB::bind_method(D_METHOD("set_damping", "damping"), &SuperdexDeformableBody3D::set_damping);
	ClassDB::bind_method(D_METHOD("get_damping"), &SuperdexDeformableBody3D::get_damping);
	ClassDB::bind_method(D_METHOD("set_internal_damping", "damping"), &SuperdexDeformableBody3D::set_internal_damping);
	ClassDB::bind_method(D_METHOD("get_internal_damping"), &SuperdexDeformableBody3D::get_internal_damping);
	ClassDB::bind_method(D_METHOD("set_contact_margin", "margin"), &SuperdexDeformableBody3D::set_contact_margin);
	ClassDB::bind_method(D_METHOD("get_contact_margin"), &SuperdexDeformableBody3D::get_contact_margin);
	ClassDB::bind_method(D_METHOD("set_affected_by_gravity", "enabled"), &SuperdexDeformableBody3D::set_affected_by_gravity);
	ClassDB::bind_method(D_METHOD("is_affected_by_gravity"), &SuperdexDeformableBody3D::is_affected_by_gravity);
	ClassDB::bind_method(D_METHOD("set_self_collision_enabled", "enabled"), &SuperdexDeformableBody3D::set_self_collision_enabled);
	ClassDB::bind_method(D_METHOD("is_self_collision_enabled"), &SuperdexDeformableBody3D::is_self_collision_enabled);
	ClassDB::bind_method(D_METHOD("set_initial_pins", "points"), &SuperdexDeformableBody3D::set_initial_pins);
	ClassDB::bind_method(D_METHOD("get_initial_pins"), &SuperdexDeformableBody3D::get_initial_pins);
	ClassDB::bind_method(D_METHOD("reset"), &SuperdexDeformableBody3D::reset);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "friction", PROPERTY_HINT_RANGE, "0,2,0.01,or_greater"), "set_friction", "get_friction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damping", PROPERTY_HINT_RANGE, "0,10,0.001,or_greater,suffix:1/s"), "set_damping", "get_damping");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "internal_damping", PROPERTY_HINT_RANGE, "0,1,0.0001,or_greater,exp,suffix:s"), "set_internal_damping", "get_internal_damping");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "affected_by_gravity"), "set_affected_by_gravity", "is_affected_by_gravity");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "initial_pins"), "set_initial_pins", "get_initial_pins");
	ADD_GROUP("Collision", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_layer", "get_collision_layer");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_mask", "get_collision_mask");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "contact_margin", PROPERTY_HINT_RANGE, "0,0.1,0.0001,or_greater,suffix:m"), "set_contact_margin", "get_contact_margin");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "self_collision"), "set_self_collision_enabled", "is_self_collision_enabled");
}

/* Shells */

SuperdexActorGroup::Builder SuperdexShell3D::create_builder(const Transform3D &p_transform, real_t p_scale) const {
	SuperdexShellSettings settings;
	apply_settings(settings);
	settings.density = density;
	settings.stretch_stiffness = stretch_stiffness;
	settings.poisson_ratio = poisson_ratio;
	settings.bend_stiffness = bend_stiffness;
	if (model.is_valid() && !model->get_data().is_empty()) {
		ERR_FAIL_COND_V_MSG(model->get_element_type() != SuperdexModel::ELEMENT_TRIANGLES, nullptr, vformat("The model of '%s' isn't made of triangles.", get_name()));
		return SuperdexDeformableBuilder::build_shell(model->get_data(), p_transform, p_scale, settings);
	}
	if (mesh.is_null()) {
		return nullptr;
	}
	SuperdexDeformableBuilder::Surface surface = weld_mesh(mesh);
	ERR_FAIL_COND_V_MSG(surface.indices.is_empty(), nullptr, vformat("The mesh of '%s' has no triangles.", get_name()));
	for (Vector3 &vertex : surface.vertices) {
		vertex *= p_scale;
	}
	return SuperdexDeformableBuilder::build_shell(surface, PackedVector3Array(), p_transform, settings);
}

PackedVector3Array SuperdexShell3D::create_rest_points() const {
	if (model.is_valid() && !model->get_data().is_empty()) {
		return get_model_points(model);
	}
	return mesh.is_valid() ? weld_mesh(mesh).vertices : PackedVector3Array();
}

Ref<Mesh> SuperdexShell3D::create_preview() const {
	if (model.is_valid() && !model->get_data().is_empty()) {
		return model->create_mesh(get_own_material());
	}
	return mesh;
}

void SuperdexShell3D::set_mesh(const Ref<Mesh> &p_mesh) {
	if (mesh == p_mesh) {
		return;
	}
	if (mesh.is_valid()) {
		mesh->disconnect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexShell3D::shape_changed));
	}
	mesh = p_mesh;
	if (mesh.is_valid()) {
		mesh->connect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexShell3D::shape_changed));
	}
	shape_changed();
}

void SuperdexShell3D::set_model(const Ref<SuperdexModel> &p_model) {
	if (model != p_model) {
		model = p_model;
		shape_changed();
	}
}

void SuperdexShell3D::set_density(real_t p_density) {
	SET_AND_REBUILD(density, p_density, p_density > 0.0);
}

void SuperdexShell3D::set_stretch_stiffness(real_t p_stiffness) {
	SET_AND_REBUILD(stretch_stiffness, p_stiffness, p_stiffness > 0.0);
}

void SuperdexShell3D::set_poisson_ratio(real_t p_ratio) {
	SET_AND_REBUILD(poisson_ratio, p_ratio, p_ratio >= 0.0 && p_ratio < 0.5);
}

void SuperdexShell3D::set_bend_stiffness(real_t p_stiffness) {
	SET_AND_REBUILD(bend_stiffness, p_stiffness, p_stiffness >= 0.0);
}

PackedStringArray SuperdexShell3D::get_configuration_warnings() const {
	PackedStringArray warnings = SuperdexDeformableBody3D::get_configuration_warnings();
	if (mesh.is_null() && (model.is_null() || model->get_data().is_empty())) {
		warnings.push_back(RTR("A mesh or a model made of triangles is needed."));
	} else if (model.is_valid() && !model->get_data().is_empty() && model->get_element_type() != SuperdexModel::ELEMENT_TRIANGLES) {
		warnings.push_back(RTR("The model has to be made of triangles."));
	}
	return warnings;
}

void SuperdexShell3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_mesh", "mesh"), &SuperdexShell3D::set_mesh);
	ClassDB::bind_method(D_METHOD("get_mesh"), &SuperdexShell3D::get_mesh);
	ClassDB::bind_method(D_METHOD("set_model", "model"), &SuperdexShell3D::set_model);
	ClassDB::bind_method(D_METHOD("get_model"), &SuperdexShell3D::get_model);
	ClassDB::bind_method(D_METHOD("set_density", "density"), &SuperdexShell3D::set_density);
	ClassDB::bind_method(D_METHOD("get_density"), &SuperdexShell3D::get_density);
	ClassDB::bind_method(D_METHOD("set_stretch_stiffness", "stiffness"), &SuperdexShell3D::set_stretch_stiffness);
	ClassDB::bind_method(D_METHOD("get_stretch_stiffness"), &SuperdexShell3D::get_stretch_stiffness);
	ClassDB::bind_method(D_METHOD("set_poisson_ratio", "ratio"), &SuperdexShell3D::set_poisson_ratio);
	ClassDB::bind_method(D_METHOD("get_poisson_ratio"), &SuperdexShell3D::get_poisson_ratio);
	ClassDB::bind_method(D_METHOD("set_bend_stiffness", "stiffness"), &SuperdexShell3D::set_bend_stiffness);
	ClassDB::bind_method(D_METHOD("get_bend_stiffness"), &SuperdexShell3D::get_bend_stiffness);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, Mesh::get_class_static()), "set_mesh", "get_mesh");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "model", PROPERTY_HINT_RESOURCE_TYPE, SuperdexModel::get_class_static()), "set_model", "get_model");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "density", PROPERTY_HINT_RANGE, "0.001,10,0.001,or_greater,exp,suffix:kg/m\u00B2"), "set_density", "get_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "stretch_stiffness", PROPERTY_HINT_RANGE, "1,100000,0.1,or_greater,exp,suffix:N/m"), "set_stretch_stiffness", "get_stretch_stiffness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "poisson_ratio", PROPERTY_HINT_RANGE, "0,0.49,0.01"), "set_poisson_ratio", "get_poisson_ratio");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "bend_stiffness", PROPERTY_HINT_RANGE, "0.000001,10,0.000001,or_greater,exp,suffix:N\u22C5m"), "set_bend_stiffness", "get_bend_stiffness");
}

/* Rods */

PackedVector3Array SuperdexRod3D::_get_path(real_t p_scale) const {
	PackedVector3Array path;
	if (curve.is_null() || curve->get_point_count() < 2) {
		return path;
	}
	// By default, curves are only sampled every 0.2 meters, which makes small ones straight.
	Ref<Curve3D> samples = curve->duplicate();
	samples->set_bake_interval(MIN(curve->get_bake_interval(), segment_length * (real_t)0.5));
	const real_t length = samples->get_baked_length();
	ERR_FAIL_COND_V_MSG(length <= 0.0, path, vformat("The curve of '%s' has no length.", get_name()));
	const int segments = CLAMP((int)Math::round(length / segment_length), 1, 10'000);
	for (int i = 0; i <= segments; i++) {
		path.push_back(samples->sample_baked(length * i / segments, true) * p_scale);
	}
	return path;
}

SuperdexActorGroup::Builder SuperdexRod3D::create_builder(const Transform3D &p_transform, real_t p_scale) const {
	const PackedVector3Array path = _get_path(p_scale);
	if (path.is_empty()) {
		return nullptr;
	}
	SuperdexRodSettings settings;
	apply_settings(settings);
	settings.radius = radius * p_scale;
	settings.density = density;
	settings.stretch_stiffness = stretch_stiffness;
	settings.bend_stiffness = bend_stiffness;
	settings.twist_stiffness = twist_stiffness;
	return SuperdexDeformableBuilder::build_rod(path, p_transform, settings);
}

PackedVector3Array SuperdexRod3D::create_rest_points() const {
	return _get_path(1.0);
}

Ref<Mesh> SuperdexRod3D::create_preview() const {
	const PackedVector3Array path = _get_path(1.0);
	if (path.is_empty()) {
		return Ref<Mesh>();
	}
	return SuperdexDeformableBuilder::create_rod_mesh(path, radius, material.is_valid() ? material : get_own_material());
}

void SuperdexRod3D::set_curve(const Ref<Curve3D> &p_curve) {
	if (curve == p_curve) {
		return;
	}
	if (curve.is_valid()) {
		curve->disconnect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexRod3D::shape_changed));
	}
	curve = p_curve;
	if (curve.is_valid()) {
		curve->connect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexRod3D::shape_changed));
	}
	shape_changed();
}

void SuperdexRod3D::set_material(const Ref<Material> &p_material) {
	material = p_material;
	shape_changed();
}

void SuperdexRod3D::set_radius(real_t p_radius) {
	ERR_FAIL_COND(p_radius <= 0.0);
	if (radius != p_radius) {
		radius = p_radius;
		shape_changed();
	}
}

void SuperdexRod3D::set_segment_length(real_t p_length) {
	ERR_FAIL_COND(p_length <= 0.0);
	if (segment_length != p_length) {
		segment_length = p_length;
		shape_changed();
	}
}

void SuperdexRod3D::set_density(real_t p_density) {
	SET_AND_REBUILD(density, p_density, p_density > 0.0);
}

void SuperdexRod3D::set_stretch_stiffness(real_t p_stiffness) {
	SET_AND_REBUILD(stretch_stiffness, p_stiffness, p_stiffness > 0.0);
}

void SuperdexRod3D::set_bend_stiffness(real_t p_stiffness) {
	SET_AND_REBUILD(bend_stiffness, p_stiffness, p_stiffness >= 0.0);
}

void SuperdexRod3D::set_twist_stiffness(real_t p_stiffness) {
	SET_AND_REBUILD(twist_stiffness, p_stiffness, p_stiffness >= 0.0);
}

PackedStringArray SuperdexRod3D::get_configuration_warnings() const {
	PackedStringArray warnings = SuperdexDeformableBody3D::get_configuration_warnings();
	if (curve.is_null() || curve->get_point_count() < 2) {
		warnings.push_back(RTR("A curve with at least two points is needed."));
	}
	return warnings;
}

void SuperdexRod3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_curve", "curve"), &SuperdexRod3D::set_curve);
	ClassDB::bind_method(D_METHOD("get_curve"), &SuperdexRod3D::get_curve);
	ClassDB::bind_method(D_METHOD("set_material", "material"), &SuperdexRod3D::set_material);
	ClassDB::bind_method(D_METHOD("get_material"), &SuperdexRod3D::get_material);
	ClassDB::bind_method(D_METHOD("set_radius", "radius"), &SuperdexRod3D::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &SuperdexRod3D::get_radius);
	ClassDB::bind_method(D_METHOD("set_segment_length", "length"), &SuperdexRod3D::set_segment_length);
	ClassDB::bind_method(D_METHOD("get_segment_length"), &SuperdexRod3D::get_segment_length);
	ClassDB::bind_method(D_METHOD("set_density", "density"), &SuperdexRod3D::set_density);
	ClassDB::bind_method(D_METHOD("get_density"), &SuperdexRod3D::get_density);
	ClassDB::bind_method(D_METHOD("set_stretch_stiffness", "stiffness"), &SuperdexRod3D::set_stretch_stiffness);
	ClassDB::bind_method(D_METHOD("get_stretch_stiffness"), &SuperdexRod3D::get_stretch_stiffness);
	ClassDB::bind_method(D_METHOD("set_bend_stiffness", "stiffness"), &SuperdexRod3D::set_bend_stiffness);
	ClassDB::bind_method(D_METHOD("get_bend_stiffness"), &SuperdexRod3D::get_bend_stiffness);
	ClassDB::bind_method(D_METHOD("set_twist_stiffness", "stiffness"), &SuperdexRod3D::set_twist_stiffness);
	ClassDB::bind_method(D_METHOD("get_twist_stiffness"), &SuperdexRod3D::get_twist_stiffness);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "curve", PROPERTY_HINT_RESOURCE_TYPE, Curve3D::get_class_static()), "set_curve", "get_curve");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"), "set_material", "get_material");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0.001,1,0.001,or_greater,exp,suffix:m"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "segment_length", PROPERTY_HINT_RANGE, "0.005,1,0.001,or_greater,exp,suffix:m"), "set_segment_length", "get_segment_length");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "density", PROPERTY_HINT_RANGE, "0.001,10,0.001,or_greater,exp,suffix:kg/m"), "set_density", "get_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "stretch_stiffness", PROPERTY_HINT_RANGE, "1,1000000,0.1,or_greater,exp,suffix:N"), "set_stretch_stiffness", "get_stretch_stiffness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "bend_stiffness", PROPERTY_HINT_RANGE, "0.000001,100,0.000001,or_greater,exp,suffix:N\u22C5m\u00B2"), "set_bend_stiffness", "get_bend_stiffness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "twist_stiffness", PROPERTY_HINT_RANGE, "0.000001,100,0.000001,or_greater,exp,suffix:N\u22C5m\u00B2"), "set_twist_stiffness", "get_twist_stiffness");
}

/* Soft bodies */

SuperdexActorGroup::Builder SuperdexSoft3D::create_builder(const Transform3D &p_transform, real_t p_scale) const {
	if (model.is_null() || model->get_data().is_empty()) {
		return nullptr;
	}
	ERR_FAIL_COND_V_MSG(model->get_element_type() != SuperdexModel::ELEMENT_TETRAHEDRA, nullptr, vformat("The model of '%s' isn't made of tetrahedra.", get_name()));
	SuperdexSoftSettings settings;
	apply_settings(settings);
	settings.density = density;
	settings.youngs_modulus = youngs_modulus;
	settings.poisson_ratio = poisson_ratio;
	return SuperdexDeformableBuilder::build_soft(model->get_data(), p_transform, p_scale, settings);
}

PackedVector3Array SuperdexSoft3D::create_rest_points() const {
	return get_model_points(model);
}

Ref<Mesh> SuperdexSoft3D::create_preview() const {
	if (model.is_null()) {
		return Ref<Mesh>();
	}
	return model->create_mesh(material.is_valid() ? material : get_own_material());
}

void SuperdexSoft3D::set_model(const Ref<SuperdexModel> &p_model) {
	if (model == p_model) {
		return;
	}
	if (model.is_valid()) {
		model->disconnect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexSoft3D::shape_changed));
	}
	model = p_model;
	if (model.is_valid()) {
		model->connect_changed(callable_mp((SuperdexDeformableBody3D *)this, &SuperdexSoft3D::shape_changed));
	}
	shape_changed();
}

void SuperdexSoft3D::set_material(const Ref<Material> &p_material) {
	material = p_material;
	shape_changed();
}

void SuperdexSoft3D::set_density(real_t p_density) {
	SET_AND_REBUILD(density, p_density, p_density > 0.0);
}

void SuperdexSoft3D::set_youngs_modulus(real_t p_modulus) {
	SET_AND_REBUILD(youngs_modulus, p_modulus, p_modulus > 0.0);
}

void SuperdexSoft3D::set_poisson_ratio(real_t p_ratio) {
	SET_AND_REBUILD(poisson_ratio, p_ratio, p_ratio >= 0.0 && p_ratio < 0.5);
}

PackedStringArray SuperdexSoft3D::get_configuration_warnings() const {
	PackedStringArray warnings = SuperdexDeformableBody3D::get_configuration_warnings();
	if (model.is_null() || model->get_data().is_empty() || model->get_element_type() != SuperdexModel::ELEMENT_TETRAHEDRA) {
		warnings.push_back(RTR("A model made of tetrahedra is needed. SuperDex Studio can create one."));
	}
	return warnings;
}

void SuperdexSoft3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_model", "model"), &SuperdexSoft3D::set_model);
	ClassDB::bind_method(D_METHOD("get_model"), &SuperdexSoft3D::get_model);
	ClassDB::bind_method(D_METHOD("set_material", "material"), &SuperdexSoft3D::set_material);
	ClassDB::bind_method(D_METHOD("get_material"), &SuperdexSoft3D::get_material);
	ClassDB::bind_method(D_METHOD("set_density", "density"), &SuperdexSoft3D::set_density);
	ClassDB::bind_method(D_METHOD("get_density"), &SuperdexSoft3D::get_density);
	ClassDB::bind_method(D_METHOD("set_youngs_modulus", "modulus"), &SuperdexSoft3D::set_youngs_modulus);
	ClassDB::bind_method(D_METHOD("get_youngs_modulus"), &SuperdexSoft3D::get_youngs_modulus);
	ClassDB::bind_method(D_METHOD("set_poisson_ratio", "ratio"), &SuperdexSoft3D::set_poisson_ratio);
	ClassDB::bind_method(D_METHOD("get_poisson_ratio"), &SuperdexSoft3D::get_poisson_ratio);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "model", PROPERTY_HINT_RESOURCE_TYPE, SuperdexModel::get_class_static()), "set_model", "get_model");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"), "set_material", "get_material");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "density", PROPERTY_HINT_RANGE, "1,10000,0.1,or_greater,exp,suffix:kg/m\u00B3"), "set_density", "get_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "youngs_modulus", PROPERTY_HINT_RANGE, "100,100000000,1,or_greater,exp,suffix:Pa"), "set_youngs_modulus", "get_youngs_modulus");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "poisson_ratio", PROPERTY_HINT_RANGE, "0,0.49,0.01"), "set_poisson_ratio", "get_poisson_ratio");
}
