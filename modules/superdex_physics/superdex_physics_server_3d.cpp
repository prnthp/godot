/**************************************************************************/
/*  superdex_physics_server_3d.cpp                                        */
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

#include "superdex_physics_server_3d.h"

#include "objects/superdex_body_3d.h"
#include "objects/superdex_body_direct_state_3d.h"
#include "shapes/superdex_shape_3d.h"
#include "superdex_context.h"

#include "modules/jolt_physics/jolt_physics_server_3d.h"

SuperdexPhysicsServer3D::SuperdexPhysicsServer3D(bool p_on_separate_thread) {
	singleton = this;
	query_server = memnew(JoltPhysicsServer3D(p_on_separate_thread));
}

SuperdexPhysicsServer3D::~SuperdexPhysicsServer3D() {
	memdelete(query_server);
	singleton = nullptr;
}

static RID create_query_shape(PhysicsServer3D *p_server, PS3DE::ShapeType p_type) {
	switch (p_type) {
		case PS3DE::SHAPE_WORLD_BOUNDARY:
			return p_server->world_boundary_shape_create();
		case PS3DE::SHAPE_SEPARATION_RAY:
			return p_server->separation_ray_shape_create();
		case PS3DE::SHAPE_SPHERE:
			return p_server->sphere_shape_create();
		case PS3DE::SHAPE_BOX:
			return p_server->box_shape_create();
		case PS3DE::SHAPE_CAPSULE:
			return p_server->capsule_shape_create();
		case PS3DE::SHAPE_CYLINDER:
			return p_server->cylinder_shape_create();
		case PS3DE::SHAPE_CONVEX_POLYGON:
			return p_server->convex_polygon_shape_create();
		case PS3DE::SHAPE_HEIGHTMAP:
			return p_server->heightmap_shape_create();
		default:
			// Including models with an SDF, where queries use the surface.
			return p_server->concave_polygon_shape_create();
	}
}

RID SuperdexPhysicsServer3D::_create_shape(PS3DE::ShapeType p_type) {
	SuperdexShape3D *shape = memnew(SuperdexShape3D(p_type));
	const RID rid = create_query_shape(query_server, p_type);
	shape->set_rid(rid);
	shape_owner.insert(rid, shape);
	return rid;
}

RID SuperdexPhysicsServer3D::space_create() {
	SuperdexSpace3D *space = memnew(SuperdexSpace3D);
	const RID rid = query_server->space_create();
	space->set_rid(rid);
	space_owner.insert(rid, space);
	for (PS3DE::AreaParameter param : { PS3DE::AREA_PARAM_GRAVITY, PS3DE::AREA_PARAM_GRAVITY_VECTOR, PS3DE::AREA_PARAM_LINEAR_DAMP, PS3DE::AREA_PARAM_ANGULAR_DAMP }) {
		query_server->area_set_param(rid, param, space->get_param(param));
	}
	return rid;
}

void SuperdexPhysicsServer3D::space_set_active(RID p_space, bool p_active) {
	SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);

	space->set_active(p_active);
	query_server->space_set_active(p_space, p_active);
	if (p_active) {
		active_spaces.insert(space);
	} else {
		active_spaces.erase(space);
	}
}

bool SuperdexPhysicsServer3D::space_is_active(RID p_space) const {
	const SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, false);
	return space->is_active();
}

void SuperdexPhysicsServer3D::area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) {
	query_server->area_set_param(p_area, p_param, p_value);

	SuperdexSpace3D *space = space_owner.get_or_null(p_area);
	if (space != nullptr) {
		space->set_param(p_param, p_value);
		return;
	}
	if (p_param == PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE || p_param == PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE || p_param == PS3DE::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE) {
		const uint32_t flag = 1 << p_param;
		if ((int)p_value != PS3DE::AREA_SPACE_OVERRIDE_DISABLED) {
			area_overrides[p_area] |= flag;
		} else if (area_overrides.has(p_area)) {
			area_overrides[p_area] &= ~flag;
			if (area_overrides[p_area] == 0) {
				area_overrides.erase(p_area);
			}
		}
	}
}

void SuperdexPhysicsServer3D::_update_area_effects() {
	if (area_overrides.is_empty() && !has_area_effects) {
		return;
	}
	has_area_effects = !area_overrides.is_empty();
	for (SuperdexSpace3D *space : active_spaces) {
		space->update_area_effects(query_server, has_area_effects);
	}
}

RID SuperdexPhysicsServer3D::body_create() {
	SuperdexBody3D *body = memnew(SuperdexBody3D);
	const RID rid = query_server->body_create();
	body->set_rid(rid);
	body_owner.insert(rid, body);
	query_server->body_set_mode(rid, PS3DE::BODY_MODE_KINEMATIC);
	return rid;
}

void SuperdexPhysicsServer3D::body_set_space(RID p_body, RID p_space) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	SuperdexSpace3D *space = nullptr;
	if (p_space.is_valid()) {
		space = space_owner.get_or_null(p_space);
		ERR_FAIL_NULL(space);
	}
	body->set_space(space);
	query_server->body_set_space(p_body, p_space);
}

void SuperdexPhysicsServer3D::body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	body->add_shape(shape, p_transform, p_disabled);
	query_server->body_add_shape(p_body, p_shape, p_transform, p_disabled);
}

void SuperdexPhysicsServer3D::body_set_shape(RID p_body, int p_shape_idx, RID p_shape) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	body->set_shape(p_shape_idx, shape);
	query_server->body_set_shape(p_body, p_shape_idx, p_shape);
}

RID SuperdexPhysicsServer3D::body_get_shape(RID p_body, int p_shape_idx) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	const SuperdexShape3D *shape = body->get_shape(p_shape_idx);
	return shape != nullptr ? shape->get_rid() : RID();
}

void SuperdexPhysicsServer3D::body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	for (const RID &exception : body->get_exceptions()) {
		p_exceptions->push_back(exception);
	}
}

PhysicsDirectBodyState3D *SuperdexPhysicsServer3D::body_get_direct_state(RID p_body) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_direct_state(p_body);
	}
	// Only bodies in a space have a state, like in the other physics engines.
	return body->get_space() != nullptr ? body->get_direct_state() : nullptr;
}

void SuperdexPhysicsServer3D::shape_set_data(RID p_shape, const Variant &p_data) {
	SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_data(p_data);
	if (shape->get_type() == PS3DE::SHAPE_CUSTOM) {
		Dictionary data;
		data["faces"] = shape->get_model_faces();
		data["backface_collision"] = false;
		query_server->shape_set_data(p_shape, data);
	} else {
		query_server->shape_set_data(p_shape, p_data);
	}
}

Variant SuperdexPhysicsServer3D::shape_get_data(RID p_shape) const {
	const SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, Variant());
	return shape->get_data();
}

PS3DE::ShapeType SuperdexPhysicsServer3D::shape_get_type(RID p_shape) const {
	const SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, PS3DE::SHAPE_CUSTOM);
	return shape->get_type();
}

void SuperdexPhysicsServer3D::shape_set_margin(RID p_shape, real_t p_margin) {
	SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_margin(p_margin);
	query_server->shape_set_margin(p_shape, p_margin);
}

real_t SuperdexPhysicsServer3D::shape_get_margin(RID p_shape) const {
	const SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->get_margin();
}

void SuperdexPhysicsServer3D::shape_set_custom_solver_bias(RID p_shape, real_t p_bias) {
	SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_solver_bias(p_bias);
}

real_t SuperdexPhysicsServer3D::shape_get_custom_solver_bias(RID p_shape) const {
	const SuperdexShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->get_solver_bias();
}

RID SuperdexPhysicsServer3D::body_get_space(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->get_space() != nullptr ? body->get_space()->get_rid() : RID();
}

void SuperdexPhysicsServer3D::body_set_mode(RID p_body, PS3DE::BodyMode p_mode) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_mode(p_mode);
	// They only move where Superdex puts them.
	query_server->body_set_mode(p_body, p_mode == PS3DE::BODY_MODE_STATIC ? PS3DE::BODY_MODE_STATIC : PS3DE::BODY_MODE_KINEMATIC);
}

PS3DE::BodyMode SuperdexPhysicsServer3D::body_get_mode(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_mode(p_body);
	}
	return body->get_mode();
}

void SuperdexPhysicsServer3D::body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_transform(p_shape_idx, p_transform);
	query_server->body_set_shape_transform(p_body, p_shape_idx, p_transform);
}

int SuperdexPhysicsServer3D::body_get_shape_count(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_shape_count();
}

Transform3D SuperdexPhysicsServer3D::body_get_shape_transform(RID p_body, int p_shape_idx) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Transform3D());
	return body->get_shape_transform(p_shape_idx);
}

void SuperdexPhysicsServer3D::body_remove_shape(RID p_body, int p_shape_idx) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_shape(p_shape_idx);
	query_server->body_remove_shape(p_body, p_shape_idx);
}

void SuperdexPhysicsServer3D::body_clear_shapes(RID p_body) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->clear_shapes();
	query_server->body_clear_shapes(p_body);
}

void SuperdexPhysicsServer3D::body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_disabled(p_shape_idx, p_disabled);
	query_server->body_set_shape_disabled(p_body, p_shape_idx, p_disabled);
}

void SuperdexPhysicsServer3D::body_attach_object_instance_id(RID p_body, ObjectID p_id) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_instance_id(p_id);
	query_server->body_attach_object_instance_id(p_body, p_id);
}

ObjectID SuperdexPhysicsServer3D::body_get_object_instance_id(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_object_instance_id(p_body);
	}
	return body->get_instance_id();
}

void SuperdexPhysicsServer3D::body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_ccd_enabled(p_enable);
}

bool SuperdexPhysicsServer3D::body_is_continuous_collision_detection_enabled(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_ccd_enabled();
}

void SuperdexPhysicsServer3D::body_set_collision_layer(RID p_body, uint32_t p_layer) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
	query_server->body_set_collision_layer(p_body, p_layer);
}

uint32_t SuperdexPhysicsServer3D::body_get_collision_layer(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_collision_layer(p_body);
	}
	return body->get_collision_layer();
}

void SuperdexPhysicsServer3D::body_set_collision_mask(RID p_body, uint32_t p_mask) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
	query_server->body_set_collision_mask(p_body, p_mask);
}

uint32_t SuperdexPhysicsServer3D::body_get_collision_mask(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_collision_mask(p_body);
	}
	return body->get_collision_mask();
}

void SuperdexPhysicsServer3D::body_set_collision_priority(RID p_body, real_t p_priority) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_priority(p_priority);
	query_server->body_set_collision_priority(p_body, p_priority);
}

real_t SuperdexPhysicsServer3D::body_get_collision_priority(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_collision_priority();
}

void SuperdexPhysicsServer3D::body_set_user_flags(RID p_body, uint32_t p_flags) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_user_flags(p_flags);
}

uint32_t SuperdexPhysicsServer3D::body_get_user_flags(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_user_flags();
}

void SuperdexPhysicsServer3D::body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_param(p_param, p_value);
	switch (p_param) {
		case PS3DE::BODY_PARAM_GRAVITY_SCALE:
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE:
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE:
		case PS3DE::BODY_PARAM_LINEAR_DAMP:
		case PS3DE::BODY_PARAM_ANGULAR_DAMP: {
			// For areas that override them.
			query_server->body_set_param(p_body, p_param, p_value);
		} break;
		default: {
		} break;
	}
}

Variant SuperdexPhysicsServer3D::body_get_param(RID p_body, PS3DE::BodyParameter p_param) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_param(p_param);
}

void SuperdexPhysicsServer3D::body_reset_mass_properties(RID p_body) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->reset_mass_properties();
}

void SuperdexPhysicsServer3D::body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(p_state, p_variant);
}

Variant SuperdexPhysicsServer3D::body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		// Actors that aren't Godot bodies only have one in the query server.
		return query_server->body_get_state(p_body, p_state);
	}
	return body->get_state(p_state);
}

void SuperdexPhysicsServer3D::body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void SuperdexPhysicsServer3D::body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void SuperdexPhysicsServer3D::body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_impulse);
}

void SuperdexPhysicsServer3D::body_apply_central_force(RID p_body, const Vector3 &p_force) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void SuperdexPhysicsServer3D::body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void SuperdexPhysicsServer3D::body_apply_torque(RID p_body, const Vector3 &p_torque) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void SuperdexPhysicsServer3D::body_add_constant_central_force(RID p_body, const Vector3 &p_force) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_force(body->get_constant_force() + p_force);
}

void SuperdexPhysicsServer3D::body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_constant_force(p_force, p_position);
}

void SuperdexPhysicsServer3D::body_add_constant_torque(RID p_body, const Vector3 &p_torque) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_torque(body->get_constant_torque() + p_torque);
}

void SuperdexPhysicsServer3D::body_set_constant_force(RID p_body, const Vector3 &p_force) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_force(p_force);
}

Vector3 SuperdexPhysicsServer3D::body_get_constant_force(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_constant_force();
}

void SuperdexPhysicsServer3D::body_set_constant_torque(RID p_body, const Vector3 &p_torque) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_torque(p_torque);
}

Vector3 SuperdexPhysicsServer3D::body_get_constant_torque(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_constant_torque();
}

void SuperdexPhysicsServer3D::body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_velocity(p_axis_velocity);
}

void SuperdexPhysicsServer3D::body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_lock(p_axis, p_lock);
}

bool SuperdexPhysicsServer3D::body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_axis_locked(p_axis);
}

void SuperdexPhysicsServer3D::body_add_collision_exception(RID p_body, RID p_body_b) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_exception(p_body_b);
	query_server->body_add_collision_exception(p_body, p_body_b);
}

void SuperdexPhysicsServer3D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_exception(p_body_b);
	query_server->body_remove_collision_exception(p_body, p_body_b);
}

void SuperdexPhysicsServer3D::body_set_max_contacts_reported(RID p_body, int p_contacts) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_max_contacts_reported(p_contacts);
}

int SuperdexPhysicsServer3D::body_get_max_contacts_reported(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_max_contacts_reported();
}

void SuperdexPhysicsServer3D::body_set_omit_force_integration(RID p_body, bool p_omit) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_custom_integrator(p_omit);
}

bool SuperdexPhysicsServer3D::body_is_omitting_force_integration(RID p_body) const {
	const SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->has_custom_integrator();
}

void SuperdexPhysicsServer3D::body_set_state_sync_callback(RID p_body, const Callable &p_callable) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state_sync_callback(p_callable);
}

void SuperdexPhysicsServer3D::body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_force_integration_callback(p_callable, p_udata);
}

void SuperdexPhysicsServer3D::body_set_ray_pickable(RID p_body, bool p_enable) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_ray_pickable(p_enable);
	query_server->body_set_ray_pickable(p_body, p_enable);
}

void SuperdexPhysicsServer3D::free_rid(RID p_rid) {
	if (p_rid.is_null()) {
		// What the dummy server returns for everything that is not implemented yet.
		return;
	}

	if (SuperdexShape3D *shape = shape_owner.get_or_null(p_rid)) {
		shape->remove_from_owners();
		shape_owner.erase(p_rid);
		memdelete(shape);
	} else if (SuperdexBody3D *body = body_owner.get_or_null(p_rid)) {
		body_owner.erase(p_rid);
		memdelete(body);
	} else if (SuperdexSpace3D *space = space_owner.get_or_null(p_rid)) {
		active_spaces.erase(space);
		space_owner.erase(p_rid);
		memdelete(space);
	} else {
		area_overrides.erase(p_rid);
	}
	query_server->free_rid(p_rid);
}

void SuperdexPhysicsServer3D::set_active(bool p_active) {
	active = p_active;
	query_server->set_active(p_active);
}

void SuperdexPhysicsServer3D::init() {
	PhysicsServer3DDummy::init();
	query_server->init();

	if (SuperdexContext::create()) {
		WARN_PRINT("Superdex physics is under development: joints and soft bodies have no effect yet.");
	}
}

void SuperdexPhysicsServer3D::sync() {
	query_server->sync();
	if (!active) {
		return;
	}
	for (SuperdexSpace3D *space : active_spaces) {
		space->sync();
	}
	if (query_step > 0.0) {
		// This moves its bodies to where they are now, and updates what areas overlap.
		query_server->step(query_step);
		query_step = 0.0;
		_update_area_effects();
	}
}

void SuperdexPhysicsServer3D::flush_queries() {
	if (!active) {
		return;
	}
	flushing_queries = true;
	query_server->flush_queries();
	const HashSet<SuperdexSpace3D *> spaces(active_spaces);
	for (SuperdexSpace3D *space : spaces) {
		if (active_spaces.has(space)) {
			space->call_queries();
		}
	}
	flushing_queries = false;
}

void SuperdexPhysicsServer3D::step(real_t p_step) {
	if (!active) {
		return;
	}
	for (SuperdexSpace3D *space : active_spaces) {
		space->step(p_step);
	}
	query_step += p_step;
}

void SuperdexPhysicsServer3D::finish() {
	for (SuperdexSpace3D *space : active_spaces) {
		space->wait_for_step();
	}
	SuperdexContext::destroy();
	query_server->finish();
	PhysicsServer3DDummy::finish();
}

int SuperdexPhysicsServer3D::get_process_info(PS3DE::ProcessInfo p_info) {
	if (p_info != PS3DE::INFO_ACTIVE_OBJECTS) {
		return 0;
	}
	int count = 0;
	for (const SuperdexSpace3D *space : active_spaces) {
		count += space->get_active_body_count();
	}
	return count;
}
