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

#include "joints/superdex_joint_3d.h"
#include "objects/superdex_body_3d.h"
#include "objects/superdex_body_direct_state_3d.h"
#include "objects/superdex_soft_body_3d.h"
#include "shapes/superdex_shape_3d.h"
#include "superdex_context.h"

#include "core/config/engine.h"
#include "core/object/callable_mp.h"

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

void SuperdexPhysicsServer3D::space_set_debug_contacts(RID p_space, int p_max_contacts) {
	SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->set_max_debug_contacts(p_max_contacts);
}

Vector<Vector3> SuperdexPhysicsServer3D::space_get_contacts(RID p_space) const {
	const SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, Vector<Vector3>());
	return space->get_debug_contacts();
}

int SuperdexPhysicsServer3D::space_get_contact_count(RID p_space) const {
	return space_get_contacts(p_space).size();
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
	if (SuperdexSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		soft_body->set_instance_id(p_id);
		return;
	}
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_instance_id(p_id);
	query_server->body_attach_object_instance_id(p_body, p_id);
}

ObjectID SuperdexPhysicsServer3D::body_get_object_instance_id(RID p_body) const {
	if (const SuperdexSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		return soft_body->get_instance_id();
	}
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
	if (SuperdexSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body_b)) {
		// These work in both directions, and only the soft body has to know about it.
		soft_body->add_exception(p_body);
		return;
	}
	body->add_exception(p_body_b);
	query_server->body_add_collision_exception(p_body, p_body_b);
}

void SuperdexPhysicsServer3D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	SuperdexBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (SuperdexSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body_b)) {
		soft_body->remove_exception(p_body);
		return;
	}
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

RID SuperdexPhysicsServer3D::joint_create() {
	SuperdexJoint3D *joint = memnew(SuperdexJoint3D);
	const RID rid = query_server->joint_create();
	joint->set_rid(rid);
	joint_owner.insert(rid, joint);
	return rid;
}

void SuperdexPhysicsServer3D::joint_clear(RID p_joint) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->clear();
}

PS3DE::JointType SuperdexPhysicsServer3D::joint_get_type(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, PS3DE::JOINT_TYPE_MAX);
	return joint->get_type();
}

void SuperdexPhysicsServer3D::joint_set_solver_priority(RID p_joint, int p_priority) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->set_solver_priority(p_priority);
}

int SuperdexPhysicsServer3D::joint_get_solver_priority(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0);
	return joint->get_solver_priority();
}

void SuperdexPhysicsServer3D::joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->set_collisions_disabled(p_disable);
}

bool SuperdexPhysicsServer3D::joint_is_disabled_collisions_between_bodies(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return joint->are_collisions_disabled();
}

void SuperdexPhysicsServer3D::_make_joint(RID p_joint, PS3DE::JointType p_type, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	SuperdexBody3D *body_a = body_owner.get_or_null(p_body_a);
	ERR_FAIL_NULL(body_a);
	SuperdexBody3D *body_b = body_owner.get_or_null(p_body_b);
	ERR_FAIL_COND(body_b == nullptr && p_body_b.is_valid());
	ERR_FAIL_COND(body_a == body_b);
	joint->make(p_type, body_a, p_local_a, body_b, p_local_b);
}

void SuperdexPhysicsServer3D::joint_make_pin(RID p_joint, RID p_body_a, const Vector3 &p_local_a, RID p_body_b, const Vector3 &p_local_b) {
	_make_joint(p_joint, PS3DE::JOINT_TYPE_PIN, p_body_a, Transform3D(Basis(), p_local_a), p_body_b, Transform3D(Basis(), p_local_b));
}

void SuperdexPhysicsServer3D::pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_PIN);
	joint->set_param(p_param, p_value);
}

real_t SuperdexPhysicsServer3D::pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_PIN, 0.0);
	return joint->get_param(p_param);
}

void SuperdexPhysicsServer3D::pin_joint_set_local_a(RID p_joint, const Vector3 &p_local_a) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_PIN);
	joint->set_local_a(Transform3D(Basis(), p_local_a));
}

Vector3 SuperdexPhysicsServer3D::pin_joint_get_local_a(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_PIN, Vector3());
	return joint->get_local_a().origin;
}

void SuperdexPhysicsServer3D::pin_joint_set_local_b(RID p_joint, const Vector3 &p_local_b) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_PIN);
	joint->set_local_b(Transform3D(Basis(), p_local_b));
}

Vector3 SuperdexPhysicsServer3D::pin_joint_get_local_b(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_PIN, Vector3());
	return joint->get_local_b().origin;
}

void SuperdexPhysicsServer3D::joint_make_hinge(RID p_joint, RID p_body_a, const Transform3D &p_hinge_a, RID p_body_b, const Transform3D &p_hinge_b) {
	_make_joint(p_joint, PS3DE::JOINT_TYPE_HINGE, p_body_a, p_hinge_a, p_body_b, p_hinge_b);
}

void SuperdexPhysicsServer3D::joint_make_hinge_simple(RID p_joint, RID p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, RID p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b) {
	// Any rotation will do that has the axis as its Z axis.
	const auto get_frame = [](const Vector3 &p_pivot, const Vector3 &p_axis) {
		const Vector3 axis = p_axis.normalized();
		return Transform3D(Basis(Quaternion(Vector3(0, 0, 1), axis)), p_pivot);
	};
	ERR_FAIL_COND(p_axis_a.is_zero_approx() || p_axis_b.is_zero_approx());
	joint_make_hinge(p_joint, p_body_a, get_frame(p_pivot_a, p_axis_a), p_body_b, get_frame(p_pivot_b, p_axis_b));
}

void SuperdexPhysicsServer3D::hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_HINGE);
	joint->set_param(p_param, p_value);
}

real_t SuperdexPhysicsServer3D::hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_HINGE, 0.0);
	return joint->get_param(p_param);
}

void SuperdexPhysicsServer3D::hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_HINGE);
	joint->set_flag(p_flag, p_enabled);
}

bool SuperdexPhysicsServer3D::hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_HINGE, false);
	return joint->get_flag(p_flag);
}

void SuperdexPhysicsServer3D::joint_make_slider(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) {
	_make_joint(p_joint, PS3DE::JOINT_TYPE_SLIDER, p_body_a, p_local_a, p_body_b, p_local_b);
}

void SuperdexPhysicsServer3D::slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_SLIDER);
	joint->set_param(p_param, p_value);
}

real_t SuperdexPhysicsServer3D::slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_SLIDER, 0.0);
	return joint->get_param(p_param);
}

void SuperdexPhysicsServer3D::joint_make_cone_twist(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) {
	_make_joint(p_joint, PS3DE::JOINT_TYPE_CONE_TWIST, p_body_a, p_local_a, p_body_b, p_local_b);
}

void SuperdexPhysicsServer3D::cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_CONE_TWIST);
	joint->set_param(p_param, p_value);
}

real_t SuperdexPhysicsServer3D::cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_CONE_TWIST, 0.0);
	return joint->get_param(p_param);
}

void SuperdexPhysicsServer3D::joint_make_generic_6dof(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) {
	_make_joint(p_joint, PS3DE::JOINT_TYPE_6DOF, p_body_a, p_local_a, p_body_b, p_local_b);
}

void SuperdexPhysicsServer3D::generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_6DOF);
	joint->set_param(p_param, p_value, p_axis);
}

real_t SuperdexPhysicsServer3D::generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_6DOF, 0.0);
	return joint->get_param(p_param, p_axis);
}

void SuperdexPhysicsServer3D::generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_6DOF);
	joint->set_flag(p_flag, p_enable, p_axis);
}

bool SuperdexPhysicsServer3D::generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_6DOF, false);
	return joint->get_flag(p_flag, p_axis);
}

void SuperdexPhysicsServer3D::generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) {
	SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_6DOF);
	joint->set_target_rotation(p_target_rotation);
}

Quaternion SuperdexPhysicsServer3D::generic_6dof_joint_get_angular_target_rotation(RID p_joint) const {
	const SuperdexJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Quaternion());
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_6DOF, Quaternion());
	return joint->get_target_rotation();
}

/* Soft bodies */

RID SuperdexPhysicsServer3D::soft_body_create() {
	SuperdexSoftBody3D *body = memnew(SuperdexSoftBody3D);
	const RID rid = query_server->soft_body_create();
	body->set_rid(rid);
	soft_body_owner.insert(rid, body);
	return rid;
}

void SuperdexPhysicsServer3D::soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> p_rendering_server_handler) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	EXTRACT_PARAM_OR_FAIL(handler, p_rendering_server_handler);
	body->update_rendering_server(handler);
}

void SuperdexPhysicsServer3D::soft_body_set_space(RID p_body, RID p_space) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	SuperdexSpace3D *space = nullptr;
	if (p_space.is_valid()) {
		space = space_owner.get_or_null(p_space);
		ERR_FAIL_NULL(space);
	}
	body->set_space(space);
}

RID SuperdexPhysicsServer3D::soft_body_get_space(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->get_space() != nullptr ? body->get_space()->get_rid() : RID();
}

void SuperdexPhysicsServer3D::soft_body_set_mesh(RID p_body, RID p_mesh) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_mesh(p_mesh);
}

AABB SuperdexPhysicsServer3D::soft_body_get_bounds(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, AABB());
	return body->get_bounds();
}

void SuperdexPhysicsServer3D::soft_body_set_collision_layer(RID p_body, uint32_t p_layer) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t SuperdexPhysicsServer3D::soft_body_get_collision_layer(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_collision_layer();
}

void SuperdexPhysicsServer3D::soft_body_set_collision_mask(RID p_body, uint32_t p_mask) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t SuperdexPhysicsServer3D::soft_body_get_collision_mask(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_collision_mask();
}

void SuperdexPhysicsServer3D::soft_body_add_collision_exception(RID p_body, RID p_body_b) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_exception(p_body_b);
}

void SuperdexPhysicsServer3D::soft_body_remove_collision_exception(RID p_body, RID p_body_b) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_exception(p_body_b);
}

void SuperdexPhysicsServer3D::soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	for (const RID &exception : body->get_exceptions()) {
		p_exceptions->push_back(exception);
	}
}

void SuperdexPhysicsServer3D::soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	// Superdex decides on its own when they sleep.
	if (p_state == PS3DE::BODY_STATE_TRANSFORM) {
		body->transform(p_variant);
	} else if (p_state != PS3DE::BODY_STATE_SLEEPING && p_state != PS3DE::BODY_STATE_CAN_SLEEP) {
		ERR_FAIL_MSG("Soft bodies don't have a single velocity.");
	}
}

Variant SuperdexPhysicsServer3D::soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM:
			// The points are always in global coordinates.
			return Transform3D();
		case PS3DE::BODY_STATE_SLEEPING:
			return false;
		case PS3DE::BODY_STATE_CAN_SLEEP:
			return true;
		default:
			ERR_FAIL_V_MSG(Variant(), "Soft bodies don't have a single velocity.");
	}
}

void SuperdexPhysicsServer3D::soft_body_set_transform(RID p_body, const Transform3D &p_transform) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->transform(p_transform);
}

void SuperdexPhysicsServer3D::soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_precision(p_simulation_precision);
}

int SuperdexPhysicsServer3D::soft_body_get_simulation_precision(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_precision();
}

void SuperdexPhysicsServer3D::soft_body_set_total_mass(RID p_body, real_t p_total_mass) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_mass(p_total_mass);
}

real_t SuperdexPhysicsServer3D::soft_body_get_total_mass(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_mass();
}

void SuperdexPhysicsServer3D::soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_stiffness(p_stiffness);
}

real_t SuperdexPhysicsServer3D::soft_body_get_linear_stiffness(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_stiffness();
}

void SuperdexPhysicsServer3D::soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shrinking_factor(p_shrinking_factor);
}

real_t SuperdexPhysicsServer3D::soft_body_get_shrinking_factor(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_shrinking_factor();
}

void SuperdexPhysicsServer3D::soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_pressure(p_pressure_coefficient);
}

real_t SuperdexPhysicsServer3D::soft_body_get_pressure_coefficient(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_pressure();
}

void SuperdexPhysicsServer3D::soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_damping(p_damping_coefficient);
}

real_t SuperdexPhysicsServer3D::soft_body_get_damping_coefficient(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_damping();
}

void SuperdexPhysicsServer3D::soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_drag(p_drag_coefficient);
}

real_t SuperdexPhysicsServer3D::soft_body_get_drag_coefficient(RID p_body) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_drag();
}

void SuperdexPhysicsServer3D::soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->move_point(p_point_index, p_global_position);
}

Vector3 SuperdexPhysicsServer3D::soft_body_get_point_global_position(RID p_body, int p_point_index) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_point_position(p_point_index);
}

void SuperdexPhysicsServer3D::soft_body_remove_all_pinned_points(RID p_body) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->unpin_all_points();
}

void SuperdexPhysicsServer3D::soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->pin_point(p_point_index, p_pin);
}

bool SuperdexPhysicsServer3D::soft_body_is_point_pinned(RID p_body, int p_point_index) const {
	const SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_point_pinned(p_point_index);
}

void SuperdexPhysicsServer3D::soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_point_impulse(p_point_index, p_impulse);
}

void SuperdexPhysicsServer3D::soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_point_force(p_point_index, p_force);
}

void SuperdexPhysicsServer3D::soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void SuperdexPhysicsServer3D::soft_body_apply_central_force(RID p_body, const Vector3 &p_force) {
	SuperdexSoftBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void SuperdexPhysicsServer3D::free_rid(RID p_rid) {
	if (p_rid.is_null()) {
		return;
	}

	if (SuperdexShape3D *shape = shape_owner.get_or_null(p_rid)) {
		shape->remove_from_owners();
		shape_owner.erase(p_rid);
		memdelete(shape);
	} else if (SuperdexBody3D *body = body_owner.get_or_null(p_rid)) {
		body_owner.erase(p_rid);
		memdelete(body);
	} else if (SuperdexSoftBody3D *soft_body = soft_body_owner.get_or_null(p_rid)) {
		soft_body_owner.erase(p_rid);
		memdelete(soft_body);
	} else if (SuperdexJoint3D *joint = joint_owner.get_or_null(p_rid)) {
		joint_owner.erase(p_rid);
		memdelete(joint);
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

	SuperdexContext::create();
	_add_monitors();
}

enum Monitor {
	MONITOR_TICK_TIME,
	MONITOR_SOLVER_TIME,
	MONITOR_SOLVER_ITERATIONS,
	MONITOR_ACTORS,
	MONITOR_CONSTRAINTS,
	MONITOR_SKIPPED_TICKS,
	MONITOR_MAX,
};

// Shown in the debugger of the editor. Godot's own monitors can't tell how long Superdex takes, because it
// doesn't run on the thread that they measure.
static const char *monitor_names[MONITOR_MAX] = {
	"superdex/time_per_tick",
	"superdex/solver_time_per_tick",
	"superdex/solver_iterations",
	"superdex/actors",
	"superdex/constraints",
	"superdex/skipped_ticks",
};

void SuperdexPhysicsServer3D::_add_monitors() {
	constexpr int MONITOR_TYPE_QUANTITY = 0;
	constexpr int MONITOR_TYPE_TIME = 2;

	if (Engine::get_singleton()->is_editor_hint() || !Engine::get_singleton()->has_singleton("Performance")) {
		return;
	}
	Object *performance = Engine::get_singleton()->get_singleton_object("Performance");
	if (performance->call("has_custom_monitor", monitor_names[0])) {
		return;
	}
	for (int i = 0; i < MONITOR_MAX; i++) {
		const bool is_time = i == MONITOR_TICK_TIME || i == MONITOR_SOLVER_TIME;
		performance->call("add_custom_monitor", monitor_names[i], callable_mp(this, &SuperdexPhysicsServer3D::_get_monitor), Array{ i }, is_time ? MONITOR_TYPE_TIME : MONITOR_TYPE_QUANTITY);
	}
	has_monitors = true;
}

void SuperdexPhysicsServer3D::_remove_monitors() {
	if (!has_monitors) {
		return;
	}
	has_monitors = false;
	if (Engine::get_singleton()->has_singleton("Performance")) {
		Object *performance = Engine::get_singleton()->get_singleton_object("Performance");
		for (const char *name : monitor_names) {
			performance->call("remove_custom_monitor", name);
		}
	}
}

double SuperdexPhysicsServer3D::_get_monitor(int p_monitor) const {
	double value = 0.0;
	for (const SuperdexSpace3D *space : active_spaces) {
		const SuperdexSpaceStatistics &statistics = space->get_statistics();
		switch (p_monitor) {
			case MONITOR_TICK_TIME: {
				value += statistics.tick_time;
			} break;
			case MONITOR_SOLVER_TIME: {
				value += statistics.solver_time;
			} break;
			case MONITOR_SOLVER_ITERATIONS: {
				value = MAX(value, statistics.solver_iterations);
			} break;
			case MONITOR_ACTORS: {
				value += statistics.actors;
			} break;
			case MONITOR_CONSTRAINTS: {
				value += statistics.constraints;
			} break;
			case MONITOR_SKIPPED_TICKS: {
				value += statistics.skipped_ticks;
			} break;
		}
	}
	return value;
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
	_remove_monitors();
	if (SuperdexContext::is_debugger_connected()) {
		// It may have paused a step that would never end.
		SuperdexContext::disconnect_debugger();
	}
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
