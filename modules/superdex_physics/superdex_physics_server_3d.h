/**************************************************************************/
/*  superdex_physics_server_3d.h                                          */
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

#pragma once

#include "spaces/superdex_space_3d.h"

#include "core/templates/hash_set.h"
#include "core/templates/rid_owner.h"
#include "servers/physics_3d/physics_server_3d_dummy.h"

class SuperdexBody3D;
class SuperdexShape3D;

// Simulates each space with a Superdex scene.
//
// Whatever isn't implemented yet falls through to the dummy server, so areas, joints, soft bodies and
// queries exist as nodes but have no effect.
class SuperdexPhysicsServer3D final : public PhysicsServer3DDummy {
	GDSOFTCLASS(SuperdexPhysicsServer3D, PhysicsServer3DDummy);

	inline static SuperdexPhysicsServer3D *singleton = nullptr;

	mutable RID_PtrOwner<SuperdexShape3D, true> shape_owner;
	mutable RID_PtrOwner<SuperdexSpace3D, true> space_owner;
	mutable RID_PtrOwner<SuperdexBody3D, true> body_owner;
	HashSet<SuperdexSpace3D *> active_spaces;
	bool active = true;
	bool flushing_queries = false;

	RID _create_shape(PS3DE::ShapeType p_type);

public:
	static constexpr const char *SERVER_NAME = "Superdex";

	// Null if another physics engine is in use.
	static SuperdexPhysicsServer3D *get_singleton() { return singleton; }

	SuperdexPhysicsServer3D();
	virtual ~SuperdexPhysicsServer3D() override;

	virtual RID world_boundary_shape_create() override { return _create_shape(PS3DE::SHAPE_WORLD_BOUNDARY); }
	virtual RID separation_ray_shape_create() override { return _create_shape(PS3DE::SHAPE_SEPARATION_RAY); }
	virtual RID sphere_shape_create() override { return _create_shape(PS3DE::SHAPE_SPHERE); }
	virtual RID box_shape_create() override { return _create_shape(PS3DE::SHAPE_BOX); }
	virtual RID capsule_shape_create() override { return _create_shape(PS3DE::SHAPE_CAPSULE); }
	virtual RID cylinder_shape_create() override { return _create_shape(PS3DE::SHAPE_CYLINDER); }
	virtual RID convex_polygon_shape_create() override { return _create_shape(PS3DE::SHAPE_CONVEX_POLYGON); }
	virtual RID concave_polygon_shape_create() override { return _create_shape(PS3DE::SHAPE_CONCAVE_POLYGON); }
	virtual RID heightmap_shape_create() override { return _create_shape(PS3DE::SHAPE_HEIGHTMAP); }
	virtual RID custom_shape_create() override { return _create_shape(PS3DE::SHAPE_CUSTOM); }

	virtual void shape_set_data(RID p_shape, const Variant &p_data) override;
	virtual Variant shape_get_data(RID p_shape) const override;
	virtual PS3DE::ShapeType shape_get_type(RID p_shape) const override;
	virtual void shape_set_margin(RID p_shape, real_t p_margin) override;
	virtual real_t shape_get_margin(RID p_shape) const override;
	virtual void shape_set_custom_solver_bias(RID p_shape, real_t p_bias) override;
	virtual real_t shape_get_custom_solver_bias(RID p_shape) const override;

	virtual RID space_create() override;
	virtual void space_set_active(RID p_space, bool p_active) override;
	virtual bool space_is_active(RID p_space) const override;

	// A space stands for its default area. Real areas are not implemented yet.
	virtual void area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) override;
	virtual Variant area_get_param(RID p_area, PS3DE::AreaParameter p_param) const override;

	virtual RID body_create() override;
	virtual void body_set_space(RID p_body, RID p_space) override;
	virtual RID body_get_space(RID p_body) const override;
	virtual void body_set_mode(RID p_body, PS3DE::BodyMode p_mode) override;
	virtual PS3DE::BodyMode body_get_mode(RID p_body) const override;
	virtual void body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform = Transform3D(), bool p_disabled = false) override;
	virtual void body_set_shape(RID p_body, int p_shape_idx, RID p_shape) override;
	virtual void body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) override;
	virtual int body_get_shape_count(RID p_body) const override;
	virtual RID body_get_shape(RID p_body, int p_shape_idx) const override;
	virtual Transform3D body_get_shape_transform(RID p_body, int p_shape_idx) const override;
	virtual void body_remove_shape(RID p_body, int p_shape_idx) override;
	virtual void body_clear_shapes(RID p_body) override;
	virtual void body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) override;
	virtual void body_attach_object_instance_id(RID p_body, ObjectID p_id) override;
	virtual ObjectID body_get_object_instance_id(RID p_body) const override;
	virtual void body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) override;
	virtual bool body_is_continuous_collision_detection_enabled(RID p_body) const override;
	virtual void body_set_collision_layer(RID p_body, uint32_t p_layer) override;
	virtual uint32_t body_get_collision_layer(RID p_body) const override;
	virtual void body_set_collision_mask(RID p_body, uint32_t p_mask) override;
	virtual uint32_t body_get_collision_mask(RID p_body) const override;
	virtual void body_set_collision_priority(RID p_body, real_t p_priority) override;
	virtual real_t body_get_collision_priority(RID p_body) const override;
	virtual void body_set_user_flags(RID p_body, uint32_t p_flags) override;
	virtual uint32_t body_get_user_flags(RID p_body) const override;
	virtual void body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) override;
	virtual Variant body_get_param(RID p_body, PS3DE::BodyParameter p_param) const override;
	virtual void body_reset_mass_properties(RID p_body) override;
	virtual void body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) override;
	virtual Variant body_get_state(RID p_body, PS3DE::BodyState p_state) const override;
	virtual void body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) override;
	virtual void body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position = Vector3()) override;
	virtual void body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) override;
	virtual void body_apply_central_force(RID p_body, const Vector3 &p_force) override;
	virtual void body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	virtual void body_apply_torque(RID p_body, const Vector3 &p_torque) override;
	virtual void body_add_constant_central_force(RID p_body, const Vector3 &p_force) override;
	virtual void body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	virtual void body_add_constant_torque(RID p_body, const Vector3 &p_torque) override;
	virtual void body_set_constant_force(RID p_body, const Vector3 &p_force) override;
	virtual Vector3 body_get_constant_force(RID p_body) const override;
	virtual void body_set_constant_torque(RID p_body, const Vector3 &p_torque) override;
	virtual Vector3 body_get_constant_torque(RID p_body) const override;
	virtual void body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) override;
	virtual void body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) override;
	virtual bool body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const override;
	virtual void body_add_collision_exception(RID p_body, RID p_body_b) override;
	virtual void body_remove_collision_exception(RID p_body, RID p_body_b) override;
	virtual void body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) override;
	virtual void body_set_max_contacts_reported(RID p_body, int p_contacts) override;
	virtual int body_get_max_contacts_reported(RID p_body) const override;
	virtual void body_set_omit_force_integration(RID p_body, bool p_omit) override;
	virtual bool body_is_omitting_force_integration(RID p_body) const override;
	virtual void body_set_state_sync_callback(RID p_body, const Callable &p_callable) override;
	virtual void body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata = Variant()) override;
	virtual void body_set_ray_pickable(RID p_body, bool p_enable) override;
	virtual PhysicsDirectBodyState3D *body_get_direct_state(RID p_body) override;

	virtual void free_rid(RID p_rid) override;

	virtual void set_active(bool p_active) override { active = p_active; }
	virtual void init() override;
	virtual void sync() override;
	virtual void flush_queries() override;
	virtual void step(real_t p_step) override;
	virtual void finish() override;
	virtual bool is_flushing_queries() const override { return flushing_queries; }
	virtual int get_process_info(PS3DE::ProcessInfo p_info) override;

	SuperdexSpace3D *get_space(RID p_space) const { return space_owner.get_or_null(p_space); }
	SuperdexBody3D *get_body(RID p_body) const { return body_owner.get_or_null(p_body); }
};
