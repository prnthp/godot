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

#include "misc/superdex_rid_map.h"
#include "spaces/superdex_space_3d.h"

#include "core/templates/hash_set.h"
#include "servers/physics_3d/physics_server_3d_dummy.h"

class SuperdexBody3D;
class SuperdexShape3D;
class SuperdexSoftBody3D;

// Simulates each space with a Superdex scene.
//
// Superdex can't answer queries such as raycasts, so there's a second physics server which contains a copy
// of every body, but doesn't simulate anything. It also handles areas. Both servers use the same RIDs, which
// means that its results can be passed on as they are.
//
// Queries and areas don't find soft bodies.
class SuperdexPhysicsServer3D final : public PhysicsServer3DDummy {
	GDSOFTCLASS(SuperdexPhysicsServer3D, PhysicsServer3DDummy);

	inline static SuperdexPhysicsServer3D *singleton = nullptr;

	PhysicsServer3D *query_server = nullptr;
	// How much time the query server has to catch up.
	double query_step = 0.0;

	SuperdexRIDMap<SuperdexShape3D> shape_owner;
	SuperdexRIDMap<SuperdexSpace3D> space_owner;
	SuperdexRIDMap<SuperdexBody3D> body_owner;
	SuperdexRIDMap<SuperdexJoint3D> joint_owner;
	SuperdexRIDMap<SuperdexSoftBody3D> soft_body_owner;
	// Areas that change gravity or damping, with a bit for each.
	HashMap<RID, uint32_t> area_overrides;
	bool has_area_effects = false;
	HashSet<SuperdexSpace3D *> active_spaces;
	bool active = true;
	bool flushing_queries = false;
	bool has_monitors = false;

	RID _create_shape(PS3DE::ShapeType p_type);
	void _update_area_effects();
	void _add_monitors();
	void _remove_monitors();
	double _get_monitor(int p_monitor) const;
	void _make_joint(RID p_joint, PS3DE::JointType p_type, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b);

public:
	static constexpr const char *SERVER_NAME = "Superdex";

	// Null if another physics engine is in use.
	static SuperdexPhysicsServer3D *get_singleton() { return singleton; }

	explicit SuperdexPhysicsServer3D(bool p_on_separate_thread = false);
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

	virtual void space_set_debug_contacts(RID p_space, int p_max_contacts) override;
	virtual Vector<Vector3> space_get_contacts(RID p_space) const override;
	virtual int space_get_contact_count(RID p_space) const override;

	virtual PhysicsDirectSpaceState3D *space_get_direct_state(RID p_space) override { return query_server->space_get_direct_state(p_space); }

	// A space stands for its default area.
	virtual void area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) override;
	virtual Variant area_get_param(RID p_area, PS3DE::AreaParameter p_param) const override { return query_server->area_get_param(p_area, p_param); }
	virtual RID area_create() override { return query_server->area_create(); }
	virtual void area_set_space(RID p_area, RID p_space) override { query_server->area_set_space(p_area, p_space); }
	virtual RID area_get_space(RID p_area) const override { return query_server->area_get_space(p_area); }
	SuperdexSoftBody3D *get_soft_body(RID p_rid) const { return soft_body_owner.get_or_null(p_rid); }
	virtual void area_add_shape(RID p_area, RID p_shape, const Transform3D &p_transform = Transform3D(), bool p_disabled = false) override { query_server->area_add_shape(p_area, p_shape, p_transform, p_disabled); }
	virtual void area_set_shape(RID p_area, int p_shape_idx, RID p_shape) override { query_server->area_set_shape(p_area, p_shape_idx, p_shape); }
	virtual void area_set_shape_transform(RID p_area, int p_shape_idx, const Transform3D &p_transform) override { query_server->area_set_shape_transform(p_area, p_shape_idx, p_transform); }
	virtual int area_get_shape_count(RID p_area) const override { return query_server->area_get_shape_count(p_area); }
	virtual RID area_get_shape(RID p_area, int p_shape_idx) const override { return query_server->area_get_shape(p_area, p_shape_idx); }
	virtual Transform3D area_get_shape_transform(RID p_area, int p_shape_idx) const override { return query_server->area_get_shape_transform(p_area, p_shape_idx); }
	virtual void area_remove_shape(RID p_area, int p_shape_idx) override { query_server->area_remove_shape(p_area, p_shape_idx); }
	virtual void area_clear_shapes(RID p_area) override { query_server->area_clear_shapes(p_area); }
	virtual void area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) override { query_server->area_set_shape_disabled(p_area, p_shape_idx, p_disabled); }
	virtual void area_attach_object_instance_id(RID p_area, ObjectID p_id) override { query_server->area_attach_object_instance_id(p_area, p_id); }
	virtual ObjectID area_get_object_instance_id(RID p_area) const override { return query_server->area_get_object_instance_id(p_area); }
	virtual void area_set_transform(RID p_area, const Transform3D &p_transform) override { query_server->area_set_transform(p_area, p_transform); }
	virtual Transform3D area_get_transform(RID p_area) const override { return query_server->area_get_transform(p_area); }
	virtual void area_set_collision_layer(RID p_area, uint32_t p_layer) override { query_server->area_set_collision_layer(p_area, p_layer); }
	virtual uint32_t area_get_collision_layer(RID p_area) const override { return query_server->area_get_collision_layer(p_area); }
	virtual void area_set_collision_mask(RID p_area, uint32_t p_mask) override { query_server->area_set_collision_mask(p_area, p_mask); }
	virtual uint32_t area_get_collision_mask(RID p_area) const override { return query_server->area_get_collision_mask(p_area); }
	virtual void area_set_monitorable(RID p_area, bool p_monitorable) override { query_server->area_set_monitorable(p_area, p_monitorable); }
	virtual void area_set_monitor_callback(RID p_area, const Callable &p_callback) override { query_server->area_set_monitor_callback(p_area, p_callback); }
	virtual void area_set_area_monitor_callback(RID p_area, const Callable &p_callback) override { query_server->area_set_area_monitor_callback(p_area, p_callback); }
	virtual void area_set_ray_pickable(RID p_area, bool p_enable) override { query_server->area_set_ray_pickable(p_area, p_enable); }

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
	virtual bool body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result = nullptr) override { return query_server->body_test_motion(p_body, p_parameters, r_result); }

	virtual RID joint_create() override;
	virtual void joint_clear(RID p_joint) override;
	virtual PS3DE::JointType joint_get_type(RID p_joint) const override;
	virtual void joint_set_solver_priority(RID p_joint, int p_priority) override;
	virtual int joint_get_solver_priority(RID p_joint) const override;
	virtual void joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) override;
	virtual bool joint_is_disabled_collisions_between_bodies(RID p_joint) const override;
	virtual void joint_make_pin(RID p_joint, RID p_body_a, const Vector3 &p_local_a, RID p_body_b, const Vector3 &p_local_b) override;
	virtual void pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) override;
	virtual real_t pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const override;
	virtual void pin_joint_set_local_a(RID p_joint, const Vector3 &p_local_a) override;
	virtual Vector3 pin_joint_get_local_a(RID p_joint) const override;
	virtual void pin_joint_set_local_b(RID p_joint, const Vector3 &p_local_b) override;
	virtual Vector3 pin_joint_get_local_b(RID p_joint) const override;
	virtual void joint_make_hinge(RID p_joint, RID p_body_a, const Transform3D &p_hinge_a, RID p_body_b, const Transform3D &p_hinge_b) override;
	virtual void joint_make_hinge_simple(RID p_joint, RID p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, RID p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b) override;
	virtual void hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) override;
	virtual real_t hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const override;
	virtual void hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) override;
	virtual bool hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const override;
	virtual void joint_make_slider(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) override;
	virtual void slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) override;
	virtual real_t slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const override;
	virtual void joint_make_cone_twist(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) override;
	virtual void cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) override;
	virtual real_t cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const override;
	virtual void joint_make_generic_6dof(RID p_joint, RID p_body_a, const Transform3D &p_local_a, RID p_body_b, const Transform3D &p_local_b) override;
	virtual void generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) override;
	virtual real_t generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const override;
	virtual void generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) override;
	virtual bool generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const override;
	virtual void generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) override;
	virtual Quaternion generic_6dof_joint_get_angular_target_rotation(RID p_joint) const override;

	virtual RID soft_body_create() override;
	virtual void soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> p_rendering_server_handler) override;
	virtual void soft_body_set_space(RID p_body, RID p_space) override;
	virtual RID soft_body_get_space(RID p_body) const override;
	virtual void soft_body_set_mesh(RID p_body, RID p_mesh) override;
	virtual AABB soft_body_get_bounds(RID p_body) const override;
	virtual void soft_body_set_collision_layer(RID p_body, uint32_t p_layer) override;
	virtual uint32_t soft_body_get_collision_layer(RID p_body) const override;
	virtual void soft_body_set_collision_mask(RID p_body, uint32_t p_mask) override;
	virtual uint32_t soft_body_get_collision_mask(RID p_body) const override;
	virtual void soft_body_add_collision_exception(RID p_body, RID p_body_b) override;
	virtual void soft_body_remove_collision_exception(RID p_body, RID p_body_b) override;
	virtual void soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) override;
	virtual void soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) override;
	virtual Variant soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const override;
	virtual void soft_body_set_transform(RID p_body, const Transform3D &p_transform) override;
	virtual void soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) override;
	virtual int soft_body_get_simulation_precision(RID p_body) const override;
	virtual void soft_body_set_total_mass(RID p_body, real_t p_total_mass) override;
	virtual real_t soft_body_get_total_mass(RID p_body) const override;
	virtual void soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) override;
	virtual real_t soft_body_get_linear_stiffness(RID p_body) const override;
	virtual void soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) override;
	virtual real_t soft_body_get_shrinking_factor(RID p_body) const override;
	virtual void soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) override;
	virtual real_t soft_body_get_pressure_coefficient(RID p_body) const override;
	virtual void soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) override;
	virtual real_t soft_body_get_damping_coefficient(RID p_body) const override;
	virtual void soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) override;
	virtual real_t soft_body_get_drag_coefficient(RID p_body) const override;
	virtual void soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) override;
	virtual Vector3 soft_body_get_point_global_position(RID p_body, int p_point_index) const override;
	virtual void soft_body_remove_all_pinned_points(RID p_body) override;
	virtual void soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) override;
	virtual bool soft_body_is_point_pinned(RID p_body, int p_point_index) const override;
	virtual void soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) override;
	virtual void soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) override;
	virtual void soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) override;
	virtual void soft_body_apply_central_force(RID p_body, const Vector3 &p_force) override;

	virtual void free_rid(RID p_rid) override;

	virtual void set_active(bool p_active) override;
	virtual void init() override;
	virtual void sync() override;
	virtual void end_sync() override { query_server->end_sync(); }
	virtual void flush_queries() override;
	virtual void step(real_t p_step) override;
	virtual void finish() override;
	virtual bool is_flushing_queries() const override { return flushing_queries; }
	virtual int get_process_info(PS3DE::ProcessInfo p_info) override;

	PhysicsServer3D *get_query_server() const { return query_server; }
	SuperdexSpace3D *get_space(RID p_space) const { return space_owner.get_or_null(p_space); }
	SuperdexBody3D *get_body(RID p_body) const { return body_owner.get_or_null(p_body); }
};
