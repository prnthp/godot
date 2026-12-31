/**************************************************************************/
/*  superdex_body_3d.h                                                    */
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

#include "../spaces/superdex_simulation.h"

#include "core/object/object_id.h"
#include "core/variant/callable.h"

class SuperdexBodyDirectState3D;
class SuperdexJoint3D;
class SuperdexShape3D;
class SuperdexSpace3D;

// The game's view of a body. Changes are sent to the simulation with the next step, and results come
// back from the last one that finished.
class SuperdexBody3D {
	struct ShapeInstance {
		SuperdexShape3D *shape = nullptr;
		Transform3D transform;
		bool disabled = false;
	};

	RID rid;
	ObjectID instance_id;
	SuperdexSpace3D *space = nullptr;
	SuperdexBodyDirectState3D *direct_state = nullptr;

	LocalVector<ShapeInstance> shapes;
	HashSet<RID> exceptions;
	HashSet<SuperdexJoint3D *> joints;
	LocalVector<SuperdexContact> contacts;

	PS3DE::BodyMode mode = PS3DE::BODY_MODE_RIGID;
	Transform3D transform;
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	// For static and kinematic bodies.
	Vector3 linear_surface_velocity;
	Vector3 angular_surface_velocity;
	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	uint32_t changes = 0;

	Vector3 applied_force;
	Vector3 applied_torque;
	Vector3 constant_force;
	Vector3 constant_torque;
	Vector3 impulse;
	Vector3 torque_impulse;

	real_t bounce = 0.0;
	real_t friction = 1.0;
	real_t mass = 1.0;
	Vector3 custom_inertia;
	Vector3 custom_center_of_mass;
	bool has_custom_center_of_mass = false;
	real_t gravity_scale = 1.0;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	PS3DE::BodyDampMode linear_damp_mode = PS3DE::BODY_DAMP_MODE_COMBINE;
	PS3DE::BodyDampMode angular_damp_mode = PS3DE::BODY_DAMP_MODE_COMBINE;

	// From areas, if there are any that change them.
	bool has_area_effects = false;
	Vector3 area_gravity;
	real_t area_linear_damp = 0.0;
	real_t area_angular_damp = 0.0;

	SuperdexMassProperties mass_properties;
	bool mass_properties_dirty = true;

	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	real_t collision_priority = 1.0;
	uint32_t user_flags = 0;
	uint32_t locked_axes = 0;
	int max_contacts_reported = 0;
	bool can_sleep = true;
	bool sleeping = false;
	bool ccd_enabled = false;
	bool custom_integrator = false;
	bool ray_pickable = true;

	Callable state_sync_callback;
	Callable force_integration_callback;
	Variant force_integration_userdata;

	void _changed(uint32_t p_changes = 0);
	void _update_query_body();
	void _wake_up() { sleeping = false; }

	void _call(Callable &r_callable, const Variant **p_args, int p_arg_count);

public:
	~SuperdexBody3D();

	void set_rid(RID p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }
	void set_instance_id(ObjectID p_id) { instance_id = p_id; }
	ObjectID get_instance_id() const { return instance_id; }
	String to_string() const;

	void set_space(SuperdexSpace3D *p_space);
	SuperdexSpace3D *get_space() const { return space; }
	SuperdexBodyDirectState3D *get_direct_state();

	void set_mode(PS3DE::BodyMode p_mode);
	PS3DE::BodyMode get_mode() const { return mode; }
	bool is_dynamic() const { return mode >= PS3DE::BODY_MODE_RIGID; }

	void add_shape(SuperdexShape3D *p_shape, const Transform3D &p_transform, bool p_disabled);
	void set_shape(int p_index, SuperdexShape3D *p_shape);
	void set_shape_transform(int p_index, const Transform3D &p_transform);
	void set_shape_disabled(int p_index, bool p_disabled);
	int get_shape_count() const { return shapes.size(); }
	SuperdexShape3D *get_shape(int p_index) const;
	Transform3D get_shape_transform(int p_index) const;
	void remove_shape(int p_index);
	void remove_shape(SuperdexShape3D *p_shape);
	void clear_shapes();
	void shapes_changed();

	void set_state(PS3DE::BodyState p_state, const Variant &p_value);
	Variant get_state(PS3DE::BodyState p_state) const;
	void set_param(PS3DE::BodyParameter p_param, const Variant &p_value);
	Variant get_param(PS3DE::BodyParameter p_param) const;
	void reset_mass_properties();

	void set_transform(const Transform3D &p_transform);
	const Transform3D &get_transform() const { return transform; }
	void set_linear_velocity(const Vector3 &p_velocity);
	Vector3 get_linear_velocity() const { return linear_velocity; }
	void set_angular_velocity(const Vector3 &p_velocity);
	Vector3 get_angular_velocity() const { return angular_velocity; }
	void set_axis_velocity(const Vector3 &p_axis_velocity);
	Vector3 get_velocity_at_local_position(const Vector3 &p_position) const;
	void set_sleeping(bool p_sleeping);
	bool is_sleeping() const { return sleeping; }

	// Positions are relative to the body's origin, in global directions.
	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position);
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_torque_impulse(const Vector3 &p_impulse);
	void apply_force(const Vector3 &p_force, const Vector3 &p_position);
	void apply_central_force(const Vector3 &p_force);
	void apply_torque(const Vector3 &p_torque);
	void set_constant_force(const Vector3 &p_force);
	Vector3 get_constant_force() const { return constant_force; }
	void add_constant_force(const Vector3 &p_force, const Vector3 &p_position);
	void set_constant_torque(const Vector3 &p_torque);
	Vector3 get_constant_torque() const { return constant_torque; }

	const SuperdexMassProperties &get_mass_properties();
	// Relative to the body's origin, in global directions.
	Vector3 get_center_of_mass();
	Vector3 get_total_gravity() const;
	real_t get_total_linear_damp() const;
	real_t get_total_angular_damp() const;
	void clear_area_effects();
	// Totals that include the space and this body.
	void set_area_effects(const Vector3 &p_gravity, real_t p_linear_damp, real_t p_angular_damp);
	// The space's gravity or damping changed.
	void environment_changed();

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return collision_layer; }
	void set_collision_mask(uint32_t p_mask);
	uint32_t get_collision_mask() const { return collision_mask; }
	void set_collision_priority(real_t p_priority) { collision_priority = p_priority; }
	real_t get_collision_priority() const { return collision_priority; }
	void add_exception(RID p_body);
	void remove_exception(RID p_body);
	const HashSet<RID> &get_exceptions() const { return exceptions; }

	void set_axis_lock(PS3DE::BodyAxis p_axis, bool p_locked);
	bool is_axis_locked(PS3DE::BodyAxis p_axis) const { return (locked_axes & p_axis) != 0; }

	void set_user_flags(uint32_t p_flags) { user_flags = p_flags; }
	uint32_t get_user_flags() const { return user_flags; }
	void set_ccd_enabled(bool p_enabled) { ccd_enabled = p_enabled; }
	bool is_ccd_enabled() const { return ccd_enabled; }
	void set_max_contacts_reported(int p_count);
	int get_max_contacts_reported() const { return max_contacts_reported; }
	void debug_contacts_changed() { _changed(SuperdexBodyCommand::SETTINGS); }
	const LocalVector<SuperdexContact> &get_contacts() const { return contacts; }
	void set_custom_integrator(bool p_enabled);
	bool has_custom_integrator() const { return custom_integrator; }
	void set_ray_pickable(bool p_enabled) { ray_pickable = p_enabled; }

	void add_joint(SuperdexJoint3D *p_joint) { joints.insert(p_joint); }
	void remove_joint(SuperdexJoint3D *p_joint) { joints.erase(p_joint); }
	void wake_up();

	void set_state_sync_callback(const Callable &p_callback) { state_sync_callback = p_callback; }
	void set_force_integration_callback(const Callable &p_callback, const Variant &p_userdata);
	bool has_force_integration_callback() const { return !force_integration_callback.is_null(); }
	void call_state_sync();
	void call_force_integration();

	// Forces are averaged over the ticks since the last step.
	void fill_command(SuperdexBodyCommand &r_command, int p_ticks);
	void apply_state(const SuperdexBodyState &p_state);
};
