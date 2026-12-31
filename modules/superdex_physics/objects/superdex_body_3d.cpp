/**************************************************************************/
/*  superdex_body_3d.cpp                                                  */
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

#include "superdex_body_3d.h"

#include "../joints/superdex_joint_3d.h"
#include "../shapes/superdex_shape_3d.h"
#include "../spaces/superdex_space_3d.h"
#include "../superdex_physics_server_3d.h"
#include "superdex_body_direct_state_3d.h"

#include "core/object/object.h"
#include "core/os/thread.h"

SuperdexBody3D::~SuperdexBody3D() {
	while (!joints.is_empty()) {
		(*joints.begin())->body_freed(this);
	}
	set_space(nullptr);
	clear_shapes();
	if (direct_state != nullptr) {
		memdelete(direct_state);
	}
}

String SuperdexBody3D::to_string() const {
	// `Object::to_string` is not thread-safe.
	Object *instance = Thread::is_main_thread() && instance_id.is_valid() ? ObjectDB::get_instance(instance_id) : nullptr;
	return instance != nullptr ? instance->to_string() : String("<unknown>");
}

void SuperdexBody3D::_changed(uint32_t p_changes) {
	changes |= p_changes;
	if (space != nullptr) {
		space->body_changed(this);
	}
}

void SuperdexBody3D::set_space(SuperdexSpace3D *p_space) {
	if (space == p_space) {
		return;
	}
	if (space != nullptr) {
		space->remove_body(this);
	}
	space = p_space;
	applied_force = Vector3();
	applied_torque = Vector3();
	contacts.clear();
	for (SuperdexJoint3D *joint : joints) {
		joint->update_space();
	}
	if (space != nullptr) {
		space->add_body(this);
		_wake_up();
		_changed(SuperdexBodyCommand::CREATE | SuperdexBodyCommand::TRANSFORM | SuperdexBodyCommand::VELOCITY);
	}
}

SuperdexBodyDirectState3D *SuperdexBody3D::get_direct_state() {
	if (direct_state == nullptr) {
		direct_state = memnew(SuperdexBodyDirectState3D(this));
	}
	return direct_state;
}

void SuperdexBody3D::set_mode(PS3DE::BodyMode p_mode) {
	if (mode == p_mode) {
		return;
	}
	mode = p_mode;
	if (!is_dynamic()) {
		linear_velocity = Vector3();
		angular_velocity = Vector3();
	}
	velocity_id++;
	_wake_up();
	_changed(SuperdexBodyCommand::CREATE | SuperdexBodyCommand::VELOCITY);
}

/* Shapes */

void SuperdexBody3D::add_shape(SuperdexShape3D *p_shape, const Transform3D &p_transform, bool p_disabled) {
	ShapeInstance instance;
	instance.shape = p_shape;
	instance.transform = p_transform;
	instance.disabled = p_disabled;
	shapes.push_back(instance);
	p_shape->add_owner(this);
	shapes_changed();
}

void SuperdexBody3D::set_shape(int p_index, SuperdexShape3D *p_shape) {
	ERR_FAIL_UNSIGNED_INDEX((uint32_t)p_index, shapes.size());
	p_shape->add_owner(this);
	shapes[p_index].shape->remove_owner(this);
	shapes[p_index].shape = p_shape;
	shapes_changed();
}

void SuperdexBody3D::set_shape_transform(int p_index, const Transform3D &p_transform) {
	ERR_FAIL_UNSIGNED_INDEX((uint32_t)p_index, shapes.size());
	if (shapes[p_index].transform != p_transform) {
		shapes[p_index].transform = p_transform;
		shapes_changed();
	}
}

void SuperdexBody3D::set_shape_disabled(int p_index, bool p_disabled) {
	ERR_FAIL_UNSIGNED_INDEX((uint32_t)p_index, shapes.size());
	if (shapes[p_index].disabled != p_disabled) {
		shapes[p_index].disabled = p_disabled;
		shapes_changed();
	}
}

SuperdexShape3D *SuperdexBody3D::get_shape(int p_index) const {
	ERR_FAIL_UNSIGNED_INDEX_V((uint32_t)p_index, shapes.size(), nullptr);
	return shapes[p_index].shape;
}

Transform3D SuperdexBody3D::get_shape_transform(int p_index) const {
	ERR_FAIL_UNSIGNED_INDEX_V((uint32_t)p_index, shapes.size(), Transform3D());
	return shapes[p_index].transform;
}

void SuperdexBody3D::remove_shape(int p_index) {
	ERR_FAIL_UNSIGNED_INDEX((uint32_t)p_index, shapes.size());
	shapes[p_index].shape->remove_owner(this);
	shapes.remove_at(p_index);
	shapes_changed();
}

void SuperdexBody3D::remove_shape(SuperdexShape3D *p_shape) {
	for (int i = shapes.size() - 1; i >= 0; i--) {
		if (shapes[i].shape == p_shape) {
			remove_shape(i);
		}
	}
}

void SuperdexBody3D::clear_shapes() {
	for (const ShapeInstance &instance : shapes) {
		instance.shape->remove_owner(this);
	}
	shapes.clear();
	shapes_changed();
}

void SuperdexBody3D::shapes_changed() {
	mass_properties_dirty = true;
	_wake_up();
	_changed(SuperdexBodyCommand::CREATE);
}

/* State */

void SuperdexBody3D::_update_query_body() {
	SuperdexPhysicsServer3D::get_singleton()->get_query_server()->body_set_state(rid, PS3DE::BODY_STATE_TRANSFORM, transform);
}

void SuperdexBody3D::set_transform(const Transform3D &p_transform) {
	const Vector3 scale = p_transform.basis.get_scale();
	if (!scale.is_equal_approx(Vector3(1, 1, 1))) {
		WARN_PRINT(vformat("Superdex physics doesn't support scaling bodies, and '%s' has a scale of %v. Scale its collision shapes instead.", to_string(), scale));
	}
	const Transform3D new_transform = p_transform.orthonormalized();
	if (new_transform == transform) {
		return;
	}
	transform = new_transform;
	transform_id++;
	_update_query_body();
	_wake_up();
	_changed(SuperdexBodyCommand::TRANSFORM);
}

void SuperdexBody3D::set_linear_velocity(const Vector3 &p_velocity) {
	if (is_dynamic()) {
		linear_velocity = p_velocity;
		velocity_id++;
	} else {
		linear_surface_velocity = p_velocity;
	}
	_wake_up();
	_changed(SuperdexBodyCommand::VELOCITY);
}

void SuperdexBody3D::set_angular_velocity(const Vector3 &p_velocity) {
	if (is_dynamic()) {
		angular_velocity = p_velocity;
		velocity_id++;
	} else {
		angular_surface_velocity = p_velocity;
	}
	_wake_up();
	_changed(SuperdexBodyCommand::VELOCITY);
}

void SuperdexBody3D::set_axis_velocity(const Vector3 &p_axis_velocity) {
	const Vector3 axis = p_axis_velocity.normalized();
	set_linear_velocity(linear_velocity - axis * axis.dot(linear_velocity) + p_axis_velocity);
}

Vector3 SuperdexBody3D::get_velocity_at_local_position(const Vector3 &p_position) const {
	const Vector3 center = is_dynamic() ? transform.basis.xform(const_cast<SuperdexBody3D *>(this)->get_mass_properties().center_of_mass) : Vector3();
	return linear_velocity + angular_velocity.cross(p_position - center);
}

void SuperdexBody3D::wake_up() {
	_wake_up();
	_changed();
}

void SuperdexBody3D::set_max_contacts_reported(int p_count) {
	if (max_contacts_reported != p_count) {
		max_contacts_reported = p_count;
		_changed(SuperdexBodyCommand::SETTINGS);
	}
}

void SuperdexBody3D::set_sleeping(bool p_sleeping) {
	if (p_sleeping && !sleeping && is_dynamic()) {
		// Superdex decides itself when bodies sleep, so the best we can do is stop it.
		set_linear_velocity(Vector3());
		set_angular_velocity(Vector3());
	} else if (!p_sleeping && sleeping) {
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::set_state(PS3DE::BodyState p_state, const Variant &p_value) {
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM: {
			set_transform(p_value);
		} break;
		case PS3DE::BODY_STATE_LINEAR_VELOCITY: {
			set_linear_velocity(p_value);
		} break;
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY: {
			set_angular_velocity(p_value);
		} break;
		case PS3DE::BODY_STATE_SLEEPING: {
			set_sleeping(p_value);
		} break;
		case PS3DE::BODY_STATE_CAN_SLEEP: {
			can_sleep = p_value;
			_changed();
		} break;
	}
}

Variant SuperdexBody3D::get_state(PS3DE::BodyState p_state) const {
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM:
			return transform;
		case PS3DE::BODY_STATE_LINEAR_VELOCITY:
			return linear_velocity;
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY:
			return angular_velocity;
		case PS3DE::BODY_STATE_SLEEPING:
			return sleeping;
		case PS3DE::BODY_STATE_CAN_SLEEP:
			return can_sleep;
	}
	return Variant();
}

void SuperdexBody3D::set_param(PS3DE::BodyParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE: {
			bounce = p_value;
			if (bounce != 0.0) {
				WARN_PRINT_ONCE("Superdex physics doesn't support bounce yet. It will be ignored.");
			}
		} break;
		case PS3DE::BODY_PARAM_FRICTION: {
			friction = p_value;
			_changed(SuperdexBodyCommand::SETTINGS);
		} break;
		case PS3DE::BODY_PARAM_MASS: {
			mass = p_value;
			mass_properties_dirty = true;
			_changed(SuperdexBodyCommand::CREATE);
		} break;
		case PS3DE::BODY_PARAM_INERTIA: {
			custom_inertia = p_value;
			mass_properties_dirty = true;
			_changed(SuperdexBodyCommand::CREATE);
		} break;
		case PS3DE::BODY_PARAM_CENTER_OF_MASS: {
			custom_center_of_mass = p_value;
			has_custom_center_of_mass = true;
			mass_properties_dirty = true;
			_changed(SuperdexBodyCommand::CREATE);
		} break;
		case PS3DE::BODY_PARAM_GRAVITY_SCALE: {
			gravity_scale = p_value;
			environment_changed();
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE: {
			linear_damp_mode = (PS3DE::BodyDampMode)(int)p_value;
			environment_changed();
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE: {
			angular_damp_mode = (PS3DE::BodyDampMode)(int)p_value;
			environment_changed();
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP: {
			linear_damp = p_value;
			environment_changed();
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP: {
			angular_damp = p_value;
			environment_changed();
		} break;
		default: {
			ERR_FAIL_MSG(vformat("Unhandled body parameter: %d.", p_param));
		}
	}
}

Variant SuperdexBody3D::get_param(PS3DE::BodyParameter p_param) const {
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE:
			return bounce;
		case PS3DE::BODY_PARAM_FRICTION:
			return friction;
		case PS3DE::BODY_PARAM_MASS:
			return mass;
		case PS3DE::BODY_PARAM_INERTIA:
			return custom_inertia;
		case PS3DE::BODY_PARAM_CENTER_OF_MASS:
			return custom_center_of_mass;
		case PS3DE::BODY_PARAM_GRAVITY_SCALE:
			return gravity_scale;
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE:
			return linear_damp_mode;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE:
			return angular_damp_mode;
		case PS3DE::BODY_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP:
			return angular_damp;
		default:
			ERR_FAIL_V_MSG(Variant(), vformat("Unhandled body parameter: %d.", p_param));
	}
}

void SuperdexBody3D::reset_mass_properties() {
	custom_inertia = Vector3();
	custom_center_of_mass = Vector3();
	has_custom_center_of_mass = false;
	mass_properties_dirty = true;
	_changed(SuperdexBodyCommand::CREATE);
}

const SuperdexMassProperties &SuperdexBody3D::get_mass_properties() {
	if (!mass_properties_dirty) {
		return mass_properties;
	}
	mass_properties_dirty = false;
	mass_properties = SuperdexMassProperties();

	for (const ShapeInstance &instance : shapes) {
		const Ref<SuperdexGeometry> geometry = instance.disabled ? Ref<SuperdexGeometry>() : instance.shape->get_geometry(instance.transform.basis.get_scale());
		if (geometry.is_valid() && !geometry->is_plane()) {
			SuperdexMassProperties shape_properties = geometry->get_mass_properties();
			shape_properties.transform(instance.transform.orthonormalized());
			mass_properties.add(shape_properties);
		}
	}
	const real_t actual_mass = MAX(mass, (real_t)0.0001);
	if (mass_properties.mass > 0.0) {
		mass_properties.set_mass(actual_mass);
	} else {
		mass_properties.mass = actual_mass;
		mass_properties.inertia = Basis::from_scale(Vector3(1, 1, 1) * actual_mass);
	}
	if (has_custom_center_of_mass) {
		mass_properties.center_of_mass = custom_center_of_mass;
	}
	for (int i = 0; i < 3; i++) {
		if (custom_inertia[i] > 0.0) {
			for (int j = 0; j < 3; j++) {
				mass_properties.inertia[i][j] = 0.0;
				mass_properties.inertia[j][i] = 0.0;
			}
			mass_properties.inertia[i][i] = custom_inertia[i];
		}
	}
	return mass_properties;
}

Vector3 SuperdexBody3D::get_center_of_mass() {
	return transform.basis.xform(get_mass_properties().center_of_mass);
}

/* Forces */

void SuperdexBody3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	if (is_dynamic() && p_impulse != Vector3()) {
		impulse += p_impulse;
		torque_impulse += (p_position - get_center_of_mass()).cross(p_impulse);
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	apply_impulse(p_impulse, get_center_of_mass());
}

void SuperdexBody3D::apply_torque_impulse(const Vector3 &p_impulse) {
	if (is_dynamic() && p_impulse != Vector3()) {
		torque_impulse += p_impulse;
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (is_dynamic() && !custom_integrator && p_force != Vector3()) {
		applied_force += p_force;
		applied_torque += (p_position - get_center_of_mass()).cross(p_force);
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::apply_central_force(const Vector3 &p_force) {
	apply_force(p_force, get_center_of_mass());
}

void SuperdexBody3D::apply_torque(const Vector3 &p_torque) {
	if (is_dynamic() && !custom_integrator && p_torque != Vector3()) {
		applied_torque += p_torque;
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::set_constant_force(const Vector3 &p_force) {
	if (constant_force != p_force) {
		constant_force = p_force;
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	set_constant_torque(constant_torque + (p_position - get_center_of_mass()).cross(p_force));
	set_constant_force(constant_force + p_force);
}

void SuperdexBody3D::set_constant_torque(const Vector3 &p_torque) {
	if (constant_torque != p_torque) {
		constant_torque = p_torque;
		_wake_up();
		_changed();
	}
}

void SuperdexBody3D::clear_area_effects() {
	if (has_area_effects) {
		has_area_effects = false;
		environment_changed();
	}
}

void SuperdexBody3D::set_area_effects(const Vector3 &p_gravity, real_t p_linear_damp, real_t p_angular_damp) {
	const bool changed = !p_gravity.is_equal_approx(get_total_gravity()) || !Math::is_equal_approx(p_linear_damp, get_total_linear_damp()) || !Math::is_equal_approx(p_angular_damp, get_total_angular_damp());
	has_area_effects = true;
	area_gravity = p_gravity;
	area_linear_damp = p_linear_damp;
	area_angular_damp = p_angular_damp;
	if (changed) {
		environment_changed();
	}
}

Vector3 SuperdexBody3D::get_total_gravity() const {
	if (has_area_effects) {
		return area_gravity;
	}
	return space != nullptr ? space->get_gravity() * gravity_scale : Vector3();
}

real_t SuperdexBody3D::get_total_linear_damp() const {
	if (has_area_effects) {
		return area_linear_damp;
	}
	return linear_damp + (space != nullptr && linear_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? space->get_linear_damp() : (real_t)0.0);
}

real_t SuperdexBody3D::get_total_angular_damp() const {
	if (has_area_effects) {
		return area_angular_damp;
	}
	return angular_damp + (space != nullptr && angular_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? space->get_angular_damp() : (real_t)0.0);
}

void SuperdexBody3D::environment_changed() {
	if (is_dynamic()) {
		_wake_up();
		_changed();
	}
}

/* Collision settings */

void SuperdexBody3D::set_collision_layer(uint32_t p_layer) {
	if (collision_layer != p_layer) {
		collision_layer = p_layer;
		_changed(SuperdexBodyCommand::SETTINGS);
	}
}

void SuperdexBody3D::set_collision_mask(uint32_t p_mask) {
	if (collision_mask != p_mask) {
		collision_mask = p_mask;
		_changed(SuperdexBodyCommand::SETTINGS);
	}
}

void SuperdexBody3D::add_exception(RID p_body) {
	exceptions.insert(p_body);
	_changed(SuperdexBodyCommand::SETTINGS);
}

void SuperdexBody3D::remove_exception(RID p_body) {
	if (exceptions.erase(p_body)) {
		_changed(SuperdexBodyCommand::SETTINGS);
	}
}

void SuperdexBody3D::set_axis_lock(PS3DE::BodyAxis p_axis, bool p_locked) {
	const uint32_t new_axes = p_locked ? (locked_axes | p_axis) : (locked_axes & ~p_axis);
	if (locked_axes != new_axes) {
		locked_axes = new_axes;
		_changed(SuperdexBodyCommand::SETTINGS);
	}
}

void SuperdexBody3D::set_custom_integrator(bool p_enabled) {
	custom_integrator = p_enabled;
	applied_force = Vector3();
	applied_torque = Vector3();
	environment_changed();
}

/* Callbacks */

void SuperdexBody3D::set_force_integration_callback(const Callable &p_callback, const Variant &p_userdata) {
	force_integration_callback = p_callback;
	force_integration_userdata = p_userdata;
}

void SuperdexBody3D::_call(Callable &r_callable, const Variant **p_args, int p_arg_count) {
	Callable::CallError error;
	Variant result;
	// The callback may replace itself.
	const Callable callable = r_callable;
	callable.callp(p_args, p_arg_count, result, error);
	if (error.error == Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
		r_callable = Callable();
	} else if (error.error != Callable::CallError::CALL_OK) {
		ERR_PRINT_ONCE(vformat("Failed to call a physics callback for '%s': %s.", to_string(), Variant::get_callable_error_text(callable, p_args, p_arg_count, error)));
	}
}

void SuperdexBody3D::call_state_sync() {
	if (!state_sync_callback.is_null()) {
		const Variant state = get_direct_state();
		const Variant *args[1] = { &state };
		_call(state_sync_callback, args, 1);
	}
}

void SuperdexBody3D::call_force_integration() {
	if (!force_integration_callback.is_null()) {
		const Variant state = get_direct_state();
		const Variant *args[2] = { &state, &force_integration_userdata };
		_call(force_integration_callback, args, force_integration_userdata.get_type() == Variant::NIL ? 1 : 2);
	}
}

/* Simulation */

void SuperdexBody3D::fill_command(SuperdexBodyCommand &r_command, int p_ticks) {
	r_command.body = rid;
	r_command.name = to_string();
	r_command.flags = changes;
	r_command.mode = mode;
	r_command.mass_properties = get_mass_properties();

	if (changes & SuperdexBodyCommand::CREATE) {
		for (uint32_t i = 0; i < shapes.size(); i++) {
			const ShapeInstance &instance = shapes[i];
			if (instance.disabled) {
				continue;
			}
			SuperdexBodyCommand::Shape shape;
			shape.index = i;
			shape.geometry = instance.shape->get_geometry(instance.transform.basis.get_scale());
			shape.transform = instance.transform.orthonormalized();
			if (shape.geometry.is_null()) {
				continue;
			}
			if (is_dynamic() && shape.geometry->is_plane()) {
				WARN_PRINT(vformat("Superdex physics only supports WorldBoundaryShape3D on static bodies. It will be ignored for '%s'.", to_string()));
				continue;
			}
			r_command.shapes.push_back(shape);
		}
	}

	r_command.transform_id = transform_id;
	r_command.velocity_id = velocity_id;
	r_command.transform = transform;
	r_command.linear_velocity = is_dynamic() ? linear_velocity : linear_surface_velocity;
	r_command.angular_velocity = is_dynamic() ? angular_velocity : angular_surface_velocity;

	// Negative friction means that it's "rough", for engines that combine friction in several ways.
	r_command.friction = Math::abs(friction);
	r_command.collision_layer = collision_layer;
	r_command.collision_mask = collision_mask;
	r_command.locked_axes = locked_axes;
	for (const RID &exception : exceptions) {
		r_command.exceptions.push_back(exception);
	}

	if (is_dynamic()) {
		if (!custom_integrator) {
			// If ticks were skipped, their forces must not add up, or a thruster would get stronger.
			r_command.force = get_total_gravity() * mass_properties.mass + constant_force + applied_force / p_ticks;
			r_command.torque = constant_torque + applied_torque / p_ticks;
			r_command.linear_damp = get_total_linear_damp();
			r_command.angular_damp = get_total_angular_damp();
		}
		r_command.impulse = impulse;
		r_command.torque_impulse = torque_impulse;
	}
	r_command.can_sleep = can_sleep;
	r_command.max_contacts = MAX(max_contacts_reported, space->get_max_debug_contacts() > 0 ? 16 : 0);

	changes = 0;
	impulse = Vector3();
	torque_impulse = Vector3();
	if (applied_force != Vector3() || applied_torque != Vector3()) {
		// They only last for one step, so the next one must know that they ended.
		applied_force = Vector3();
		applied_torque = Vector3();
		_changed();
	}
}

void SuperdexBody3D::apply_state(const SuperdexBodyState &p_state) {
	// Don't undo what the game changed after the step started.
	if (p_state.transform_id == transform_id && is_dynamic()) {
		transform = p_state.transform;
		_update_query_body();
	}
	if (p_state.velocity_id == velocity_id) {
		linear_velocity = p_state.linear_velocity;
		angular_velocity = p_state.angular_velocity;
	}
	sleeping = p_state.sleeping && changes == 0;
	contacts = p_state.contacts;
}
