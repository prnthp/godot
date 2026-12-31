/**************************************************************************/
/*  superdex_actor_3d.cpp                                                 */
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

#include "superdex_actor_3d.h"

#include "core/object/class_db.h"

void SuperdexActor3D::bind_actor(const Ref<SuperdexActorGroup> &p_group, int p_index, real_t p_scale) {
	group = p_group;
	index = p_index;
	actor_scale = p_scale;
}

void SuperdexActor3D::unbind_actor() {
	group.unref();
	index = -1;
	state = SuperdexActorGroup::ActorState();
}

void SuperdexActor3D::update_state(const SuperdexActorGroup::ActorState &p_state) {
	state = p_state;
	const Transform3D transform = p_state.transform.scaled_local(Vector3(1, 1, 1) * actor_scale);
	if (get_global_transform() != transform) {
		set_global_transform(transform);
	}
}

bool SuperdexActor3D::is_active() const {
	return group.is_valid() && group->is_ready();
}

SuperdexActor3D::Type SuperdexActor3D::get_type() const {
	return is_active() ? (Type)(group->get_info(index).type + 1) : TYPE_NONE;
}

real_t SuperdexActor3D::get_mass() const {
	return is_active() ? group->get_info(index).mass : 0.0;
}

void SuperdexActor3D::teleport(const Transform3D &p_transform) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	group->set_transform(index, p_transform.orthonormalized());
}

void SuperdexActor3D::set_linear_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	state.linear_velocity = p_velocity;
	group->set_velocity(index, p_velocity, state.angular_velocity);
}

void SuperdexActor3D::set_angular_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	state.angular_velocity = p_velocity;
	group->set_velocity(index, state.linear_velocity, p_velocity);
}

#define APPLY(m_method, ...) \
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active."); \
	ERR_FAIL_COND_MSG(get_type() != TYPE_RIGID && get_type() != TYPE_LINK, "This only works on rigid actors and links. Use joint forces for articulations, and central forces or points for deformable actors."); \
	group->m_method(index, __VA_ARGS__);

#define APPLY_CENTRAL(m_method, ...) \
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active."); \
	ERR_FAIL_COND_MSG(get_type() == TYPE_ARTICULATED, "Forces and impulses don't work on articulations as a whole. Use one of their links, or joint forces."); \
	group->m_method(index, __VA_ARGS__);

void SuperdexActor3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	APPLY(apply_force, p_force, p_position);
}

void SuperdexActor3D::apply_central_force(const Vector3 &p_force) {
	APPLY_CENTRAL(apply_central_force, p_force);
}

void SuperdexActor3D::apply_torque(const Vector3 &p_torque) {
	APPLY(apply_torque, p_torque);
}

void SuperdexActor3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	APPLY(apply_impulse, p_impulse, p_position);
}

void SuperdexActor3D::apply_central_impulse(const Vector3 &p_impulse) {
	APPLY_CENTRAL(apply_central_impulse, p_impulse);
}

void SuperdexActor3D::apply_torque_impulse(const Vector3 &p_impulse) {
	APPLY(apply_torque_impulse, p_impulse);
}

void SuperdexActor3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_actor_path", "path"), &SuperdexActor3D::set_actor_path);
	ClassDB::bind_method(D_METHOD("get_actor_path"), &SuperdexActor3D::get_actor_path);
	ClassDB::bind_method(D_METHOD("is_active"), &SuperdexActor3D::is_active);
	ClassDB::bind_method(D_METHOD("get_type"), &SuperdexActor3D::get_type);
	ClassDB::bind_method(D_METHOD("get_mass"), &SuperdexActor3D::get_mass);
	ClassDB::bind_method(D_METHOD("teleport", "transform"), &SuperdexActor3D::teleport);
	ClassDB::bind_method(D_METHOD("set_linear_velocity", "velocity"), &SuperdexActor3D::set_linear_velocity);
	ClassDB::bind_method(D_METHOD("get_linear_velocity"), &SuperdexActor3D::get_linear_velocity);
	ClassDB::bind_method(D_METHOD("set_angular_velocity", "velocity"), &SuperdexActor3D::set_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_angular_velocity"), &SuperdexActor3D::get_angular_velocity);
	ClassDB::bind_method(D_METHOD("apply_force", "force", "position"), &SuperdexActor3D::apply_force, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_central_force", "force"), &SuperdexActor3D::apply_central_force);
	ClassDB::bind_method(D_METHOD("apply_torque", "torque"), &SuperdexActor3D::apply_torque);
	ClassDB::bind_method(D_METHOD("apply_impulse", "impulse", "position"), &SuperdexActor3D::apply_impulse, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_central_impulse", "impulse"), &SuperdexActor3D::apply_central_impulse);
	ClassDB::bind_method(D_METHOD("apply_torque_impulse", "impulse"), &SuperdexActor3D::apply_torque_impulse);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "actor_path"), "set_actor_path", "get_actor_path");

	BIND_ENUM_CONSTANT(TYPE_NONE);
	BIND_ENUM_CONSTANT(TYPE_RIGID);
	BIND_ENUM_CONSTANT(TYPE_SOFT);
	BIND_ENUM_CONSTANT(TYPE_ARTICULATED);
	BIND_ENUM_CONSTANT(TYPE_SHELL);
	BIND_ENUM_CONSTANT(TYPE_ROD);
	BIND_ENUM_CONSTANT(TYPE_LINK);
}
