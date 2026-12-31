/**************************************************************************/
/*  superdex_body_direct_state_3d.cpp                                     */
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

#include "superdex_body_direct_state_3d.h"

#include "../spaces/superdex_space_3d.h"
#include "superdex_body_3d.h"

Vector3 SuperdexBodyDirectState3D::get_total_gravity() const {
	return body->get_total_gravity();
}

real_t SuperdexBodyDirectState3D::get_total_linear_damp() const {
	return body->get_total_linear_damp();
}

real_t SuperdexBodyDirectState3D::get_total_angular_damp() const {
	return body->get_total_angular_damp();
}

Vector3 SuperdexBodyDirectState3D::get_center_of_mass() const {
	return body->get_center_of_mass();
}

Vector3 SuperdexBodyDirectState3D::get_center_of_mass_local() const {
	return body->get_mass_properties().center_of_mass;
}

Basis SuperdexBodyDirectState3D::get_principal_inertia_axes() const {
	if (!body->is_dynamic()) {
		return Basis();
	}
	Basis inertia = body->get_mass_properties().inertia;
	return body->get_transform().basis * inertia.diagonalize().transposed();
}

real_t SuperdexBodyDirectState3D::get_inverse_mass() const {
	return body->is_dynamic() ? 1.0 / body->get_mass_properties().mass : 0.0;
}

Vector3 SuperdexBodyDirectState3D::get_inverse_inertia() const {
	if (!body->is_dynamic()) {
		return Vector3();
	}
	Basis inertia = body->get_mass_properties().inertia;
	(void)inertia.diagonalize();
	return Vector3(1.0 / inertia[0][0], 1.0 / inertia[1][1], 1.0 / inertia[2][2]);
}

Basis SuperdexBodyDirectState3D::get_inverse_inertia_tensor() const {
	if (!body->is_dynamic()) {
		return Basis();
	}
	const Basis &rotation = body->get_transform().basis;
	return rotation * body->get_mass_properties().inertia.inverse() * rotation.transposed();
}

void SuperdexBodyDirectState3D::set_linear_velocity(const Vector3 &p_velocity) {
	body->set_linear_velocity(p_velocity);
}

Vector3 SuperdexBodyDirectState3D::get_linear_velocity() const {
	return body->get_linear_velocity();
}

void SuperdexBodyDirectState3D::set_angular_velocity(const Vector3 &p_velocity) {
	body->set_angular_velocity(p_velocity);
}

Vector3 SuperdexBodyDirectState3D::get_angular_velocity() const {
	return body->get_angular_velocity();
}

void SuperdexBodyDirectState3D::set_transform(const Transform3D &p_transform) {
	body->set_transform(p_transform);
}

Transform3D SuperdexBodyDirectState3D::get_transform() const {
	return body->get_transform();
}

Vector3 SuperdexBodyDirectState3D::get_velocity_at_local_position(const Vector3 &p_position) const {
	return body->get_velocity_at_local_position(p_position);
}

void SuperdexBodyDirectState3D::apply_central_impulse(const Vector3 &p_impulse) {
	body->apply_central_impulse(p_impulse);
}

void SuperdexBodyDirectState3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	body->apply_impulse(p_impulse, p_position);
}

void SuperdexBodyDirectState3D::apply_torque_impulse(const Vector3 &p_impulse) {
	body->apply_torque_impulse(p_impulse);
}

void SuperdexBodyDirectState3D::apply_central_force(const Vector3 &p_force) {
	body->apply_central_force(p_force);
}

void SuperdexBodyDirectState3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->apply_force(p_force, p_position);
}

void SuperdexBodyDirectState3D::apply_torque(const Vector3 &p_torque) {
	body->apply_torque(p_torque);
}

void SuperdexBodyDirectState3D::add_constant_central_force(const Vector3 &p_force) {
	body->set_constant_force(body->get_constant_force() + p_force);
}

void SuperdexBodyDirectState3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->add_constant_force(p_force, p_position);
}

void SuperdexBodyDirectState3D::add_constant_torque(const Vector3 &p_torque) {
	body->set_constant_torque(body->get_constant_torque() + p_torque);
}

void SuperdexBodyDirectState3D::set_constant_force(const Vector3 &p_force) {
	body->set_constant_force(p_force);
}

Vector3 SuperdexBodyDirectState3D::get_constant_force() const {
	return body->get_constant_force();
}

void SuperdexBodyDirectState3D::set_constant_torque(const Vector3 &p_torque) {
	body->set_constant_torque(p_torque);
}

Vector3 SuperdexBodyDirectState3D::get_constant_torque() const {
	return body->get_constant_torque();
}

void SuperdexBodyDirectState3D::set_sleep_state(bool p_sleep) {
	body->set_sleeping(p_sleep);
}

bool SuperdexBodyDirectState3D::is_sleeping() const {
	return body->is_sleeping();
}

void SuperdexBodyDirectState3D::set_collision_layer(uint32_t p_layer) {
	body->set_collision_layer(p_layer);
}

uint32_t SuperdexBodyDirectState3D::get_collision_layer() const {
	return body->get_collision_layer();
}

void SuperdexBodyDirectState3D::set_collision_mask(uint32_t p_mask) {
	body->set_collision_mask(p_mask);
}

uint32_t SuperdexBodyDirectState3D::get_collision_mask() const {
	return body->get_collision_mask();
}

int SuperdexBodyDirectState3D::get_contact_count() const {
	return MIN((int)body->get_contacts().size(), body->get_max_contacts_reported());
}

Vector3 SuperdexBodyDirectState3D::get_contact_local_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].position;
}

Vector3 SuperdexBodyDirectState3D::get_contact_local_normal(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].normal;
}

Vector3 SuperdexBodyDirectState3D::get_contact_impulse(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].impulse;
}

int SuperdexBodyDirectState3D::get_contact_local_shape(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), 0);
	return body->get_contacts()[p_contact_idx].shape;
}

Vector3 SuperdexBodyDirectState3D::get_contact_local_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].velocity;
}

RID SuperdexBodyDirectState3D::get_contact_collider(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), RID());
	return body->get_contacts()[p_contact_idx].collider;
}

Vector3 SuperdexBodyDirectState3D::get_contact_collider_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].collider_position;
}

ObjectID SuperdexBodyDirectState3D::get_contact_collider_id(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), ObjectID());
	return body->get_contacts()[p_contact_idx].collider_id;
}

Object *SuperdexBodyDirectState3D::get_contact_collider_object(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), nullptr);
	return ObjectDB::get_instance(body->get_contacts()[p_contact_idx].collider_id);
}

int SuperdexBodyDirectState3D::get_contact_collider_shape(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), 0);
	return body->get_contacts()[p_contact_idx].collider_shape;
}

Vector3 SuperdexBodyDirectState3D::get_contact_collider_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_INDEX_V(p_contact_idx, get_contact_count(), Vector3());
	return body->get_contacts()[p_contact_idx].collider_velocity;
}

real_t SuperdexBodyDirectState3D::get_step() const {
	const SuperdexSpace3D *space = body->get_space();
	return space != nullptr ? space->get_last_step() : 0.0;
}

void SuperdexBodyDirectState3D::integrate_forces() {
	const real_t step = get_step();
	const Vector3 linear_velocity = get_linear_velocity() * MAX(1.0 - get_total_linear_damp() * step, 0.0);
	set_linear_velocity(linear_velocity + get_total_gravity() * step);
	set_angular_velocity(get_angular_velocity() * MAX(1.0 - get_total_angular_damp() * step, 0.0));
}

RequiredResult<PhysicsDirectSpaceState3D> SuperdexBodyDirectState3D::get_space_state() {
	SuperdexSpace3D *space = body->get_space();
	return space != nullptr ? PhysicsServer3D::get_singleton()->space_get_direct_state(space->get_rid()) : nullptr;
}
