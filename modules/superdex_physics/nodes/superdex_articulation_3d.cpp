/**************************************************************************/
/*  superdex_articulation_3d.cpp                                          */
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

#include "superdex_articulation_3d.h"

#include "core/object/class_db.h"

int SuperdexArticulation3D::get_joint_count() const {
	return is_active() ? group->get_info(index).joints.size() : 0;
}

String SuperdexArticulation3D::get_joint_name(int p_joint) const {
	ERR_FAIL_INDEX_V(p_joint, get_joint_count(), String());
	return group->get_info(index).joints[p_joint].name;
}

int SuperdexArticulation3D::find_joint(const String &p_name) const {
	if (is_active()) {
		const SuperdexActorGroup::ActorInfo info = group->get_info(index);
		for (uint32_t i = 0; i < info.joints.size(); i++) {
			if (info.joints[i].name == p_name) {
				return i;
			}
		}
	}
	return -1;
}

int SuperdexArticulation3D::get_joint_first_dof(int p_joint) const {
	ERR_FAIL_INDEX_V(p_joint, get_joint_count(), -1);
	return group->get_info(index).joints[p_joint].first_dof;
}

int SuperdexArticulation3D::get_joint_dof_count(int p_joint) const {
	ERR_FAIL_INDEX_V(p_joint, get_joint_count(), 0);
	const SuperdexActorGroup::Joint joint = group->get_info(index).joints[p_joint];
	return joint.translation_dofs + joint.rotation_dofs;
}

int SuperdexArticulation3D::get_dof_count() const {
	return is_active() ? group->get_info(index).dof_count : 0;
}

PackedFloat64Array SuperdexArticulation3D::get_dof_lower_limits() const {
	PackedFloat64Array limits;
	if (is_active()) {
		const SuperdexActorGroup::ActorInfo info = group->get_info(index);
		for (const SuperdexActorGroup::Joint &joint : info.joints) {
			limits.append_array(joint.lower_limits);
		}
	}
	return limits;
}

PackedFloat64Array SuperdexArticulation3D::get_dof_upper_limits() const {
	PackedFloat64Array limits;
	if (is_active()) {
		const SuperdexActorGroup::ActorInfo info = group->get_info(index);
		for (const SuperdexActorGroup::Joint &joint : info.joints) {
			limits.append_array(joint.upper_limits);
		}
	}
	return limits;
}

#define CHECK_VALUES(m_values) \
	ERR_FAIL_COND_MSG(!is_active(), "The articulation doesn't exist yet. Wait until it's active."); \
	ERR_FAIL_COND_MSG(m_values.size() != get_dof_count(), vformat("Expected one value for each of the %d degrees of freedom, but got %d.", get_dof_count(), m_values.size()));

void SuperdexArticulation3D::set_dof_positions(const PackedFloat64Array &p_positions) {
	CHECK_VALUES(p_positions);
	group->set_dof_positions(index, p_positions);
}

void SuperdexArticulation3D::set_dof_velocities(const PackedFloat64Array &p_velocities) {
	CHECK_VALUES(p_velocities);
	group->set_dof_velocities(index, p_velocities);
}

void SuperdexArticulation3D::set_dof_forces(const PackedFloat64Array &p_forces) {
	CHECK_VALUES(p_forces);
	group->set_dof_forces(index, p_forces);
}

void SuperdexArticulation3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_joint_count"), &SuperdexArticulation3D::get_joint_count);
	ClassDB::bind_method(D_METHOD("get_joint_name", "joint"), &SuperdexArticulation3D::get_joint_name);
	ClassDB::bind_method(D_METHOD("find_joint", "name"), &SuperdexArticulation3D::find_joint);
	ClassDB::bind_method(D_METHOD("get_joint_first_dof", "joint"), &SuperdexArticulation3D::get_joint_first_dof);
	ClassDB::bind_method(D_METHOD("get_joint_dof_count", "joint"), &SuperdexArticulation3D::get_joint_dof_count);
	ClassDB::bind_method(D_METHOD("get_dof_count"), &SuperdexArticulation3D::get_dof_count);
	ClassDB::bind_method(D_METHOD("get_dof_lower_limits"), &SuperdexArticulation3D::get_dof_lower_limits);
	ClassDB::bind_method(D_METHOD("get_dof_upper_limits"), &SuperdexArticulation3D::get_dof_upper_limits);
	ClassDB::bind_method(D_METHOD("set_dof_positions", "positions"), &SuperdexArticulation3D::set_dof_positions);
	ClassDB::bind_method(D_METHOD("get_dof_positions"), &SuperdexArticulation3D::get_dof_positions);
	ClassDB::bind_method(D_METHOD("set_dof_velocities", "velocities"), &SuperdexArticulation3D::set_dof_velocities);
	ClassDB::bind_method(D_METHOD("get_dof_velocities"), &SuperdexArticulation3D::get_dof_velocities);
	ClassDB::bind_method(D_METHOD("set_dof_forces", "forces"), &SuperdexArticulation3D::set_dof_forces);
}
