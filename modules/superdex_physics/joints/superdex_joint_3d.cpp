/**************************************************************************/
/*  superdex_joint_3d.cpp                                                 */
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

#include "superdex_joint_3d.h"

#include "../objects/superdex_body_3d.h"
#include "../spaces/superdex_space_3d.h"
#include "../superdex_project_settings.h"

// These match the joint nodes.
static real_t get_default_param(PS3DE::JointType p_type, int p_param) {
	switch (p_type) {
		case PS3DE::JOINT_TYPE_PIN: {
			static constexpr real_t VALUES[] = { 0.3, 1.0, 0.0 };
			return VALUES[p_param];
		}
		case PS3DE::JOINT_TYPE_HINGE: {
			static constexpr real_t VALUES[] = { 0.3, Math::PI * 0.5, -Math::PI * 0.5, 0.3, 0.9, 1.0, 1.0, 1.0 };
			static_assert(std_size(VALUES) == PS3DE::HINGE_JOINT_MAX);
			return VALUES[p_param];
		}
		case PS3DE::JOINT_TYPE_SLIDER: {
			static constexpr real_t VALUES[] = {
				1.0, -1.0, 1.0, 0.7, 1.0, 1.0, 0.7, 0.0, 1.0, 0.7, 1.0,
				0.0, 0.0, 1.0, 0.7, 0.0, 1.0, 0.7, 1.0, 1.0, 0.7, 1.0
			};
			static_assert(std_size(VALUES) == PS3DE::SLIDER_JOINT_MAX);
			return VALUES[p_param];
		}
		case PS3DE::JOINT_TYPE_CONE_TWIST: {
			static constexpr real_t VALUES[] = { Math::PI * 0.25, Math::PI, 0.3, 0.8, 1.0 };
			static_assert(std_size(VALUES) == PS3DE::CONE_TWIST_MAX);
			return VALUES[p_param];
		}
		case PS3DE::JOINT_TYPE_6DOF: {
			static constexpr real_t VALUES[] = {
				0.0, 0.0, 0.7, 0.5, 1.0, 0.0, 0.0, 0.01, 0.01, 0.0,
				0.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.5, 0.0, 300.0, 0.0, 0.0, 0.0,
				FLT_MAX, FLT_MAX
			};
			static_assert(std_size(VALUES) == PS3DE::G6DOF_JOINT_MAX);
			return VALUES[p_param];
		}
		default:
			return 0.0;
	}
}

static int get_param_count(PS3DE::JointType p_type) {
	switch (p_type) {
		case PS3DE::JOINT_TYPE_PIN:
			return PS3DE::PIN_JOINT_IMPULSE_CLAMP + 1;
		case PS3DE::JOINT_TYPE_HINGE:
			return PS3DE::HINGE_JOINT_MAX;
		case PS3DE::JOINT_TYPE_SLIDER:
			return PS3DE::SLIDER_JOINT_MAX;
		case PS3DE::JOINT_TYPE_CONE_TWIST:
			return PS3DE::CONE_TWIST_MAX;
		case PS3DE::JOINT_TYPE_6DOF:
			return PS3DE::G6DOF_JOINT_MAX;
		default:
			return 0;
	}
}

static bool is_param_supported(PS3DE::JointType p_type, int p_param) {
	switch (p_type) {
		case PS3DE::JOINT_TYPE_HINGE:
			return p_param == PS3DE::HINGE_JOINT_LIMIT_UPPER || p_param == PS3DE::HINGE_JOINT_LIMIT_LOWER ||
					p_param == PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY || p_param == PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE;
		case PS3DE::JOINT_TYPE_SLIDER:
			return p_param == PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER || p_param == PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER ||
					p_param == PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_UPPER || p_param == PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_LOWER;
		case PS3DE::JOINT_TYPE_CONE_TWIST:
			return p_param == PS3DE::CONE_TWIST_JOINT_SWING_SPAN || p_param == PS3DE::CONE_TWIST_JOINT_TWIST_SPAN;
		case PS3DE::JOINT_TYPE_6DOF:
			switch (p_param) {
				case PS3DE::G6DOF_JOINT_LINEAR_LIMIT_SOFTNESS:
				case PS3DE::G6DOF_JOINT_LINEAR_RESTITUTION:
				case PS3DE::G6DOF_JOINT_LINEAR_DAMPING:
				case PS3DE::G6DOF_JOINT_ANGULAR_LIMIT_SOFTNESS:
				case PS3DE::G6DOF_JOINT_ANGULAR_DAMPING:
				case PS3DE::G6DOF_JOINT_ANGULAR_RESTITUTION:
				case PS3DE::G6DOF_JOINT_ANGULAR_FORCE_LIMIT:
				case PS3DE::G6DOF_JOINT_ANGULAR_ERP:
					return false;
				default:
					return true;
			}
		default:
			return false;
	}
}

SuperdexJoint3D::~SuperdexJoint3D() {
	clear();
}

void SuperdexJoint3D::_changed() {
	if (space != nullptr) {
		space->joint_changed(this);
	}
}

String SuperdexJoint3D::_bodies_to_string() const {
	return vformat("'%s' and '%s'", body_a != nullptr ? body_a->to_string() : "<World>", body_b != nullptr ? body_b->to_string() : "<World>");
}

void SuperdexJoint3D::_warn_if_unsupported(int p_param, real_t p_value) const {
	if (!is_param_supported(type, p_param) && !Math::is_equal_approx(p_value, get_default_param(type, p_param))) {
		WARN_PRINT(vformat("Superdex physics doesn't support the bias, softness, restitution, relaxation and damping of joints, so they will be ignored for the joint between %s.", _bodies_to_string()));
	}
}

void SuperdexJoint3D::_set_bodies(SuperdexBody3D *p_body_a, SuperdexBody3D *p_body_b) {
	if (collisions_disabled && body_a != nullptr && body_b != nullptr) {
		body_a->remove_exception(body_b->get_rid());
		body_b->remove_exception(body_a->get_rid());
	}
	for (SuperdexBody3D *body : { body_a, body_b }) {
		if (body != nullptr) {
			body->remove_joint(this);
			body->wake_up();
		}
	}
	body_a = p_body_a;
	body_b = p_body_b;
	for (SuperdexBody3D *body : { body_a, body_b }) {
		if (body != nullptr) {
			body->add_joint(this);
			body->wake_up();
		}
	}
	if (collisions_disabled && body_a != nullptr && body_b != nullptr) {
		body_a->add_exception(body_b->get_rid());
		body_b->add_exception(body_a->get_rid());
	}
}

void SuperdexJoint3D::update_space() {
	SuperdexSpace3D *new_space = nullptr;
	if (type != PS3DE::JOINT_TYPE_MAX) {
		if (body_a == nullptr || body_b == nullptr) {
			new_space = body_a != nullptr ? body_a->get_space() : (body_b != nullptr ? body_b->get_space() : nullptr);
		} else if (body_a->get_space() == body_b->get_space()) {
			new_space = body_a->get_space();
		}
	}
	if (new_space == space) {
		return;
	}
	if (space != nullptr) {
		space->remove_joint(this);
	}
	space = new_space;
	if (space != nullptr) {
		space->add_joint(this);
	}
}

void SuperdexJoint3D::make(PS3DE::JointType p_type, SuperdexBody3D *p_body_a, const Transform3D &p_local_a, SuperdexBody3D *p_body_b, const Transform3D &p_local_b) {
	type = p_type;
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < get_param_count(type); j++) {
			params[i][j] = get_default_param(type, j);
		}
		for (bool &flag : flags[i]) {
			flag = false;
		}
		if (type == PS3DE::JOINT_TYPE_6DOF) {
			flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT] = true;
			flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT] = true;
		}
		has_drive_limit[i][0] = false;
		has_drive_limit[i][1] = false;
	}
	has_target_rotation = false;
	target_rotation = Quaternion();

	// The nodes always leave out the second body. Limits are easier to understand if it's the world that
	// they are relative to.
	world_is_a = p_body_b == nullptr && SuperdexProjectSettings::joint_world_node == SuperdexProjectSettings::JOINT_WORLD_NODE_A;
	local_a = (world_is_a ? p_local_b : p_local_a).orthonormalized();
	local_b = (world_is_a ? p_local_a : p_local_b).orthonormalized();
	_set_bodies(world_is_a ? p_body_b : p_body_a, world_is_a ? p_body_a : p_body_b);
	update_space();
	_changed();
}

void SuperdexJoint3D::clear() {
	_set_bodies(nullptr, nullptr);
	type = PS3DE::JOINT_TYPE_MAX;
	update_space();
}

void SuperdexJoint3D::body_freed(SuperdexBody3D *p_body) {
	// The other body stays attached to nothing, until the joint is made again.
	clear();
}

void SuperdexJoint3D::set_local_a(const Transform3D &p_transform) {
	(world_is_a ? local_b : local_a) = p_transform;
	_changed();
}

void SuperdexJoint3D::set_local_b(const Transform3D &p_transform) {
	(world_is_a ? local_a : local_b) = p_transform;
	_changed();
}

void SuperdexJoint3D::set_param(int p_param, real_t p_value, int p_axis) {
	ERR_FAIL_INDEX(p_param, get_param_count(type));
	_warn_if_unsupported(p_param, p_value);
	if (type == PS3DE::JOINT_TYPE_6DOF) {
		// Nodes only send it if it was changed, and otherwise the motor's own limit applies.
		has_drive_limit[p_axis][0] = has_drive_limit[p_axis][0] || p_param == PS3DE::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT;
		has_drive_limit[p_axis][1] = has_drive_limit[p_axis][1] || p_param == PS3DE::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT;
	}
	if (params[p_axis][p_param] != p_value) {
		params[p_axis][p_param] = p_value;
		_changed();
	}
}

void SuperdexJoint3D::set_flag(int p_flag, bool p_enabled, int p_axis) {
	ERR_FAIL_INDEX(p_flag, (int)PS3DE::G6DOF_JOINT_FLAG_MAX);
	if (flags[p_axis][p_flag] != p_enabled) {
		flags[p_axis][p_flag] = p_enabled;
		_changed();
	}
}

void SuperdexJoint3D::set_target_rotation(const Quaternion &p_rotation) {
	has_target_rotation = true;
	target_rotation = p_rotation;
	_changed();
}

void SuperdexJoint3D::set_collisions_disabled(bool p_disabled) {
	collisions_disabled = p_disabled;
	if (body_a == nullptr || body_b == nullptr) {
		return;
	}
	if (collisions_disabled) {
		body_a->add_exception(body_b->get_rid());
		body_b->add_exception(body_a->get_rid());
	} else {
		body_a->remove_exception(body_b->get_rid());
		body_b->remove_exception(body_a->get_rid());
	}
}

static void lock_axis(SuperdexJointCommand::Axis &r_axis) {
	r_axis.limited = true;
	r_axis.lower = 0.0;
	r_axis.upper = 0.0;
}

static void limit_axis(SuperdexJointCommand::Axis &r_axis, real_t p_lower, real_t p_upper) {
	// Like in other engines, there's no limit if they are the wrong way around.
	r_axis.limited = p_lower <= p_upper;
	r_axis.lower = p_lower;
	r_axis.upper = p_upper;
}

void SuperdexJoint3D::fill_command(SuperdexJointCommand &r_command, double p_step) const {
	r_command.joint = rid;
	r_command.body_a = body_a != nullptr ? body_a->get_rid() : RID();
	r_command.body_b = body_b != nullptr ? body_b->get_rid() : RID();
	r_command.local_a = local_a;
	r_command.local_b = local_b;

	if (type != PS3DE::JOINT_TYPE_6DOF) {
		for (SuperdexJointCommand::Axis &axis : r_command.linear) {
			lock_axis(axis);
		}
	}
	const real_t *values = params[0];
	switch (type) {
		case PS3DE::JOINT_TYPE_HINGE: {
			lock_axis(r_command.angular[0]);
			lock_axis(r_command.angular[1]);
			SuperdexJointCommand::Axis &axis = r_command.angular[2];
			if (flags[0][PS3DE::HINGE_JOINT_FLAG_USE_LIMIT]) {
				limit_axis(axis, -values[PS3DE::HINGE_JOINT_LIMIT_UPPER], -values[PS3DE::HINGE_JOINT_LIMIT_LOWER]);
			}
			axis.motor = flags[0][PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR];
			axis.motor_velocity = -values[PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY];
			axis.max_force = values[PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE] / p_step;
		} break;
		case PS3DE::JOINT_TYPE_SLIDER: {
			limit_axis(r_command.linear[0], values[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER], values[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER]);
			limit_axis(r_command.angular[0], -values[PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_UPPER], -values[PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_LOWER]);
			lock_axis(r_command.angular[1]);
			lock_axis(r_command.angular[2]);
		} break;
		case PS3DE::JOINT_TYPE_CONE_TWIST: {
			const real_t twist = values[PS3DE::CONE_TWIST_JOINT_TWIST_SPAN];
			limit_axis(r_command.angular[0], -twist, twist);
			r_command.cone_angle = values[PS3DE::CONE_TWIST_JOINT_SWING_SPAN];
		} break;
		case PS3DE::JOINT_TYPE_6DOF: {
			Vector3 angles;
			for (int i = 0; i < 3; i++) {
				SuperdexJointCommand::Axis &linear = r_command.linear[i];
				values = params[i];
				if (flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT]) {
					limit_axis(linear, values[PS3DE::G6DOF_JOINT_LINEAR_LOWER_LIMIT], values[PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT]);
				}
				linear.motor = flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR];
				linear.motor_velocity = values[PS3DE::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY];
				linear.spring = flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING];
				linear.stiffness = values[PS3DE::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS];
				linear.damping = values[PS3DE::G6DOF_JOINT_LINEAR_SPRING_DAMPING];
				if (has_drive_limit[i][0]) {
					linear.max_force = values[PS3DE::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT];
				} else if (linear.motor) {
					linear.max_force = values[PS3DE::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT];
				}
				r_command.target_position[i] = values[PS3DE::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT];

				SuperdexJointCommand::Axis &angular = r_command.angular[i];
				if (flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
					limit_axis(angular, -values[PS3DE::G6DOF_JOINT_ANGULAR_UPPER_LIMIT], -values[PS3DE::G6DOF_JOINT_ANGULAR_LOWER_LIMIT]);
				}
				angular.motor = flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR];
				angular.motor_velocity = -values[PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY];
				angular.spring = flags[i][PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING];
				angular.stiffness = values[PS3DE::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS];
				angular.damping = values[PS3DE::G6DOF_JOINT_ANGULAR_SPRING_DAMPING];
				if (has_drive_limit[i][1]) {
					angular.max_force = values[PS3DE::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT];
				} else if (angular.motor) {
					angular.max_force = values[PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT];
				}
				angles[i] = -values[PS3DE::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT];
			}
			if (has_target_rotation) {
				// It's the rotation of one body relative to the other.
				r_command.target_rotation = local_a.basis.transposed() * Basis(target_rotation.normalized()) * local_b.basis;
			} else {
				r_command.target_rotation = Basis::from_euler(angles, EulerOrder::ZYX);
			}
		} break;
		default: {
		} break;
	}
}
