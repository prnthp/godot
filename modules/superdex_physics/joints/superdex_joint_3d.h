/**************************************************************************/
/*  superdex_joint_3d.h                                                   */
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

#include "superdex_joint_command.h"

#include "servers/physics_3d/physics_server_3d_enums.h"

class SuperdexBody3D;
class SuperdexSpace3D;

// The game's view of a joint. The simulation only knows one kind of joint, see `SuperdexJointCommand`.
class SuperdexJoint3D {
	RID rid;
	PS3DE::JointType type = PS3DE::JOINT_TYPE_MAX;
	// Null for the world.
	SuperdexBody3D *body_a = nullptr;
	SuperdexBody3D *body_b = nullptr;
	Transform3D local_a;
	Transform3D local_b;
	bool world_is_a = false;
	SuperdexSpace3D *space = nullptr;

	// Parameters of the current type. Only 6DOF joints use more than the first axis.
	real_t params[3][PS3DE::G6DOF_JOINT_MAX] = {};
	bool flags[3][PS3DE::G6DOF_JOINT_FLAG_MAX] = {};
	bool has_drive_limit[3][2] = {};
	bool has_target_rotation = false;
	Quaternion target_rotation;

	int solver_priority = 1;
	bool collisions_disabled = false;

	void _changed();
	void _set_bodies(SuperdexBody3D *p_body_a, SuperdexBody3D *p_body_b);
	String _bodies_to_string() const;
	void _warn_if_unsupported(int p_param, real_t p_value) const;

public:
	~SuperdexJoint3D();

	void set_rid(RID p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }

	// Resets all parameters.
	void make(PS3DE::JointType p_type, SuperdexBody3D *p_body_a, const Transform3D &p_local_a, SuperdexBody3D *p_body_b, const Transform3D &p_local_b);
	void clear();
	PS3DE::JointType get_type() const { return type; }

	void set_local_a(const Transform3D &p_transform);
	const Transform3D &get_local_a() const { return world_is_a ? local_b : local_a; }
	void set_local_b(const Transform3D &p_transform);
	const Transform3D &get_local_b() const { return world_is_a ? local_a : local_b; }

	void set_param(int p_param, real_t p_value, int p_axis = 0);
	real_t get_param(int p_param, int p_axis = 0) const { return params[p_axis][p_param]; }
	void set_flag(int p_flag, bool p_enabled, int p_axis = 0);
	bool get_flag(int p_flag, int p_axis = 0) const { return flags[p_axis][p_flag]; }
	void set_target_rotation(const Quaternion &p_rotation);
	const Quaternion &get_target_rotation() const { return target_rotation; }

	void set_solver_priority(int p_priority) { solver_priority = p_priority; }
	int get_solver_priority() const { return solver_priority; }
	void set_collisions_disabled(bool p_disabled);
	bool are_collisions_disabled() const { return collisions_disabled; }

	// One of its bodies moved to another space.
	void update_space();
	void body_freed(SuperdexBody3D *p_body);

	void fill_command(SuperdexJointCommand &r_command, double p_step) const;
};
