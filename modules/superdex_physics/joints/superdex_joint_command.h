/**************************************************************************/
/*  superdex_joint_command.h                                              */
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

#include "core/math/transform_3d.h"
#include "core/templates/rid.h"

#include <cfloat>

// Describes any joint to the simulation as six axes along and around which body B can move relative to
// frame A. Godot measures angles the other way around, so its limits and velocities have to be negated.
struct SuperdexJointCommand {
	struct Axis {
		// Locked if both are the same.
		bool limited = false;
		real_t lower = 0.0;
		real_t upper = 0.0;

		bool motor = false;
		real_t motor_velocity = 0.0;
		bool spring = false;
		real_t stiffness = 0.0;
		real_t damping = 0.0;
		// Limits the force or torque of the motor and spring.
		real_t max_force = FLT_MAX;

		bool is_locked() const { return limited && lower == upper; }
		bool is_driven() const { return motor || spring; }
		bool has_same_limits(const Axis &p_other) const {
			return limited == p_other.limited && (!limited || (lower == p_other.lower && upper == p_other.upper));
		}
	};

	RID joint;
	// Invalid for the world.
	RID body_a;
	RID body_b;
	// The joint's frame relative to each body.
	Transform3D local_a;
	Transform3D local_b;

	Axis linear[3];
	Axis angular[3];
	// The maximum angle between both X axes. Negative if there is no such limit.
	real_t cone_angle = -1.0;
	// Where the springs pull frame B to, relative to frame A.
	Vector3 target_position;
	Basis target_rotation;
};
