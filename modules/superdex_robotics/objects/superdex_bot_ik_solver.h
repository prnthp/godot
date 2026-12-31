/**************************************************************************/
/*  superdex_bot_ik_solver.h                                              */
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
#include "core/object/ref_counted.h"

class SuperdexBot;

namespace superdex::robotics {
class BotIK;
}

// Finds poses in which links of a robot are where they should be. Has its own copy of the robot, whose base is at the
// origin.
class SuperdexBotIKSolver : public RefCounted {
	GDSOFTCLASS(SuperdexBotIKSolver, RefCounted);

public:
	struct Goal {
		String link;
		// Relative to the link.
		Transform3D offset;
		// Relative to the first link.
		Transform3D target;
		double position_stiffness = 0.0;
		double rotation_stiffness = 0.0;
	};

	struct Limits {
		int max_iterations = 20;
		double position_tolerance = 0.01;
		double rotation_tolerance = 0.01;
	};

private:
	superdex::robotics::BotIK *ik = nullptr;
	Ref<SuperdexBot> bot;
	HashSet<int> position_links;
	HashSet<int> rotation_links;

	void _remove_other_goals(HashSet<int> &r_links, const HashSet<int> &p_new_links, bool p_rotation);

public:
	SuperdexBotIKSolver(const Ref<SuperdexBot> &p_bot, real_t p_scale);
	virtual ~SuperdexBotIKSolver() override;

	bool is_valid() const { return ik != nullptr; }
	// Starts with a pose, and only changes joints that move links with a goal. Returns true if all goals were reached.
	bool solve(const Vector<Goal> &p_goals, const Limits &p_limits, PackedFloat64Array &r_pose);
};
