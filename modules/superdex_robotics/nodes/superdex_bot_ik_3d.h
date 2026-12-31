/**************************************************************************/
/*  superdex_bot_ik_3d.h                                                  */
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

#include "../objects/superdex_bot_ik_solver.h"

#include "scene/3d/node_3d.h"

class SuperdexBot3D;

// Moves the targets of a robot's joints, so that its links get to the goals that are children of this.
class SuperdexBotIK3D : public Node3D {
	GDCLASS(SuperdexBotIK3D, Node3D);

	bool active = true;
	SuperdexBotIKSolver::Limits limits;

	Ref<SuperdexBotIKSolver> solver;
	// What the solver was made for.
	Ref<SuperdexBot> solver_bot;
	real_t solver_scale = 0.0;
	bool goals_reached = false;

	void _update_processing();

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	// The parent, or null if that isn't a robot.
	SuperdexBot3D *get_bot() const;

	void set_active(bool p_active);
	bool is_active() const { return active; }
	void set_max_iterations(int p_iterations);
	int get_max_iterations() const { return limits.max_iterations; }
	void set_position_tolerance(double p_tolerance);
	double get_position_tolerance() const { return limits.position_tolerance; }
	void set_rotation_tolerance(double p_tolerance);
	double get_rotation_tolerance() const { return limits.rotation_tolerance; }

	// Happens before every physics step while it's active.
	bool solve();
	// About the pose that was found, not the one that the robot is in.
	bool are_goals_reached() const { return goals_reached; }

	virtual PackedStringArray get_configuration_warnings() const override;
};
