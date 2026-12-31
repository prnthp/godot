/**************************************************************************/
/*  superdex_bot_ik_3d.cpp                                                */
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

#include "superdex_bot_ik_3d.h"

#include "superdex_bot_3d.h"
#include "superdex_ik_goal_3d.h"

#include "core/config/engine.h"
#include "core/object/class_db.h"

SuperdexBot3D *SuperdexBotIK3D::get_bot() const {
	return Object::cast_to<SuperdexBot3D>(get_parent());
}

void SuperdexBotIK3D::_update_processing() {
	set_physics_process_internal(active && is_inside_tree() && !Engine::get_singleton()->is_editor_hint());
}

void SuperdexBotIK3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			_update_processing();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			solver.unref();
			solver_bot.unref();
			goals_reached = false;
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			solve();
		} break;
	}
}

void SuperdexBotIK3D::set_active(bool p_active) {
	active = p_active;
	_update_processing();
}

void SuperdexBotIK3D::set_max_iterations(int p_iterations) {
	ERR_FAIL_COND(p_iterations < 1);
	limits.max_iterations = p_iterations;
}

void SuperdexBotIK3D::set_position_tolerance(double p_tolerance) {
	ERR_FAIL_COND(p_tolerance <= 0.0);
	limits.position_tolerance = p_tolerance;
}

void SuperdexBotIK3D::set_rotation_tolerance(double p_tolerance) {
	ERR_FAIL_COND(p_tolerance <= 0.0);
	limits.rotation_tolerance = p_tolerance;
}

bool SuperdexBotIK3D::solve() {
	goals_reached = false;
	SuperdexBot3D *bot = get_bot();
	if (bot == nullptr || !bot->is_inside_tree() || bot->get_bot().is_null() || bot->get_bot()->is_empty()) {
		return false;
	}
	const real_t scale = bot->get_simulation_scale();
	if (solver.is_null() || solver_bot != bot->get_bot() || solver_scale != scale) {
		solver_bot = bot->get_bot();
		solver_scale = scale;
		solver = Ref<SuperdexBotIKSolver>(memnew(SuperdexBotIKSolver(solver_bot, scale)));
	}
	if (!solver->is_valid()) {
		return false;
	}

	const Transform3D from_global = bot->get_base_transform().affine_inverse();
	Vector<SuperdexBotIKSolver::Goal> goals;
	for (int i = 0; i < get_child_count(); i++) {
		const SuperdexIKGoal3D *node = Object::cast_to<SuperdexIKGoal3D>(get_child(i));
		if (node == nullptr || !node->is_enabled()) {
			continue;
		}
		SuperdexBotIKSolver::Goal goal;
		goal.link = node->get_link();
		goal.offset = node->get_offset().orthonormalized();
		goal.target = from_global * node->get_global_transform().orthonormalized();
		goal.position_stiffness = node->get_position_stiffness();
		goal.rotation_stiffness = node->get_rotation_stiffness();
		goals.push_back(goal);
	}
	if (goals.is_empty()) {
		return false;
	}
	PackedFloat64Array pose = bot->get_target_positions();
	goals_reached = solver->solve(goals, limits, pose);
	bot->set_target_positions(pose);
	return goals_reached;
}

PackedStringArray SuperdexBotIK3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (get_bot() == nullptr) {
		warnings.push_back(RTR("SuperdexBotIK3D only works as a child of a SuperdexBot3D node."));
	}
	bool has_goal = false;
	for (int i = 0; i < get_child_count(); i++) {
		has_goal = has_goal || Object::cast_to<SuperdexIKGoal3D>(get_child(i)) != nullptr;
	}
	if (!has_goal) {
		warnings.push_back(RTR("This node needs SuperdexIKGoal3D nodes as children, which are where the robot's links should go."));
	}
	return warnings;
}

void SuperdexBotIK3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_active", "active"), &SuperdexBotIK3D::set_active);
	ClassDB::bind_method(D_METHOD("is_active"), &SuperdexBotIK3D::is_active);
	ClassDB::bind_method(D_METHOD("set_max_iterations", "iterations"), &SuperdexBotIK3D::set_max_iterations);
	ClassDB::bind_method(D_METHOD("get_max_iterations"), &SuperdexBotIK3D::get_max_iterations);
	ClassDB::bind_method(D_METHOD("set_position_tolerance", "tolerance"), &SuperdexBotIK3D::set_position_tolerance);
	ClassDB::bind_method(D_METHOD("get_position_tolerance"), &SuperdexBotIK3D::get_position_tolerance);
	ClassDB::bind_method(D_METHOD("set_rotation_tolerance", "tolerance"), &SuperdexBotIK3D::set_rotation_tolerance);
	ClassDB::bind_method(D_METHOD("get_rotation_tolerance"), &SuperdexBotIK3D::get_rotation_tolerance);
	ClassDB::bind_method(D_METHOD("solve"), &SuperdexBotIK3D::solve);
	ClassDB::bind_method(D_METHOD("are_goals_reached"), &SuperdexBotIK3D::are_goals_reached);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "active"), "set_active", "is_active");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_iterations", PROPERTY_HINT_RANGE, "1,100,or_greater"), "set_max_iterations", "get_max_iterations");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "position_tolerance", PROPERTY_HINT_RANGE, "0.0001,0.1,0.0001,or_greater,suffix:m"), "set_position_tolerance", "get_position_tolerance");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rotation_tolerance", PROPERTY_HINT_RANGE, "0.05,10,0.01,or_greater,radians_as_degrees"), "set_rotation_tolerance", "get_rotation_tolerance");
}
