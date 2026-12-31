/**************************************************************************/
/*  superdex_simulation_objects.h                                         */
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

// Only include this from the simulation's .cpp files.

#include "../misc/superdex_conversions.h"
#include "superdex_simulation.h"

#include "core/error/error_macros.h"

#include <string>

#define CHECK_SUPERDEX(m_error, m_body, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s for '%s': %s", m_what, m_body->name, m_error.GetDescription()))

struct SuperdexSimulation::Body {
	RID rid;
	String name;
	PS3DE::BodyMode mode = PS3DE::BODY_MODE_STATIC;

	// Colliding actors, and where they are in the body. If dynamic, `root` moves them all: it's either
	// the only one, or an articulation whose links are welded together.
	LocalVector<mochi::Actor *> actors;
	LocalVector<Transform3D> local_transforms;
	LocalVector<int> shape_indices;
	LocalVector<mochi::QueryHandle> contact_queries;
	int max_contacts = 0;
	mochi::Actor *root = nullptr;
	mochi::Actor *root_link = nullptr;
	// Locks one or two rotation axes.
	mochi::Constraint *rotation_lock = nullptr;
	Transform3D root_local_transform;
	bool welded = false;

	SuperdexMassProperties mass_properties;
	uint32_t locked_axes = 0;
	HashSet<RID> exceptions;
	uint32_t collision_layer = 0;
	uint32_t collision_mask = 0;

	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	Transform3D transform;
	Transform3D previous_transform; // Where a kinematic body moves from.
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	bool moving = false;

	Vector3 force;
	Vector3 torque;
	Vector3 impulse;
	Vector3 torque_impulse;
	// From joints, for the next substep.
	Vector3 joint_force;
	Vector3 joint_torque;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	Vector3 applied_force;
	Vector3 applied_torque;

	bool can_sleep = true;
	bool sleeping = false;
	double time_at_rest = 0.0;

	bool is_dynamic() const { return mode >= PS3DE::BODY_MODE_RIGID; }
	Transform3D get_actor_transform(uint32_t p_index) const { return transform * local_transforms[p_index]; }
};

struct SuperdexSimulation::Joint {
	struct Side {
		Body *body = nullptr; // Null for the world.
		mochi::Actor *actor = nullptr;
		// Follows static and kinematic bodies, because constraints need something that can move.
		mochi::Actor *anchor = nullptr;
		Transform3D anchor_transform;
	};

	SuperdexJointCommand command;
	Side sides[2];
	LocalVector<mochi::Constraint *> constraints;
	// Light actors in between, each of which slides along one axis of the one before it.
	LocalVector<mochi::Actor *> sliders;
	bool needs_build = true;

	// A motor that turns around the only free axis. It's part of the solver, so it can move any load.
	mochi::Constraint *motor = nullptr;
	int motor_axis = -1;
	Vector3 motor_local_axis; // In the first actor.
	double motor_inertia = 0.0;

	// What the motors need to keep their velocity against other forces.
	double steady_forces[6] = {};
};
