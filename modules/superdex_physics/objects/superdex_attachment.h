/**************************************************************************/
/*  superdex_attachment.h                                                 */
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

#include "superdex_actor_group.h"

// Ties points of a deformable actor to a body, to another actor, or to a place that can move.
class SuperdexAttachment : public SuperdexSpaceObject {
	GDSOFTCLASS(SuperdexAttachment, SuperdexSpaceObject);

public:
	struct Settings {
		// Null as long as nothing should be attached.
		Ref<SuperdexActorGroup> deformable;
		int deformable_index = -1;
		// What to attach it to: a body, or an actor of a group, or `transform` if it's neither.
		RID body;
		Ref<SuperdexActorGroup> group;
		int group_index = -1;

		// Where it looks for points. Without a radius, it takes the closest one.
		Transform3D transform;
		real_t radius = 0.0;
		// Used instead if there are any.
		PackedInt32Array points;
		// It looks for points again when this changes.
		uint32_t selection = 0;

		// Superdex's own default is a hundred times higher. That takes much longer to solve for small objects.
		real_t stiffness = 1e4;
		real_t damping = 0.0;
		// Of each point, or zero without a limit.
		real_t max_force = 0.0;
		// Only for rods.
		bool keep_direction = false;
		bool exclude_collision = true;
	};

	struct State {
		uint32_t selection = 0;
		PackedInt32Array points;
		// On the deformable actor.
		Vector3 force;
	};

private:
	struct Tie {
		int point = 0;
		// Where it's attached, in the coordinates of the body or actor.
		Vector3 position;
		// Only if it's attached to a deformable actor.
		int other_point = -1;
		uint64_t constraint = 0;
		uint64_t query = 0;
	};
	// Of a segment of a rod.
	struct Direction {
		uint64_t constraint = 0;
		real_t length = 0.0;
	};
	// What the other side is right now.
	struct Target {
		// The one that constraints are attached to. Null if an anchor has to follow it.
		mochi::Actor *actor = nullptr;
		Transform3D local_transform;
		Transform3D transform;
		bool is_deformable = false;
		LocalVector<mochi::Actor *> colliders;
	};

	// Simulation.
	Settings step_settings;
	Settings applied_settings;
	SuperdexSimulation *simulation = nullptr;
	LocalVector<Tie> ties;
	LocalVector<Direction> directions;
	// The deformable actor doesn't touch these.
	LocalVector<uint64_t> ignored_actors;
	uint64_t deformable_actor = 0;
	uint64_t target_actor = 0;
	LocalVector<uint64_t> target_colliders;
	mochi::Actor *anchor = nullptr;
	Transform3D anchor_transform;
	Transform3D previous_transform;
	bool attached = false;
	State step_state;

	// Everything below is protected by this.
	mutable Mutex mutex;
	Settings settings;
	State state;

	bool _find_target(real_t p_fraction, Target &r_target) const;
	void _find_points(const Target &p_target);
	bool _is_intact(mochi::Scene *p_scene, const Target &p_target) const;
	// Returns false if it failed.
	bool _create_constraints(mochi::Scene *p_scene, const Target &p_target);
	void _attach(mochi::Scene *p_scene, const Target &p_target);
	void _detach(mochi::Scene *p_scene);
	void _update_strength(mochi::Scene *p_scene);
	real_t _get_saturation() const;

public:
	virtual void create(mochi::Scene *p_scene) override {}
	virtual void destroy(mochi::Scene *p_scene) override;
	virtual void pre_solve(SuperdexSimulation &p_simulation, mochi::Scene *p_scene, int p_index, int p_count) override;
	virtual void post_substep(mochi::Scene *p_scene, int p_index, int p_count) override;
	virtual void send_commands(int p_ticks) override;
	virtual void apply_results() override;

	/* Any thread */

	void set_settings(const Settings &p_settings);
	State get_state() const;
};
