/**************************************************************************/
/*  superdex_space_object.h                                               */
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

#include "core/object/object_id.h"
#include "core/object/ref_counted.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"

#include <functional>

namespace mochi {
class Actor;
class Scene;
} // namespace mochi

class SuperdexSimulation;

// Something that isn't a Godot body but is simulated in the same space, so that they affect each other.
class SuperdexSpaceObject : public RefCounted {
	GDSOFTCLASS(SuperdexSpaceObject, RefCounted);

public:
	struct ContactFilter {
		uint32_t layer = 1;
		uint32_t mask = 1;
		// Bodies and other objects.
		HashSet<RID> exceptions;
	};

	// What an actor belongs to.
	struct Collider {
		RID rid;
		ObjectID id;
		int shape = 0;
	};

private:
	// Only used by the simulation.
	friend class SuperdexSimulation;
	bool created = false;
	uint64_t applied_layers = 0;
	// The actors that it currently ignores.
	HashSet<uint64_t> applied_exceptions;

protected:
	// Set this when there are new actors.
	bool actors_changed = true;

public:
	// These are called by the simulation, never at the same time as `send_commands` or `apply_results`.
	virtual void create(mochi::Scene *p_scene) = 0;
	virtual void destroy(mochi::Scene *p_scene) = 0;
	virtual void pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {}
	// After all actors were moved and changed, for what depends on more than one object.
	virtual void pre_solve(SuperdexSimulation &p_simulation, mochi::Scene *p_scene, int p_index, int p_count) {}
	virtual void post_substep(mochi::Scene *p_scene, int p_index, int p_count) {}
	virtual void post_step(mochi::Scene *p_scene, double p_duration) {}

	// What its actors collide with, or null if they decide that themselves. Also called by the simulation.
	virtual const ContactFilter *get_contact_filter() const { return nullptr; }
	virtual void get_actors(LocalVector<mochi::Actor *> &r_actors) const {}
	virtual RID get_rid() const { return RID(); }

	// Called by the physics server around everything below. `exit_space` can come without `enter_space`.
	virtual void enter_space(RID p_space) {}
	virtual void exit_space() {}
	// Called by the physics server right before a step starts and after it finished.
	virtual void send_commands(int p_ticks) {}
	virtual void apply_results() {}
	// Tells what queries call the actor with this handle. Returns false if it's not one of its actors.
	virtual bool find_collider(uint64_t p_actor, RID &r_collider, ObjectID &r_collider_id) const { return false; }
	// Called after `apply_results`, since the simulation only knows the handles of actors that touch each other.
	virtual void find_contact_colliders(const std::function<bool(uint64_t, Collider &)> &p_find) {}
	// Called on the main thread when it's safe to update nodes.
	virtual void call_queries() {}
};
