/**************************************************************************/
/*  superdex_space_3d.h                                                   */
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

#include "superdex_simulation.h"

#include "core/os/semaphore.h"

namespace mochi {
class AsyncScene;
} // namespace mochi

class PhysicsServer3D;
class SuperdexBody3D;
class SuperdexJoint3D;

// How the simulation is doing. Times are in seconds.
struct SuperdexSpaceStatistics {
	// How long the last step took for each physics tick, and how much of that is spent in the solver.
	double tick_time = 0.0;
	double solver_time = 0.0;
	double simulated_time = 0.0;
	uint64_t steps = 0;
	int solver_iterations = 0;
	int actors = 0;
	int constraints = 0;
	// Ticks that the simulation was too slow for.
	uint64_t skipped_ticks = 0;
};

// A Godot physics space, simulated by one Superdex scene.
//
// Every physics tick sends the changes since the last step to the simulation, which steps on one of
// Superdex's threads. When it's done, the results are copied back at the start of a tick. A tick that
// finds the previous step still running waits for it, unless stepping is async: then the next step makes
// up for it, as far as the simulation is fast enough for that. Otherwise the simulation slows down, but
// the game doesn't. Both give the same results as long as every tick finds the previous step finished.
class SuperdexSpace3D {
	RID rid;
	bool active = false;

	mochi::AsyncScene *scene = nullptr;
	SuperdexSimulation simulation;
	// Only touched by the simulation while a step is running.
	SuperdexStep step_data;
	LocalVector<SuperdexBodyState> states;
	bool stepping = false;
	Semaphore step_finished;
	// Even with async stepping, because the step creates something that others could already rely on.
	bool must_wait = false;

	double last_step = 0.0;
	int ticks_since_step = 0;
	uint64_t steps_finished = 0;
	uint64_t ticks_skipped = 0;
	// How long the simulation took for one tick, in seconds.
	double tick_cost = 0.0;
	SuperdexSpaceStatistics statistics;

	// Changed on the main thread.
	SafeFlag paused;
	SafeNumeric<int> requested_ticks;
	SafeFlag bodies_not_drawn;

	Vector3 gravity_direction = Vector3(0, -1, 0);
	real_t gravity = 9.8;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	bool gravity_changed = true;
	// Not set yet.
	int integration_method = -1;
	int max_solver_iterations = -1;

	HashMap<RID, SuperdexBody3D *> bodies;
	HashSet<SuperdexBody3D *> changed_bodies;
	LocalVector<RID> removed_bodies;
	HashSet<SuperdexJoint3D *> changed_joints;
	LocalVector<RID> removed_joints;
	int max_debug_contacts = 0;
	// Bodies with new results that the game doesn't know about yet.
	HashSet<RID> updated_bodies;
	std::vector<std::function<void(mochi::Scene *)>> callbacks;

	// Nodes add and remove these on the main thread, while the space can be used by a physics thread.
	Mutex objects_mutex;
	LocalVector<Ref<SuperdexSpaceObject>> objects;
	LocalVector<Ref<SuperdexSpaceObject>> new_objects;
	LocalVector<Ref<SuperdexSpaceObject>> removed_objects;

	void _wait_before_closing();
	void _apply_results();

public:
	~SuperdexSpace3D();

	void set_rid(RID p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }
	void set_active(bool p_active) { active = p_active; }
	bool is_active() const { return active; }

	void set_param(PS3DE::AreaParameter p_param, const Variant &p_value);
	Variant get_param(PS3DE::AreaParameter p_param) const;
	Vector3 get_gravity() const { return gravity_direction * gravity; }
	real_t get_linear_damp() const { return linear_damp; }
	real_t get_angular_damp() const { return angular_damp; }

	void add_body(SuperdexBody3D *p_body);
	void remove_body(SuperdexBody3D *p_body);
	void body_changed(SuperdexBody3D *p_body);
	void add_joint(SuperdexJoint3D *p_joint) { changed_joints.insert(p_joint); }
	void remove_joint(SuperdexJoint3D *p_joint);
	void joint_changed(SuperdexJoint3D *p_joint);
	int get_active_body_count() const;

	void set_max_debug_contacts(int p_count);
	int get_max_debug_contacts() const { return max_debug_contacts; }
	Vector<Vector3> get_debug_contacts() const;
	void update_area_effects(PhysicsServer3D *p_query_server, bool p_has_effects);

	// Can be called on any thread.
	void add_object(const Ref<SuperdexSpaceObject> &p_object);
	void remove_object(const Ref<SuperdexSpaceObject> &p_object);

	// Runs a function on the simulation's thread at the start of the next step.
	void queue_callback(const std::function<void(mochi::Scene *)> &p_callback) { callbacks.push_back(p_callback); }

	// Runs a function on the simulation's thread as soon as possible, but not during a step. It may never run
	// if the space is freed before that.
	void run_command(const std::function<void(mochi::Scene *)> &p_command);

	// Only stops the simulation. Can be called on any thread.
	void set_paused(bool p_paused) { paused.set_to(p_paused); }
	bool is_paused() const { return paused.is_set(); }
	// Simulates one tick even though it's paused.
	void request_tick() { requested_ticks.increment(); }
	// Whether Superdex's own debug drawing includes Godot's bodies.
	void set_bodies_drawn(bool p_drawn) { bodies_not_drawn.set_to(!p_drawn); }

	void step(double p_step);
	// Copies the results of the last step if it finished.
	void sync();
	void wait_for_step();
	void call_queries();

	// Duration of a tick, or 0 if no step finished yet.
	double get_last_step() const { return last_step; }
	uint64_t get_steps_finished() const { return steps_finished; }
	// Ticks that the simulation was too slow for.
	uint64_t get_ticks_skipped() const { return ticks_skipped; }
	const SuperdexSpaceStatistics &get_statistics() const { return statistics; }
};
