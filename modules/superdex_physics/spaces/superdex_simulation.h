/**************************************************************************/
/*  superdex_simulation.h                                                 */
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

#include "../shapes/superdex_geometry.h"
#include "superdex_space_object.h"

#include "core/templates/hash_map.h"
#include "core/templates/hash_set.h"
#include "core/templates/rid.h"
#include "servers/physics_3d/physics_server_3d_enums.h"

#include <functional>

namespace mochi {
class Actor;
class Scene;
} // namespace mochi

// What the game sends to the simulation about one body, once per step at most.
struct SuperdexBodyCommand {
	enum Flags {
		CREATE = 1 << 0,
		TRANSFORM = 1 << 1,
		VELOCITY = 1 << 2,
		// Friction, layers, exceptions, axis locks.
		SETTINGS = 1 << 3,
	};

	RID body;
	String name;
	uint32_t flags = 0;

	PS3DE::BodyMode mode = PS3DE::BODY_MODE_RIGID;
	// Only for CREATE.
	struct Shape {
		Ref<SuperdexGeometry> geometry;
		Transform3D transform;
	};
	LocalVector<Shape> shapes;
	SuperdexMassProperties mass_properties;

	// The simulation returns these, so that the game can tell whether a result is outdated.
	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	Transform3D transform;
	// The surface velocity, for static and kinematic bodies.
	Vector3 linear_velocity;
	Vector3 angular_velocity;

	real_t friction = 1.0;
	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	uint32_t locked_axes = 0;
	LocalVector<RID> exceptions;

	// These hold until the next command, except for the impulses.
	Vector3 force;
	Vector3 torque;
	Vector3 impulse;
	Vector3 torque_impulse;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	bool can_sleep = true;
};

struct SuperdexBodyState {
	RID body;
	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	Transform3D transform;
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	bool sleeping = false;
};

struct SuperdexStep {
	double tick_duration = 0.0;
	// More than one if the simulation has to catch up.
	int ticks = 1;
	int substeps = 1; // Per tick.
	LocalVector<RID> removed_bodies;
	LocalVector<SuperdexBodyCommand> bodies;
	LocalVector<Ref<SuperdexSpaceObject>> removed_objects;
	// All objects in the space.
	LocalVector<Ref<SuperdexSpaceObject>> objects;
	// Run after the bodies are up to date.
	LocalVector<std::function<void(mochi::Scene *)>> callbacks;
};

// The part of a space that runs on Superdex's threads. Nothing else may touch it while a step runs.
class SuperdexSimulation {
	struct Body;

	mochi::Scene *scene = nullptr;
	HashMap<RID, Body *> bodies;
	HashSet<uint64_t> collision_layers;

	void _create_actors(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_static_actors(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_rigid_actor(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_welded_actor(Body *p_body, const SuperdexBodyCommand &p_command);
	void _destroy_actors(Body *p_body);

	void _apply_transform(Body *p_body);
	void _apply_velocity(Body *p_body);
	void _apply_settings(Body *p_body, const SuperdexBodyCommand &p_command);
	void _apply_axis_locks(Body *p_body);
	void _enable_contact(Body *p_a, Body *p_b, bool p_enable);
	std::string _get_collision_layer(uint32_t p_layer, uint32_t p_mask);

	void _apply_command(const SuperdexBodyCommand &p_command);
	void _apply_exceptions(const LocalVector<SuperdexBodyCommand> &p_commands);
	void _pre_substep(Body *p_body, double p_step, int p_index, int p_count);
	void _read_state(Body *p_body, double p_duration, LocalVector<SuperdexBodyState> &r_states);

public:
	~SuperdexSimulation();

	// Returns the state of every body that isn't resting.
	void run(mochi::Scene *p_scene, const SuperdexStep &p_step, LocalVector<SuperdexBodyState> &r_states);

	// The actors of a body. Dynamic ones have a single actor that moves all others.
	mochi::Actor *get_actor(RID p_body) const;
};
