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

#include "../joints/superdex_joint_command.h"
#include "../shapes/superdex_geometry.h"
#include "superdex_space_object.h"

#include "core/object/object_id.h"
#include "core/templates/hash_map.h"
#include "core/templates/hash_set.h"
#include "core/templates/pair.h"
#include "core/templates/rid.h"
#include "servers/physics_3d/physics_server_3d_enums.h"

#include <functional>
#include <vector>

namespace mochi {
class Error;
class Actor;
struct Constraint;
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
		int index = 0;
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
	int max_contacts = 0;
};

// Everything is in global coordinates and from the perspective of the body that reports it.
struct SuperdexContact {
	Vector3 position;
	Vector3 normal;
	Vector3 impulse;
	Vector3 velocity;
	int shape = 0;

	RID collider;
	ObjectID collider_id;
	int collider_shape = 0;
	Vector3 collider_position;
	Vector3 collider_velocity;
	// Superdex's handle, if the collider isn't a body.
	uint64_t collider_actor = 0;
};

struct SuperdexBodyState {
	RID body;
	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	Transform3D transform;
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	bool sleeping = false;
	LocalVector<SuperdexContact> contacts;
};

struct SuperdexStep {
	double tick_duration = 0.0;
	// More than one if the simulation has to catch up.
	int ticks = 1;
	int substeps = 1; // Per tick.
	bool draw_bodies = true;
	LocalVector<RID> removed_bodies;
	LocalVector<SuperdexBodyCommand> bodies;
	LocalVector<RID> removed_joints;
	LocalVector<SuperdexJointCommand> joints;
	LocalVector<Ref<SuperdexSpaceObject>> removed_objects;
	// All objects in the space.
	LocalVector<Ref<SuperdexSpaceObject>> objects;
	// Run after the bodies are up to date.
	std::vector<std::function<void(mochi::Scene *)>> callbacks;
};

// The part of a space that runs on Superdex's threads. Nothing else may touch it while a step runs.
class SuperdexSimulation {
public:
	// About the last step.
	struct Statistics {
		// In seconds.
		double solver_time = 0.0;
		double simulated_time = 0.0;
		// All substeps since the start.
		uint64_t steps = 0;
		// The most that any substep needed.
		int solver_iterations = 0;
		int actors = 0;
		int constraints = 0;
	};

private:
	struct Body;
	struct Joint;

	mochi::Scene *scene = nullptr;
	HashMap<RID, Body *> bodies;
	HashMap<RID, Joint *> joints;
	HashSet<uint64_t> collision_layers;
	// Which body and shape an actor belongs to.
	HashMap<uint64_t, Pair<Body *, int>> actor_owners;
	// Whether Superdex's debug drawing includes bodies.
	bool draw_bodies = true;
	Statistics statistics;

	Ref<SuperdexGeometry> anchor_geometry;
	// Doesn't move.
	mochi::Actor *world_anchor = nullptr;
	// How many anchors objects use.
	int object_anchors = 0;

	struct IgnoredContact {
		int count = 0;
		// Which directions have to be enabled again.
		bool enable_ab = false;
		bool enable_ba = false;
	};
	HashMap<Pair<uint64_t, uint64_t>, IgnoredContact> ignored_contacts;
	// For collision exceptions. If the contact is ignored right now, this applies as soon as it no longer is.
	void _set_contact_enabled(const mochi::Actor *p_a, const mochi::Actor *p_b, bool p_enable, mochi::Error &r_error);
	bool _is_actor_contact_enabled(const mochi::Actor *p_colliding, const mochi::Actor *p_collider, mochi::Error &r_error);

	void _create_actors(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_static_actors(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_rigid_actor(Body *p_body, const SuperdexBodyCommand &p_command);
	void _create_welded_actor(Body *p_body, const SuperdexBodyCommand &p_command);
	void _destroy_actors(Body *p_body);

	void _apply_transform(Body *p_body);
	void _apply_velocity(Body *p_body);
	void _apply_settings(Body *p_body, const SuperdexBodyCommand &p_command);
	void _apply_axis_locks(Body *p_body);
	void _enable_drawing(mochi::Actor *p_actor, bool p_enable);
	void _enable_contact(Body *p_a, Body *p_b, bool p_enable);
	std::string _get_collision_layer(uint32_t p_layer, uint32_t p_mask);
	void _apply_contact_filter(SuperdexSpaceObject *p_object, const LocalVector<Ref<SuperdexSpaceObject>> &p_objects);

	mochi::Actor *_create_helper_actor(const Transform3D &p_transform, real_t p_mass);
	void _pin_actor(mochi::Actor *p_actor, const Transform3D &p_transform);
	void _ignore_contacts_with_helpers();

	void _apply_joint_command(const SuperdexJointCommand &p_command);
	void _destroy_joint_actors(Joint *p_joint);
	void _destroy_joints_of(Body *p_body);
	bool _setup_joint_sides(Joint *p_joint);
	void _build_joint(Joint *p_joint);
	void _create_joint_constraints(Joint *p_joint, const Transform3D &p_frame, const Vector3 &p_offset);
	Transform3D _get_joint_frame(const Joint *p_joint, int p_side) const;
	void _drive_joint(Joint *p_joint, double p_step);
	void _pre_substep_joint(Joint *p_joint, double p_step, int p_index, int p_count);

	void _apply_contact_queries(Body *p_body, int p_max_contacts);
	void _read_contacts(Body *p_body, double p_tick_duration, LocalVector<SuperdexContact> &r_contacts);

	void _apply_command(const SuperdexBodyCommand &p_command);
	void _apply_exceptions(const LocalVector<SuperdexBodyCommand> &p_commands);
	void _pre_substep(Body *p_body, double p_step, int p_index, int p_count);
	void _read_state(Body *p_body, double p_duration, double p_tick_duration, LocalVector<SuperdexBodyState> &r_states);

public:
	~SuperdexSimulation();

	const Statistics &get_statistics() const { return statistics; }

	// Returns the state of every body that isn't resting.
	void run(mochi::Scene *p_scene, const SuperdexStep &p_step, LocalVector<SuperdexBodyState> &r_states);

	// The actors of a body. Dynamic ones have a single actor that moves all others.
	mochi::Actor *get_actor(RID p_body) const;
	// Which body and shape an actor belongs to. Returns false if it's part of something else.
	bool find_body(uint64_t p_actor, RID &r_body, int &r_shape) const;

	/* For objects, while a step runs */

	struct BodyPose {
		// Null if it isn't dynamic. Superdex can only tie something to dynamic actors, see `create_anchor`.
		mochi::Actor *actor = nullptr;
		// Where the actor is in the body.
		Transform3D local_transform;
		Transform3D transform;
	};
	// Kinematic bodies move during a step, from 0 to 1. Returns false if there's no such body.
	bool get_body_pose(RID p_body, real_t p_fraction, BodyPose &r_pose) const;
	LocalVector<mochi::Actor *> get_body_actors(RID p_body) const;

	// An actor that stays exactly where it's put and touches nothing.
	mochi::Actor *create_anchor(const Transform3D &p_transform);
	void move_anchor(mochi::Actor *p_anchor, const Transform3D &p_transform) { _pin_actor(p_anchor, p_transform); }
	void destroy_anchor(mochi::Actor *p_anchor);

	// Until every caller that ignored it restores it. The actors can be gone by then.
	void ignore_contact(uint64_t p_actor_a, uint64_t p_actor_b);
	void restore_contact(uint64_t p_actor_a, uint64_t p_actor_b);
};
