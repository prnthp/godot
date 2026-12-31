/**************************************************************************/
/*  superdex_actor_group.h                                                */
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

#include "../spaces/superdex_space_object.h"

#include "core/math/transform_3d.h"
#include "core/templates/hash_map.h"
#include "core/variant/variant.h"

#include <functional>
#include <memory>
#include <vector>

namespace mochi {
class Error;
class Actor;
struct Constraint;
} // namespace mochi

// Superdex actors that belong together, such as those of a prefab, a soft body or a robot.
//
// Any thread can read their latest state and queue changes. What the actors are is up to the builder.
class SuperdexActorGroup : public SuperdexSpaceObject {
	GDSOFTCLASS(SuperdexActorGroup, SuperdexSpaceObject);

public:
	enum ActorType {
		ACTOR_RIGID,
		ACTOR_SOFT,
		ACTOR_ARTICULATED,
		ACTOR_SHELL,
		ACTOR_ROD,
		// Part of the last articulated actor before it.
		ACTOR_LINK,
	};

	struct Joint {
		String name;
		int first_dof = 0;
		int translation_dofs = 0;
		int rotation_dofs = 0;
		// One for each degree of freedom. Infinite if there's no limit.
		PackedFloat64Array lower_limits;
		PackedFloat64Array upper_limits;
	};

	// Doesn't change after the actors were created.
	struct ActorInfo {
		ActorType type = ACTOR_RIGID;
		uint64_t handle = 0;
		String name;
		bool is_static = false;
		real_t mass = 0.0;
		LocalVector<Joint> joints;
		int dof_count = 0;
		int link_count = 0;
		// Triangles with Godot's winding. Rods without a mesh have none.
		PackedInt32Array indices;
		// What the vertices of deformable actors are before they deform.
		PackedVector3Array rest_vertices;
		// What queries find, for rigid actors and links.
		PackedVector3Array faces;
	};

	// In global coordinates, from the perspective of the actor that it belongs to.
	struct ContactPoint {
		Vector3 position;
		// Away from the other object.
		Vector3 normal;
		Vector3 force;
		// How fast the actor moves there, relative to the other object.
		Vector3 velocity;
	};

	// Everything between one of the actors and another one that it touched during the last step.
	struct Contact {
		// Superdex's handle.
		uint64_t actor = 0;
		Collider collider;
		// The average over the whole step, so that short impacts aren't missed.
		Vector3 force;
		// At the end of the step. Empty if they don't touch anymore.
		LocalVector<ContactPoint> points;
	};

	struct ActorState {
		Transform3D transform;
		Vector3 linear_velocity;
		Vector3 angular_velocity;
		PackedFloat64Array dof_positions;
		PackedFloat64Array dof_velocities;
		// The surface of deformable actors, relative to the transform.
		PackedVector3Array vertices;
		PackedVector3Array normals;
		// Everything that can be pinned, relative to the transform. This includes what's inside of soft actors.
		PackedVector3Array points;
		// Only for actors with a contact monitor.
		LocalVector<Contact> contacts;
	};

	// What else happens on the simulation's thread, for actors that belong to something bigger.
	struct Extension {
		virtual void pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {}
		// Before the state is read.
		virtual void post_step(mochi::Scene *p_scene, double p_duration) {}
		// Has to destroy the actors as well.
		virtual void destroy(mochi::Scene *p_scene) = 0;
		virtual ~Extension() {}

		// What forces on links do to the joints of the first actor, if it's an articulation. Superdex only
		// keeps the last forces that it got, so extensions with their own have to add these.
		std::vector<double> link_forces;
	};

	struct BuildResult {
		LocalVector<mochi::Actor *> actors;
		LocalVector<mochi::Constraint *> constraints;
		// Where the points of soft and shell actors start, by index, if that isn't their rest shape.
		HashMap<int, PackedVector3Array> start_points;
		std::shared_ptr<Extension> extension;
	};
	// Runs on the simulation's thread. Returns false if it failed.
	using Builder = std::function<bool(mochi::Scene *, BuildResult &)>;
	// What a command gets to see. Links are listed after their articulated actor, followed by soft
	// actors that are attached to them.
	using Command = std::function<void(mochi::Scene *, const LocalVector<mochi::Actor *> &)>;

private:
	struct Force {
		Vector3 force;
		Vector3 torque;
		Vector3 impulse;
		Vector3 torque_impulse;
		// Where the force acts, relative to the actor's origin.
		LocalVector<Pair<Vector3, Vector3>> forces_at;
		LocalVector<Pair<Vector3, Vector3>> impulses_at;
		// For the points of deformable actors.
		LocalVector<Pair<int, Vector3>> point_forces;
		LocalVector<Pair<int, Vector3>> point_impulses;
	};

	struct Pin {
		Vector3 previous;
		Vector3 target;
		// Only for rods. Others can be held in place exactly.
		mochi::Constraint *constraint = nullptr;
	};

	struct Deformable {
		HashMap<int, Pin> pins;
		bool pins_changed = false;
		// How much of the actor's mass belongs to each point, one in total.
		LocalVector<real_t> weights;
		// The force per area for a volume of one, like the pressure of soft bodies in Jolt.
		real_t pressure = 0.0;
		// Superdex only knows about changes after the next step, but there can be several before that.
		PackedVector3Array new_points;
		PackedVector3Array new_velocities;
	};

	// Simulation.
	Builder step_builder;
	BuildResult result;
	LocalVector<mochi::Actor *> actors; // With links.
	LocalVector<ActorInfo> new_infos;
	LocalVector<ActorState> step_states;
	std::vector<Command> step_commands;
	HashMap<int, Force> step_forces;
	HashMap<int, Vector3> applied_forces;
	// For articulated actors. The first ones stay until they are changed.
	HashMap<int, std::vector<double>> joint_forces;
	HashMap<int, std::vector<double>> link_forces;
	LocalVector<bool> has_visual_mesh;
	HashMap<int, Deformable> deformables;
	bool new_infos_ready = false;
	bool rebuild = false;
	bool rebuild_keeps_state = false;
	ContactFilter step_filter;
	bool has_filter = false;
	RID rid;
	HashSet<int> step_monitored;
	// Superdex only reports contacts of actors with one of these, by index.
	HashMap<int, uint64_t> contact_queries;
	// For the current step.
	HashMap<int, LocalVector<Contact>> new_contacts;

	// Bodies in the query server. Only used by the physics server.
	struct QueryBody {
		RID body;
		RID shape;
		int actor = -1;
	};
	RID space;
	LocalVector<QueryBody> query_bodies;

	// Everything below is protected by this.
	mutable Mutex mutex;
	Builder builder;
	LocalVector<ActorInfo> infos;
	LocalVector<ActorState> states;
	// `LocalVector` moves its elements in a way that breaks functions.
	std::vector<Command> commands;
	HashMap<int, Force> forces;
	Callable updated_callback;
	LocalVector<ObjectID> colliders;
	uint32_t collision_layer = 1;
	bool query_settings_changed = false;
	bool ready = false;
	bool just_updated = false;
	bool rebuild_requested = false;
	bool keep_state_requested = false;
	ContactFilter filter;
	HashSet<int> monitored;

	void _add_actor(mochi::Scene *p_scene, mochi::Actor *p_actor, bool p_is_link, const String &p_link_name);
	void _read_state(uint32_t p_index);
	void _rebuild(mochi::Scene *p_scene);
	// In local coordinates. The second one is only for soft and shell actors.
	PackedVector3Array _get_points(int p_actor, mochi::Error &r_error) const;
	PackedVector3Array _get_point_velocities(int p_actor, mochi::Error &r_error) const;
	void _set_points(int p_actor, const PackedVector3Array &p_points, mochi::Error &r_error);
	void _set_point_velocities(int p_actor, const PackedVector3Array &p_velocities, mochi::Error &r_error);
	void _forget_new_points();
	void _add_pressure(int p_actor, real_t p_pressure, LocalVector<Vector3> &r_forces) const;
	void _apply_pins(mochi::Scene *p_scene, int p_actor, Deformable &r_deformable, real_t p_fraction);
	void _apply_deformable_forces(int p_actor, const Force &p_force, double p_step, bool p_with_impulses);
	// The torque is around the center of mass.
	static void _get_total_force(const mochi::Actor *p_actor, const Force &p_force, double p_step, bool p_with_impulses, Vector3 &r_force, Vector3 &r_torque);
	void _apply_link_forces(double p_step, bool p_with_impulses);
	void _apply_joint_forces(int p_actor);
	void _apply_changes(mochi::Scene *p_scene, double p_step, int p_index, int p_count);
	// Links and soft actors that are attached to them. Empty for everything but articulated actors.
	LocalVector<int> _get_articulation_parts(int p_index) const;
	LocalVector<Contact> _get_contacts(int p_index) const;
	void _update_contact_queries();
	void _create_query_bodies();
	void _free_query_bodies();

public:
	explicit SuperdexActorGroup(const Builder &p_builder) :
			builder(p_builder) {}
	SuperdexActorGroup() = default;

	virtual void create(mochi::Scene *p_scene) override;
	virtual void destroy(mochi::Scene *p_scene) override;
	virtual void pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) override;
	virtual void post_substep(mochi::Scene *p_scene, int p_index, int p_count) override;
	virtual void post_step(mochi::Scene *p_scene, double p_duration) override;
	virtual const ContactFilter *get_contact_filter() const override { return has_filter ? &step_filter : nullptr; }
	virtual void get_actors(LocalVector<mochi::Actor *> &r_actors) const override { r_actors = LocalVector<mochi::Actor *>(actors); }
	virtual RID get_rid() const override { return rid; }
	virtual void enter_space(RID p_space) override { space = p_space; }
	virtual void exit_space() override;
	virtual void send_commands(int p_ticks) override;
	virtual void apply_results() override;
	virtual bool find_collider(uint64_t p_actor, RID &r_collider, ObjectID &r_collider_id) const override;
	virtual void find_contact_colliders(const std::function<bool(uint64_t, Collider &)> &p_find) override;
	virtual void call_queries() override;

	/* For other objects, while a step runs */

	// Null if it doesn't exist, which can change with every step.
	mochi::Actor *get_step_actor(int p_index) const { return p_index >= 0 && p_index < (int)actors.size() ? actors[p_index] : nullptr; }
	ActorType get_step_type(int p_index) const { return new_infos[p_index].type; }
	// What can be pinned, in global coordinates.
	PackedVector3Array get_step_points(int p_index) const;

	// Called without arguments on the main thread after each step.
	void set_updated_callback(const Callable &p_callback);

	// What raycasts, areas and characters find, with an object for each actor.
	void set_colliders(const LocalVector<ObjectID> &p_colliders);
	void set_collision_layer(uint32_t p_layer);
	// Whether the state of an actor includes its contacts. Those of articulated actors are
	// what their links touch, except for each other.
	void set_contact_monitor(int p_index, bool p_enabled);

	// False until the first step after it was added to a space finished.
	bool is_ready() const;
	int get_actor_count() const;
	ActorInfo get_info(int p_index) const;
	ActorState get_state(int p_index) const;
	LocalVector<ActorState> get_states() const;

	void queue_command(const Command &p_command);
	// Destroys the actors and creates them again, optionally in a different way. Deformable actors can keep
	// their shape, velocity and pins, but only if they have the same number of points.
	void rebuild_actors(const Builder &p_builder, bool p_keep_state = false);

	// These must be called before it's added to a space. Without a filter, actors use the layers that they
	// were created with.
	void set_rid(RID p_rid) { rid = p_rid; }
	void enable_contact_filter() { has_filter = true; }
	void set_contact_filter(const ContactFilter &p_filter);

	// Only for deformable actors. Pinned points move to their new position within one tick.
	void pin_point(int p_index, int p_point, const Vector3 &p_position);
	// Pins it where it is when the next step starts.
	void pin_point_in_place(int p_index, int p_point);
	void unpin_point(int p_index, int p_point);
	void unpin_all_points(int p_index);
	// These stop the points that they move. They aren't for rods.
	void set_point_position(int p_index, int p_point, const Vector3 &p_position);
	void transform_points(int p_index, const Transform3D &p_transform);
	// Only for shells that are closed.
	void set_pressure(int p_index, real_t p_pressure);
	// Not for soft actors.
	void apply_point_force(int p_index, int p_point, const Vector3 &p_force);
	void apply_point_impulse(int p_index, int p_point, const Vector3 &p_impulse);

	void set_transform(int p_index, const Transform3D &p_transform);
	void set_velocity(int p_index, const Vector3 &p_linear, const Vector3 &p_angular);
	// These act for one tick. Positions are relative to the actor's origin, in global directions.
	// Only central forces work on deformable actors, and none of them on articulated actors.
	void apply_force(int p_index, const Vector3 &p_force, const Vector3 &p_position);
	void apply_central_force(int p_index, const Vector3 &p_force);
	void apply_torque(int p_index, const Vector3 &p_torque);
	void apply_impulse(int p_index, const Vector3 &p_impulse, const Vector3 &p_position);
	void apply_central_impulse(int p_index, const Vector3 &p_impulse);
	void apply_torque_impulse(int p_index, const Vector3 &p_impulse);

	void set_dof_positions(int p_index, const PackedFloat64Array &p_positions);
	void set_dof_velocities(int p_index, const PackedFloat64Array &p_velocities);
	// These hold until they are changed.
	void set_dof_forces(int p_index, const PackedFloat64Array &p_forces);
};
