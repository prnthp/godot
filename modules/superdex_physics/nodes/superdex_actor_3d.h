/**************************************************************************/
/*  superdex_actor_3d.h                                                   */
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

#include "../objects/superdex_actor_group.h"

#include "core/variant/typed_array.h"
#include "scene/3d/node_3d.h"

// Follows an actor of a node above it, such as `SuperdexPrefab3D`.
class SuperdexActor3D : public Node3D {
	GDCLASS(SuperdexActor3D, Node3D);

public:
	enum Type {
		TYPE_NONE,
		TYPE_RIGID,
		TYPE_SOFT,
		TYPE_ARTICULATED,
		TYPE_SHELL,
		TYPE_ROD,
		TYPE_LINK,
	};

private:
	String actor_path;
	SuperdexActorGroup::ActorState state;
	bool contact_monitor = false;
	// The node above that wants to know about contacts as well.
	ObjectID contact_listener;
	// Everything that it touched after the last step, as long as it's in the scene tree.
	HashSet<ObjectID> touching;

	void _contact_monitor_changed();
	void _watch_body(ObjectID p_body, bool p_enabled);
	void _body_exiting_tree(ObjectID p_body);
	// Only uses the ID, since signals can lead to anything.
	static void _emit_contact(ObjectID p_actor, bool p_tell_actor, ObjectID p_listener, ObjectID p_body, bool p_entered);
	void _clear_contacts();

protected:
	Ref<SuperdexActorGroup> group;
	int index = -1;
	real_t actor_scale = 1.0;

	static void _bind_methods();

public:
	void set_actor_path(const String &p_path) { actor_path = p_path; }
	String get_actor_path() const { return actor_path; }

	// Called by the node that creates the actors.
	virtual void bind_actor(const Ref<SuperdexActorGroup> &p_group, int p_index, real_t p_scale);
	virtual void unbind_actor();
	virtual void update_state(const SuperdexActorGroup::ActorState &p_state);
	// Emits signals, so anything can be different afterwards. Has to be called after the state was updated.
	void update_contacts();
	void set_contact_listener(ObjectID p_node);
	const SuperdexActorGroup::ActorState &get_actor_state() const { return state; }
	Ref<SuperdexActorGroup> get_group() const { return group; }
	int get_actor_index() const { return index; }

	bool is_active() const;
	Type get_type() const;
	real_t get_mass() const;

	void teleport(const Transform3D &p_transform);
	void set_linear_velocity(const Vector3 &p_velocity);
	Vector3 get_linear_velocity() const { return state.linear_velocity; }
	void set_angular_velocity(const Vector3 &p_velocity);
	Vector3 get_angular_velocity() const { return state.angular_velocity; }

	void apply_force(const Vector3 &p_force, const Vector3 &p_position = Vector3());
	void apply_central_force(const Vector3 &p_force);
	void apply_torque(const Vector3 &p_torque);
	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position = Vector3());
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_torque_impulse(const Vector3 &p_impulse);

	void set_contact_monitor(bool p_enabled);
	bool is_contact_monitor_enabled() const { return contact_monitor; }
	TypedArray<Node3D> get_colliding_bodies() const;
	Vector3 get_contact_force(Node *p_body = nullptr) const;
	TypedArray<Dictionary> get_contact_points(Node *p_body = nullptr) const;
};

VARIANT_ENUM_CAST(SuperdexActor3D::Type);
