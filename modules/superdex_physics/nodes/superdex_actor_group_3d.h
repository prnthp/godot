/**************************************************************************/
/*  superdex_actor_group_3d.h                                             */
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

#include "../objects/superdex_actor_layout.h"
#include "superdex_actor_3d.h"

// Creates several actors in the physics space it's in, at its own transform, with a child node for each.
class SuperdexActorGroup3D : public Node3D {
	GDCLASS(SuperdexActorGroup3D, Node3D);

	uint32_t collision_layer = 1;
	bool contact_monitor = false;

	Ref<SuperdexActorGroup> group;
	RID space;
	// In the order of the actors in the group. Null if there's no node for it.
	LocalVector<ObjectID> actor_nodes;
	bool created = false;

	SuperdexActorGroup::Builder _get_builder() const;
	void _find_actor_nodes(Node *p_node, HashMap<String, SuperdexActor3D *> &r_nodes) const;
	void _create();
	void _destroy();
	void _update_actors();
	void _update_contact_listeners();

protected:
	static void _bind_methods();
	void _notification(int p_what);

	// Null while it isn't in the scene tree of a running game.
	const Ref<SuperdexActorGroup> &get_group() const { return group; }
	// Has to be called after the source changed.
	void recreate();

	virtual bool has_source() const = 0;
	// In the same order as the actors that the builder creates.
	virtual bool get_layout(LocalVector<SuperdexActorLayout> &r_actors) const = 0;
	virtual PackedByteArray get_model_data(const String &p_path) const = 0;
	// Where render models are. Empty if that isn't in the project.
	virtual String get_root_path() const = 0;
	// The transform has no scale. Its axes are SuperDex Studio's, like in the source.
	virtual SuperdexActorGroup::Builder make_builder(const Transform3D &p_transform, real_t p_scale) const = 0;
	virtual void group_created() {}
	virtual void group_updated() {}
	virtual void group_destroyed() {}

public:
	// SuperDex Studio uses Z as the up axis.
	static Transform3D get_studio_to_godot() { return Transform3D(Basis(Vector3(1, 0, 0), Vector3(0, 0, -1), Vector3(0, 1, 0))); }

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return collision_layer; }

	void set_contact_monitor(bool p_enabled);
	bool is_contact_monitor_enabled() const { return contact_monitor; }

	// Adds a node for every actor. Models are loaded from the root folder if it's in the project.
	void create_actor_nodes(Node *p_owner = nullptr);
	SuperdexActor3D *get_actor(const String &p_path) const;
	// Returns false if the articulated actor has no skin.
	bool get_skin(const String &p_path, SuperdexActorLayout &r_actor) const;

	bool is_active() const;
	// Moves all actors back to where they started, relative to the current transform of this node.
	void reset();
};
