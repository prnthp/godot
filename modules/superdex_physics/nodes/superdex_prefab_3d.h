/**************************************************************************/
/*  superdex_prefab_3d.h                                                  */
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

#include "../resources/superdex_prefab.h"
#include "superdex_actor_3d.h"

// Creates the actors of a prefab in the physics space it's in, at its own transform.
class SuperdexPrefab3D : public Node3D {
	GDCLASS(SuperdexPrefab3D, Node3D);

	Ref<SuperdexPrefab> prefab;
	bool apply_scene_settings = false;
	uint32_t collision_layer = 1;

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

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	void set_prefab(const Ref<SuperdexPrefab> &p_prefab);
	Ref<SuperdexPrefab> get_prefab() const { return prefab; }
	void set_apply_scene_settings(bool p_enabled) { apply_scene_settings = p_enabled; }
	bool is_applying_scene_settings() const { return apply_scene_settings; }

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return collision_layer; }

	// Adds a node for every actor. Models are loaded from the root folder if it's in the project.
	void create_actor_nodes(Node *p_owner = nullptr);
	SuperdexActor3D *get_actor(const String &p_path) const;

	bool is_active() const;
	// Moves all actors back to where they started, relative to the current transform of this node.
	void reset();

	virtual PackedStringArray get_configuration_warnings() const override;
};
