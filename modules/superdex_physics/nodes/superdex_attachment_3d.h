/**************************************************************************/
/*  superdex_attachment_3d.h                                              */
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

#include "../objects/superdex_attachment.h"

#include "scene/3d/node_3d.h"

// Ties points of a deformable actor near this node to a body, to another actor, or to this node.
class SuperdexAttachment3D : public Node3D {
	GDCLASS(SuperdexAttachment3D, Node3D);

	bool enabled = true;
	NodePath deformable;
	NodePath target;
	SuperdexAttachment::Settings settings;

	Ref<SuperdexAttachment> attachment;
	RID space;
	// What it's attached to. If these are different nodes later, it chooses other points.
	ObjectID deformable_id;
	ObjectID target_id;

	void _create();
	void _destroy();
	// Finds out what the paths lead to, which can be created or replaced at any time.
	void _update_settings();
	void _select_again();

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	void set_enabled(bool p_enabled);
	bool is_enabled() const { return enabled; }
	void set_deformable(const NodePath &p_path);
	NodePath get_deformable() const { return deformable; }
	void set_target(const NodePath &p_path);
	NodePath get_target() const { return target; }
	void set_points(const PackedInt32Array &p_points);
	PackedInt32Array get_points() const { return settings.points; }
	void set_radius(real_t p_radius);
	real_t get_radius() const { return settings.radius; }
	void set_stiffness(real_t p_stiffness);
	real_t get_stiffness() const { return settings.stiffness; }
	void set_damping(real_t p_damping);
	real_t get_damping() const { return settings.damping; }
	void set_max_force(real_t p_force);
	real_t get_max_force() const { return settings.max_force; }
	void set_keep_direction(bool p_enabled);
	bool is_keeping_direction() const { return settings.keep_direction; }
	void set_exclude_nodes_from_collision(bool p_enabled);
	bool get_exclude_nodes_from_collision() const { return settings.exclude_collision; }

	bool is_attached() const;
	PackedInt32Array get_attached_points() const;
	Vector3 get_force() const;

	virtual PackedStringArray get_configuration_warnings() const override;
};
