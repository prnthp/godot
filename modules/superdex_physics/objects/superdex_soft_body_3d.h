/**************************************************************************/
/*  superdex_soft_body_3d.h                                               */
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

#include "superdex_deformable_builder.h"

#include "servers/physics_3d/physics_server_3d.h"

class SuperdexSpace3D;

// What `SoftBody3D` uses. It's a shell in Superdex, because it's made of a surface without anything inside.
//
// Points are the vertices of its mesh here, some of which can be the same for Superdex.
class SuperdexSoftBody3D {
	RID rid;
	ObjectID instance_id;
	SuperdexSpace3D *space = nullptr;
	Ref<SuperdexActorGroup> group;

	RID mesh;
	SuperdexDeformableBuilder::Surface surface;
	// How it moved before the simulation knew about it.
	Transform3D start_transform;

	SuperdexSpaceObject::ContactFilter filter;
	HashSet<int> pinned_points;
	real_t mass = 1.0;
	real_t stiffness = 0.5;
	real_t shrinking_factor = 0.0;
	real_t pressure = 0.0;
	real_t damping = 0.01;
	real_t drag = 0.0;
	int precision = 5;

	SuperdexActorGroup::Builder _get_builder() const;
	void _create();
	void _destroy();
	void _settings_changed();
	int _get_node(int p_point) const;
	SuperdexActorGroup::ActorState _get_state() const;

public:
	void set_rid(RID p_rid) { rid = p_rid; }
	void set_instance_id(ObjectID p_id);
	ObjectID get_instance_id() const { return instance_id; }

	void set_space(SuperdexSpace3D *p_space);
	SuperdexSpace3D *get_space() const { return space; }
	void set_mesh(RID p_mesh);
	void set_triangles(const PackedVector3Array &p_vertices, const PackedInt32Array &p_indices);
	void update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler) const;
	AABB get_bounds() const;

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return filter.layer; }
	void set_collision_mask(uint32_t p_mask);
	uint32_t get_collision_mask() const { return filter.mask; }
	void add_exception(RID p_body);
	void remove_exception(RID p_body);
	const HashSet<RID> &get_exceptions() const { return filter.exceptions; }

	void set_mass(real_t p_mass);
	real_t get_mass() const { return mass; }
	void set_stiffness(real_t p_stiffness);
	real_t get_stiffness() const { return stiffness; }
	void set_shrinking_factor(real_t p_factor);
	real_t get_shrinking_factor() const { return shrinking_factor; }
	void set_pressure(real_t p_pressure);
	real_t get_pressure() const { return pressure; }
	void set_damping(real_t p_damping);
	real_t get_damping() const { return damping; }
	void set_precision(int p_precision);
	int get_precision() const { return precision; }
	// This isn't used by any physics engine.
	void set_drag(real_t p_drag) { drag = p_drag; }
	real_t get_drag() const { return drag; }

	// Moves it relative to where it is now, and stops it.
	void transform(const Transform3D &p_transform);

	void pin_point(int p_point, bool p_pin);
	void unpin_all_points();
	bool is_point_pinned(int p_point) const { return pinned_points.has(p_point); }
	void move_point(int p_point, const Vector3 &p_position);
	Vector3 get_point_position(int p_point) const;

	void apply_point_impulse(int p_point, const Vector3 &p_impulse);
	void apply_point_force(int p_point, const Vector3 &p_force);
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_central_force(const Vector3 &p_force);

	~SuperdexSoftBody3D();
};
