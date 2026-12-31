/**************************************************************************/
/*  superdex_deformable_3d.h                                              */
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

#include "superdex_actor_3d.h"

#include "scene/resources/mesh.h"

class MeshInstance3D;

// Follows a soft, shell or rod actor, and deforms all meshes below this node that look like it.
class SuperdexDeformable3D : public SuperdexActor3D {
	GDCLASS(SuperdexDeformable3D, SuperdexActor3D);

	struct Surface {
		PackedByteArray buffer;
		uint32_t vertex_offset = 0;
		uint32_t normal_offset = 0;
		uint32_t vertex_stride = 0;
		uint32_t normal_stride = 0;
		// Which vertex of the actor each vertex follows.
		LocalVector<int32_t> sources;
	};
	struct DeformedMesh {
		ObjectID instance;
		Ref<Mesh> original;
		Ref<Mesh> mesh;
		Transform3D from_actor;
		LocalVector<Surface> surfaces;
	};
	LocalVector<DeformedMesh> meshes;
	MeshInstance3D *own_instance = nullptr;
	bool meshes_created = false;
	HashMap<int, Vector3> pinned_points;

	void _find_instances(Node *p_node, LocalVector<MeshInstance3D *> &r_instances) const;
	bool _deform_instance(MeshInstance3D *p_instance, const PackedVector3Array &p_rest_vertices, const HashMap<Vector3i, LocalVector<int32_t>> &p_grid, real_t p_cell_size);
	void _create_meshes();
	void _restore_meshes();
	void _update_meshes();

protected:
	static void _bind_methods();
	void _notification(int p_what);

	// What to show if there's no other mesh.
	virtual Ref<Material> get_own_material() const;
	const HashMap<int, Vector3> &get_pins() const { return pinned_points; }
	void remember_pin(int p_point, const Vector3 &p_position) { pinned_points[p_point] = p_position; }

public:
	virtual void bind_actor(const Ref<SuperdexActorGroup> &p_group, int p_index, real_t p_scale) override;
	virtual void unbind_actor() override;
	virtual void update_state(const SuperdexActorGroup::ActorState &p_state) override;

	// Everything about points is in global coordinates.
	int get_point_count() const { return get_point_positions().size(); }
	Vector3 get_point_position(int p_point) const;
	virtual PackedVector3Array get_point_positions() const;
	int find_closest_point(const Vector3 &p_position) const;

	void pin_point(int p_point);
	void move_pinned_point(int p_point, const Vector3 &p_position);
	void unpin_point(int p_point);
	void unpin_all_points();
	bool is_point_pinned(int p_point) const { return pinned_points.has(p_point); }

	void apply_point_force(int p_point, const Vector3 &p_force);
	void apply_point_impulse(int p_point, const Vector3 &p_impulse);
};
