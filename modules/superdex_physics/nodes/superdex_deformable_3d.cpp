/**************************************************************************/
/*  superdex_deformable_3d.cpp                                            */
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

#include "superdex_deformable_3d.h"

#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/resources/material.h"
#include "servers/rendering/rendering_server.h"

/* Meshes */

static Vector3i get_cell(const Vector3 &p_position, real_t p_cell_size) {
	return Vector3i((p_position / p_cell_size).floor());
}

static int find_vertex(const Vector3 &p_position, int p_expected, const PackedVector3Array &p_vertices, const HashMap<Vector3i, LocalVector<int32_t>> &p_grid, real_t p_cell_size) {
	// Vertices usually still have the same order, which also keeps those apart that are in the same place.
	if (p_expected < p_vertices.size() && p_vertices[p_expected].distance_to(p_position) <= p_cell_size) {
		return p_expected;
	}
	int closest = -1;
	real_t closest_distance = p_cell_size;
	const Vector3i cell = get_cell(p_position, p_cell_size);
	for (int i = 0; i < 27; i++) {
		const LocalVector<int32_t> *candidates = p_grid.getptr(cell + Vector3i(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1));
		if (candidates == nullptr) {
			continue;
		}
		for (const int32_t candidate : *candidates) {
			const real_t distance = p_vertices[candidate].distance_to(p_position);
			if (distance <= closest_distance) {
				closest_distance = distance;
				closest = candidate;
			}
		}
	}
	return closest;
}

void SuperdexDeformable3D::_find_instances(Node *p_node, LocalVector<MeshInstance3D *> &r_instances) const {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		Node *child = p_node->get_child(i);
		if (Object::cast_to<SuperdexActor3D>(child) != nullptr) {
			continue;
		}
		MeshInstance3D *instance = Object::cast_to<MeshInstance3D>(child);
		if (instance != nullptr && instance->get_mesh().is_valid()) {
			r_instances.push_back(instance);
		}
		_find_instances(child, r_instances);
	}
}

bool SuperdexDeformable3D::_deform_instance(MeshInstance3D *p_instance, const PackedVector3Array &p_rest_vertices, const HashMap<Vector3i, LocalVector<int32_t>> &p_grid, real_t p_cell_size) {
	const Ref<Mesh> original = p_instance->get_mesh();
	Transform3D to_actor;
	for (const Node *node = p_instance; node != this; node = node->get_parent()) {
		const Node3D *node_3d = Object::cast_to<Node3D>(node);
		if (node_3d != nullptr) {
			to_actor = node_3d->get_transform() * to_actor;
		}
	}
	to_actor = Transform3D(Basis::from_scale(Vector3(1, 1, 1) * actor_scale)) * to_actor;

	DeformedMesh deformed;
	deformed.instance = p_instance->get_instance_id();
	deformed.original = original;
	deformed.from_actor = to_actor.affine_inverse();
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	for (int i = 0; i < original->get_surface_count(); i++) {
		if (original->surface_get_primitive_type(i) != Mesh::PRIMITIVE_TRIANGLES) {
			return false;
		}
		Array arrays = original->surface_get_arrays(i);
		const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
		Surface surface;
		for (int j = 0; j < vertices.size(); j++) {
			const int source = find_vertex(to_actor.xform(vertices[j]), j, p_rest_vertices, p_grid, p_cell_size);
			if (source < 0) {
				return false;
			}
			surface.sources.push_back(source);
		}
		if (PackedVector3Array(arrays[Mesh::ARRAY_NORMAL]).is_empty()) {
			PackedVector3Array normals;
			normals.resize_initialized(vertices.size());
			normals.fill(Vector3(0, 1, 0));
			arrays[Mesh::ARRAY_NORMAL] = normals;
		}
		// The simulation replaces these.
		arrays[Mesh::ARRAY_BONES] = Variant();
		arrays[Mesh::ARRAY_WEIGHTS] = Variant();
		mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays, TypedArray<Array>(), Dictionary(), Mesh::ARRAY_FLAG_USE_DYNAMIC_UPDATE);
		mesh->surface_set_material(i, original->surface_get_material(i));

		const RenderingServerTypes::SurfaceData data = RS::get_singleton()->mesh_get_surface(mesh->get_rid(), i);
		uint32_t offsets[RSE::ARRAY_MAX];
		uint32_t attribute_stride;
		uint32_t skin_stride;
		RS::get_singleton()->mesh_surface_make_offsets_from_format(data.format, data.vertex_count, data.index_count, offsets, surface.vertex_stride, surface.normal_stride, attribute_stride, skin_stride);
		surface.buffer = data.vertex_data;
		surface.vertex_offset = offsets[RSE::ARRAY_VERTEX];
		surface.normal_offset = offsets[RSE::ARRAY_NORMAL];
		deformed.surfaces.push_back(surface);
	}

	// Materials that were set on the instance would get lost.
	LocalVector<Ref<Material>> materials;
	for (int i = 0; i < p_instance->get_surface_override_material_count(); i++) {
		materials.push_back(p_instance->get_surface_override_material(i));
	}
	deformed.mesh = mesh;
	p_instance->set_mesh(mesh);
	for (uint32_t i = 0; i < materials.size(); i++) {
		p_instance->set_surface_override_material(i, materials[i]);
	}
	meshes.push_back(deformed);
	return true;
}

Ref<Material> SuperdexDeformable3D::get_own_material() const {
	Ref<StandardMaterial3D> material;
	material.instantiate();
	material->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
	return material;
}

void SuperdexDeformable3D::_create_meshes() {
	meshes_created = true;
	const SuperdexActorGroup::ActorInfo info = group->get_info(index);
	if (info.rest_vertices.is_empty() || info.indices.is_empty()) {
		return;
	}

	// Importing a mesh compresses its vertices, so they aren't in exactly the same place anymore.
	AABB bounds(info.rest_vertices[0], Vector3());
	for (const Vector3 &vertex : info.rest_vertices) {
		bounds.expand_to(vertex);
	}
	const real_t cell_size = MAX(bounds.get_longest_axis_size() * (real_t)0.0002, (real_t)CMP_EPSILON);
	HashMap<Vector3i, LocalVector<int32_t>> grid;
	for (int i = 0; i < info.rest_vertices.size(); i++) {
		grid[get_cell(info.rest_vertices[i], cell_size)].push_back(i);
	}

	LocalVector<MeshInstance3D *> instances;
	_find_instances(this, instances);
	for (MeshInstance3D *instance : instances) {
		if (!_deform_instance(instance, info.rest_vertices, grid, cell_size)) {
			WARN_PRINT(vformat("'%s' has a different shape than the Superdex actor '%s', so it can't be deformed. It's hidden.", instance->get_name(), get_name()));
			instance->hide();
		}
	}
	if (!meshes.is_empty()) {
		return;
	}

	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = info.rest_vertices;
	arrays[Mesh::ARRAY_INDEX] = info.indices;
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	mesh->surface_set_material(0, get_own_material());
	own_instance = memnew(MeshInstance3D);
	own_instance->set_mesh(mesh);
	own_instance->set_transform(Transform3D(Basis::from_scale(Vector3(1, 1, 1) / actor_scale)));
	add_child(own_instance, false, INTERNAL_MODE_BACK);
	_deform_instance(own_instance, info.rest_vertices, grid, cell_size);
}

void SuperdexDeformable3D::_restore_meshes() {
	for (const DeformedMesh &deformed : meshes) {
		MeshInstance3D *instance = ObjectDB::get_instance<MeshInstance3D>(deformed.instance);
		if (instance != nullptr && instance->get_mesh() == deformed.mesh) {
			instance->set_mesh(deformed.original);
		}
	}
	meshes.clear();
	if (own_instance != nullptr) {
		own_instance->queue_free();
		own_instance = nullptr;
	}
	meshes_created = false;
}

void SuperdexDeformable3D::_update_meshes() {
	const PackedVector3Array &vertices = get_actor_state().vertices;
	const PackedVector3Array &normals = get_actor_state().normals;
	for (DeformedMesh &deformed : meshes) {
		const Basis normal_basis = deformed.from_actor.basis.orthonormalized();
		AABB bounds;
		bool first = true;
		for (uint32_t i = 0; i < deformed.surfaces.size(); i++) {
			Surface &surface = deformed.surfaces[i];
			uint8_t *buffer = surface.buffer.ptrw();
			for (uint32_t j = 0; j < surface.sources.size(); j++) {
				const int32_t source = surface.sources[j];
				ERR_FAIL_INDEX(source, vertices.size());
				const Vector3 vertex = deformed.from_actor.xform(vertices[source]);
				if (first) {
					bounds.position = vertex;
					first = false;
				}
				bounds.expand_to(vertex);
				const float values[3] = { (float)vertex.x, (float)vertex.y, (float)vertex.z };
				memcpy(buffer + surface.vertex_offset + j * surface.vertex_stride, values, sizeof(values));

				if (source < normals.size()) {
					const Vector2 encoded = normal_basis.xform(normals[source]).normalized().octahedron_encode();
					const uint16_t normal[2] = { (uint16_t)CLAMP(encoded.x * 65535, 0, 65535), (uint16_t)CLAMP(encoded.y * 65535, 0, 65535) };
					memcpy(buffer + surface.normal_offset + j * surface.normal_stride, normal, sizeof(normal));
				}
			}
			RS::get_singleton()->mesh_surface_update_vertex_region(deformed.mesh->get_rid(), i, 0, surface.buffer);
		}
		RS::get_singleton()->mesh_set_custom_aabb(deformed.mesh->get_rid(), bounds);
	}
}

void SuperdexDeformable3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_VISIBILITY_CHANGED: {
			if (meshes_created && is_visible_in_tree()) {
				_update_meshes();
			}
		} break;
	}
}

/* Simulation */

void SuperdexDeformable3D::bind_actor(const Ref<SuperdexActorGroup> &p_group, int p_index, real_t p_scale) {
	SuperdexActor3D::bind_actor(p_group, p_index, p_scale);
	for (const KeyValue<int, Vector3> &E : pinned_points) {
		group->pin_point(index, E.key, E.value);
	}
}

void SuperdexDeformable3D::unbind_actor() {
	SuperdexActor3D::unbind_actor();
	_restore_meshes();
	pinned_points.clear();
}

void SuperdexDeformable3D::update_state(const SuperdexActorGroup::ActorState &p_state) {
	SuperdexActor3D::update_state(p_state);
	if (!meshes_created) {
		_create_meshes();
	}
	if (is_visible_in_tree()) {
		_update_meshes();
	}
}

/* Points */

Vector3 SuperdexDeformable3D::get_point_position(int p_point) const {
	const SuperdexActorGroup::ActorState &state = get_actor_state();
	ERR_FAIL_INDEX_V(p_point, state.points.size(), Vector3());
	return state.transform.xform(state.points[p_point]);
}

PackedVector3Array SuperdexDeformable3D::get_point_positions() const {
	return get_actor_state().transform.xform(get_actor_state().points);
}

int SuperdexDeformable3D::find_closest_point(const Vector3 &p_position) const {
	const PackedVector3Array points = get_point_positions();
	int closest = -1;
	real_t closest_distance = Math::INF;
	for (int i = 0; i < points.size(); i++) {
		const real_t distance = points[i].distance_squared_to(p_position);
		if (distance < closest_distance) {
			closest_distance = distance;
			closest = i;
		}
	}
	return closest;
}

void SuperdexDeformable3D::pin_point(int p_point) {
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active.");
	ERR_FAIL_INDEX(p_point, get_point_count());
	move_pinned_point(p_point, get_point_position(p_point));
}

void SuperdexDeformable3D::move_pinned_point(int p_point, const Vector3 &p_position) {
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active.");
	ERR_FAIL_INDEX(p_point, get_point_count());
	ERR_FAIL_COND(!p_position.is_finite());
	pinned_points[p_point] = p_position;
	group->pin_point(index, p_point, p_position);
}

void SuperdexDeformable3D::unpin_point(int p_point) {
	if (pinned_points.erase(p_point) && group.is_valid()) {
		group->unpin_point(index, p_point);
	}
}

void SuperdexDeformable3D::unpin_all_points() {
	pinned_points.clear();
	if (group.is_valid()) {
		group->unpin_all_points(index);
	}
}

void SuperdexDeformable3D::apply_point_force(int p_point, const Vector3 &p_force) {
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active.");
	ERR_FAIL_INDEX(p_point, get_point_count());
	ERR_FAIL_COND_MSG(get_type() == TYPE_SOFT, "Superdex can't apply forces to single points of soft actors.");
	group->apply_point_force(index, p_point, p_force);
}

void SuperdexDeformable3D::apply_point_impulse(int p_point, const Vector3 &p_impulse) {
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active.");
	ERR_FAIL_INDEX(p_point, get_point_count());
	ERR_FAIL_COND_MSG(get_type() == TYPE_SOFT, "Superdex can't apply impulses to single points of soft actors.");
	group->apply_point_impulse(index, p_point, p_impulse);
}

void SuperdexDeformable3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_point_count"), &SuperdexDeformable3D::get_point_count);
	ClassDB::bind_method(D_METHOD("get_point_position", "point"), &SuperdexDeformable3D::get_point_position);
	ClassDB::bind_method(D_METHOD("get_point_positions"), &SuperdexDeformable3D::get_point_positions);
	ClassDB::bind_method(D_METHOD("find_closest_point", "position"), &SuperdexDeformable3D::find_closest_point);
	ClassDB::bind_method(D_METHOD("pin_point", "point"), &SuperdexDeformable3D::pin_point);
	ClassDB::bind_method(D_METHOD("move_pinned_point", "point", "position"), &SuperdexDeformable3D::move_pinned_point);
	ClassDB::bind_method(D_METHOD("unpin_point", "point"), &SuperdexDeformable3D::unpin_point);
	ClassDB::bind_method(D_METHOD("unpin_all_points"), &SuperdexDeformable3D::unpin_all_points);
	ClassDB::bind_method(D_METHOD("is_point_pinned", "point"), &SuperdexDeformable3D::is_point_pinned);
	ClassDB::bind_method(D_METHOD("apply_point_force", "point", "force"), &SuperdexDeformable3D::apply_point_force);
	ClassDB::bind_method(D_METHOD("apply_point_impulse", "point", "impulse"), &SuperdexDeformable3D::apply_point_impulse);
}
