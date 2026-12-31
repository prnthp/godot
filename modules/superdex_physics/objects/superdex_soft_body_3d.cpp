/**************************************************************************/
/*  superdex_soft_body_3d.cpp                                             */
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

#include "superdex_soft_body_3d.h"

#include "../spaces/superdex_space_3d.h"

#include "core/config/engine.h"
#include "core/object/object.h"
#include "servers/rendering/rendering_server.h"

SuperdexActorGroup::Builder SuperdexSoftBody3D::_get_builder() const {
	SuperdexShellSettings settings;
	Object *object = ObjectDB::get_instance(instance_id);
	settings.name = object != nullptr ? object->to_string() : String("SoftBody3D");
	settings.damping = damping;
	settings.thickness = 0.01;

	SuperdexDeformableBuilder::Surface rest = surface;
	if (shrinking_factor != 0.0) {
		for (Vector3 &vertex : rest.vertices) {
			vertex *= MAX((real_t)1.0 - shrinking_factor, (real_t)0.01);
		}
	}
	settings.density = mass / MAX(rest.get_area(), (real_t)CMP_EPSILON2);

	// The stiffness is how much of an edge's error disappears in one iteration of Godot Physics. This is the
	// spring that does the same, assuming that all points are equally heavy.
	const real_t iteration = 1.0 / (Engine::get_singleton()->get_user_physics_ticks_per_second() * MAX(precision, 1));
	const real_t remaining = 1.0 / CLAMP(stiffness, (real_t)0.001, (real_t)0.99) - 1.0;
	const real_t spring = mass / rest.vertices.size() / (2.0 * iteration * iteration * remaining);
	// Of a surface made of equilateral triangles, where each edge is such a spring.
	settings.stretch_stiffness = MAX(spring * (real_t)(2.0 / Math::sqrt(3.0)), (real_t)1.0);
	settings.poisson_ratio = 1.0 / 3.0;
	// As if it was about a millimeter thick, because soft bodies don't have such a setting.
	settings.bend_stiffness = settings.stretch_stiffness * 1e-7;

	return SuperdexDeformableBuilder::build_shell(rest, shrinking_factor != 0.0 ? surface.vertices : PackedVector3Array(), Transform3D(), settings);
}

void SuperdexSoftBody3D::_create() {
	start_transform = Transform3D();
	if (space == nullptr || surface.indices.is_empty()) {
		return;
	}
	group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(_get_builder())));
	group->set_rid(rid);
	group->enable_contact_filter();
	group->set_contact_filter(filter);
	group->set_colliders({ instance_id });
	if (pressure > 0.0) {
		group->set_pressure(0, pressure);
	}
	for (const int point : pinned_points) {
		const int node = _get_node(point);
		if (node >= 0) {
			group->pin_point_in_place(0, node);
		}
	}
	space->add_object(group);
}

void SuperdexSoftBody3D::_destroy() {
	if (group.is_valid()) {
		space->remove_object(group);
		group.unref();
	}
}

void SuperdexSoftBody3D::_settings_changed() {
	if (group.is_valid()) {
		group->rebuild_actors(_get_builder(), true);
	}
}

int SuperdexSoftBody3D::_get_node(int p_point) const {
	ERR_FAIL_INDEX_V_MSG(p_point, (int)surface.sources.size(), -1, vformat("The soft body has no point %d. Its mesh has %d vertices.", p_point, surface.sources.size()));
	return surface.sources[p_point];
}

SuperdexActorGroup::ActorState SuperdexSoftBody3D::_get_state() const {
	if (group.is_valid() && group->is_ready() && group->get_actor_count() == 1) {
		return group->get_state(0);
	}
	SuperdexActorGroup::ActorState state;
	state.transform = start_transform;
	state.points = surface.vertices;
	return state;
}

void SuperdexSoftBody3D::set_instance_id(ObjectID p_id) {
	instance_id = p_id;
	if (group.is_valid()) {
		group->set_colliders({ instance_id });
	}
}

void SuperdexSoftBody3D::set_space(SuperdexSpace3D *p_space) {
	if (space == p_space) {
		return;
	}
	_destroy();
	space = p_space;
	_create();
}

void SuperdexSoftBody3D::set_mesh(RID p_mesh) {
	if (mesh == p_mesh) {
		return;
	}
	mesh = p_mesh;
	PackedVector3Array vertices;
	PackedInt32Array indices;
	if (mesh.is_valid()) {
		const Array arrays = RS::get_singleton()->mesh_surface_get_arrays(mesh, 0);
		if (!arrays.is_empty()) {
			vertices = arrays[RSE::ARRAY_VERTEX];
			indices = arrays[RSE::ARRAY_INDEX];
		}
	}
	set_triangles(vertices, indices);
	ERR_FAIL_COND_MSG(mesh.is_valid() && surface.indices.is_empty(), "The mesh of a soft body has no triangles.");
}

void SuperdexSoftBody3D::set_triangles(const PackedVector3Array &p_vertices, const PackedInt32Array &p_indices) {
	_destroy();
	surface = SuperdexDeformableBuilder::weld(p_vertices, p_indices);
	_create();
}

void SuperdexSoftBody3D::update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler) const {
	const SuperdexActorGroup::ActorState state = _get_state();
	if (state.points.is_empty()) {
		return;
	}
	AABB bounds(state.transform.xform(state.points[0]), Vector3());
	for (uint32_t i = 0; i < surface.sources.size(); i++) {
		const int node = surface.sources[i];
		if (node < 0 || node >= state.points.size()) {
			continue;
		}
		const Vector3 vertex = state.transform.xform(state.points[node]);
		bounds.expand_to(vertex);
		p_handler->set_vertex(i, vertex);
		if (node < state.normals.size()) {
			p_handler->set_normal(i, state.transform.basis.xform(state.normals[node]));
		}
	}
	p_handler->set_aabb(bounds);
}

AABB SuperdexSoftBody3D::get_bounds() const {
	const SuperdexActorGroup::ActorState state = _get_state();
	AABB bounds;
	for (int i = 0; i < state.points.size(); i++) {
		const Vector3 point = state.transform.xform(state.points[i]);
		if (i == 0) {
			bounds.position = point;
		}
		bounds.expand_to(point);
	}
	return bounds;
}

/* Settings */

void SuperdexSoftBody3D::set_collision_layer(uint32_t p_layer) {
	filter.layer = p_layer;
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexSoftBody3D::set_collision_mask(uint32_t p_mask) {
	filter.mask = p_mask;
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexSoftBody3D::add_exception(RID p_body) {
	filter.exceptions.insert(p_body);
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexSoftBody3D::remove_exception(RID p_body) {
	filter.exceptions.erase(p_body);
	if (group.is_valid()) {
		group->set_contact_filter(filter);
	}
}

void SuperdexSoftBody3D::set_mass(real_t p_mass) {
	ERR_FAIL_COND(p_mass <= 0.0);
	if (mass != p_mass) {
		mass = p_mass;
		_settings_changed();
	}
}

void SuperdexSoftBody3D::set_stiffness(real_t p_stiffness) {
	const real_t clamped = CLAMP(p_stiffness, (real_t)0.0, (real_t)1.0);
	if (stiffness != clamped) {
		stiffness = clamped;
		_settings_changed();
	}
}

void SuperdexSoftBody3D::set_shrinking_factor(real_t p_factor) {
	if (shrinking_factor != p_factor) {
		shrinking_factor = p_factor;
		_settings_changed();
	}
}

void SuperdexSoftBody3D::set_pressure(real_t p_pressure) {
	pressure = MAX(p_pressure, (real_t)0.0);
	if (group.is_valid()) {
		group->set_pressure(0, pressure);
	}
}

void SuperdexSoftBody3D::set_damping(real_t p_damping) {
	const real_t clamped = MAX(p_damping, (real_t)0.0);
	if (damping != clamped) {
		damping = clamped;
		_settings_changed();
	}
}

void SuperdexSoftBody3D::set_precision(int p_precision) {
	if (precision != p_precision) {
		precision = p_precision;
		// It's part of what the stiffness means.
		_settings_changed();
	}
}

/* Movement */

void SuperdexSoftBody3D::transform(const Transform3D &p_transform) {
	// The size of the mesh can't change, like in the other physics engines.
	const Transform3D change = p_transform.orthonormalized();
	if (group.is_null() || change.is_equal_approx(Transform3D())) {
		return;
	}
	if (!group->is_ready()) {
		start_transform = change * start_transform;
	}
	group->transform_points(0, change);
}

void SuperdexSoftBody3D::pin_point(int p_point, bool p_pin) {
	if (p_pin) {
		pinned_points.insert(p_point);
	} else if (!pinned_points.erase(p_point)) {
		return;
	}
	if (group.is_null()) {
		return;
	}
	const int node = _get_node(p_point);
	if (node < 0) {
		return;
	}
	if (p_pin) {
		group->pin_point_in_place(0, node);
		return;
	}
	for (const int other : pinned_points) {
		if (other < (int)surface.sources.size() && surface.sources[other] == node) {
			// It's still pinned by another vertex in the same place.
			return;
		}
	}
	group->unpin_point(0, node);
}

void SuperdexSoftBody3D::unpin_all_points() {
	pinned_points.clear();
	if (group.is_valid()) {
		group->unpin_all_points(0);
	}
}

void SuperdexSoftBody3D::move_point(int p_point, const Vector3 &p_position) {
	if (group.is_null()) {
		return;
	}
	const int node = _get_node(p_point);
	if (node < 0) {
		return;
	}
	if (pinned_points.has(p_point)) {
		group->pin_point(0, node, p_position);
	} else {
		group->set_point_position(0, node, p_position);
	}
}

Vector3 SuperdexSoftBody3D::get_point_position(int p_point) const {
	const int node = _get_node(p_point);
	const SuperdexActorGroup::ActorState state = _get_state();
	return node >= 0 && node < state.points.size() ? state.transform.xform(state.points[node]) : Vector3();
}

void SuperdexSoftBody3D::apply_point_impulse(int p_point, const Vector3 &p_impulse) {
	const int node = _get_node(p_point);
	if (group.is_valid() && node >= 0) {
		group->apply_point_impulse(0, node, p_impulse);
	}
}

void SuperdexSoftBody3D::apply_point_force(int p_point, const Vector3 &p_force) {
	const int node = _get_node(p_point);
	if (group.is_valid() && node >= 0) {
		group->apply_point_force(0, node, p_force);
	}
}

void SuperdexSoftBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (group.is_valid()) {
		group->apply_central_impulse(0, p_impulse);
	}
}

void SuperdexSoftBody3D::apply_central_force(const Vector3 &p_force) {
	if (group.is_valid()) {
		group->apply_central_force(0, p_force);
	}
}

SuperdexSoftBody3D::~SuperdexSoftBody3D() {
	_destroy();
}
