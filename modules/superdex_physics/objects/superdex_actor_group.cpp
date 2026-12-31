/**************************************************************************/
/*  superdex_actor_group.cpp                                              */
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

#include "superdex_actor_group.h"

#include "../misc/superdex_conversions.h"
#include "../superdex_physics_server_3d.h"

#include "core/error/error_macros.h"

#include <mochi_physics/mochi_physics.h>

#include <vector>

#define CHECK_SUPERDEX(m_error, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s: %s", m_what, m_error.GetDescription()))

static PackedVector3Array to_vectors(const mochi::Span<const mochi::real> &p_values) {
	PackedVector3Array vectors;
	vectors.resize(p_values.size() / 3);
	Vector3 *vectors_ptr = vectors.ptrw();
	for (int i = 0; i < vectors.size(); i++) {
		vectors_ptr[i] = Vector3(p_values[i * 3], p_values[i * 3 + 1], p_values[i * 3 + 2]);
	}
	return vectors;
}

static std::vector<mochi::real> to_reals(const PackedFloat64Array &p_values) {
	return std::vector<mochi::real>(p_values.ptr(), p_values.ptr() + p_values.size());
}

static PackedFloat64Array to_doubles(const std::vector<mochi::real> &p_values) {
	PackedFloat64Array doubles;
	for (mochi::real value : p_values) {
		doubles.push_back(value);
	}
	return doubles;
}

static std::vector<mochi::real> to_reals(const PackedVector3Array &p_vectors) {
	std::vector<mochi::real> reals;
	reals.reserve(p_vectors.size() * 3);
	for (const Vector3 &vector : p_vectors) {
		for (int i = 0; i < 3; i++) {
			reals.push_back((mochi::real)vector[i]);
		}
	}
	return reals;
}

static PackedVector3Array get_points(const mochi::Actor *p_actor, mochi::Error &r_error) {
	if (p_actor->GetType() != mochi::ActorType::Rod) {
		return to_vectors(p_actor->GetNodePositionsLocal(r_error));
	}
	const mochi::MeshDataView mesh = p_actor->GetMesh();
	std::vector<mochi::real> positions(mesh.coordinates.size());
	std::vector<mochi::real> axes(mesh.connectivity.size() / 2 * 3);
	p_actor->GetRodPose(mochi::Span<mochi::real>(positions.data(), positions.size()), mochi::Span<mochi::real>(axes.data(), axes.size()), r_error);
	for (size_t i = 0; i < positions.size(); i++) {
		positions[i] += mesh.coordinates[i];
	}
	return to_vectors(mochi::Span<const mochi::real>(positions.data(), positions.size()));
}

static bool is_deformable(SuperdexActorGroup::ActorType p_type) {
	return p_type == SuperdexActorGroup::ACTOR_SOFT || p_type == SuperdexActorGroup::ACTOR_SHELL || p_type == SuperdexActorGroup::ACTOR_ROD;
}

// Assumes that all elements are made of the same material.
static LocalVector<real_t> get_point_weights(const mochi::MeshDataView &p_mesh) {
	const PackedVector3Array vertices = to_vectors(p_mesh.coordinates);
	LocalVector<real_t> weights;
	weights.resize_initialized(vertices.size());
	const int size = p_mesh.nodesPerElement;
	real_t total = 0.0;
	for (int i = 0; size >= 2 && i + size <= (int)p_mesh.connectivity.size(); i += size) {
		const Vector3 origin = vertices[p_mesh.connectivity[i]];
		const Vector3 a = vertices[p_mesh.connectivity[i + 1]] - origin;
		const Vector3 b = size > 2 ? vertices[p_mesh.connectivity[i + 2]] - origin : Vector3();
		const Vector3 c = size > 3 ? vertices[p_mesh.connectivity[i + 3]] - origin : Vector3();
		const real_t measure = size == 2 ? a.length() : (size == 3 ? a.cross(b).length() : Math::abs(a.cross(b).dot(c)));
		for (int j = 0; j < size; j++) {
			weights[p_mesh.connectivity[i + j]] += measure;
			total += measure;
		}
	}
	for (real_t &weight : weights) {
		weight /= MAX(total, (real_t)CMP_EPSILON2);
	}
	return weights;
}

/* Simulation */

void SuperdexActorGroup::_add_actor(mochi::Scene *p_scene, mochi::Actor *p_actor, bool p_is_link, const String &p_link_name) {
	mochi::Error error;
	ActorInfo info;
	info.name = p_is_link ? p_link_name : String::utf8(p_actor->GetName());
	info.handle = p_actor->GetHandle().value;
	info.is_static = p_actor->IsStatic();
	bool visual = false;

	switch (p_actor->GetType()) {
		case mochi::ActorType::Articulated:
			info.type = ACTOR_ARTICULATED;
			break;
		case mochi::ActorType::Soft:
			info.type = ACTOR_SOFT;
			break;
		case mochi::ActorType::Shell:
			info.type = ACTOR_SHELL;
			break;
		case mochi::ActorType::Rod:
			info.type = ACTOR_ROD;
			break;
		default:
			info.type = p_is_link ? ACTOR_LINK : ACTOR_RIGID;
			break;
	}

	if (info.type == ACTOR_SOFT || info.type == ACTOR_SHELL || info.type == ACTOR_ROD) {
		visual = p_actor->GetVisualMesh().connectivity.size() > 0;
		if (info.type != ACTOR_ROD) {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::NodePositions, error);
		}
		if (visual) {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::VisualNodePositions, error);
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::VisualNodeNormals, error);
		} else if (info.type != ACTOR_ROD) {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::SurfaceNodePositions, error);
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::SurfaceNodeNormals, error);
		}
		if (visual || info.type != ACTOR_ROD) {
			const mochi::MeshDataView mesh = visual ? p_actor->GetVisualMesh() : p_actor->GetSurfaceMesh();
			info.rest_vertices = to_vectors(mesh.coordinates);
			info.indices.resize(mesh.connectivity.size() / 3 * 3);
			int32_t *indices_ptr = info.indices.ptrw();
			for (int i = 0; i + 2 < info.indices.size(); i += 3) {
				indices_ptr[i] = mesh.connectivity[i];
				indices_ptr[i + 1] = mesh.connectivity[i + 2];
				indices_ptr[i + 2] = mesh.connectivity[i + 1];
			}
		}
		if (!p_actor->IsNestedSoftActor()) {
			info.mass = p_actor->GetMass(error);
		}
		deformables[actors.size()].weights = get_point_weights(p_actor->GetMesh());
	} else if (info.type != ACTOR_ARTICULATED && !info.is_static) {
		info.mass = p_actor->GetMass(error);
	}

	if (info.type == ACTOR_RIGID || info.type == ACTOR_LINK) {
		const mochi::MeshDataView mesh = p_actor->GetSurfaceMesh();
		info.faces.resize(mesh.connectivity.size() / 3 * 3);
		Vector3 *faces_ptr = info.faces.ptrw();
		for (int i = 0; i < info.faces.size(); i++) {
			// Godot's winding is the other way around.
			const int node = mesh.connectivity[i % 3 == 0 ? i : (i % 3 == 1 ? i + 1 : i - 1)] * 3;
			faces_ptr[i] = Vector3(mesh.coordinates[node], mesh.coordinates[node + 1], mesh.coordinates[node + 2]);
		}
	}

	LocalVector<Pair<mochi::Actor *, String>> links;
	LocalVector<mochi::Actor *> nested_soft_actors;
	if (info.type == ACTOR_ARTICULATED) {
		const mochi::ArticulatedShapeInfo shape = p_actor->GetArticulatedShapeInfo(error);
		info.dof_count = p_actor->GetNumDofs();
		const mochi::Span<const mochi::ActorHandle> link_handles = p_actor->GetNestedLinkActors(error);
		info.link_count = link_handles.size();
		for (int i = 0; i < info.link_count; i++) {
			Joint joint;
			joint.name = String::utf8(shape.jointNames[i].c_str());
			joint.first_dof = shape.dofInfo[i].offset;
			joint.translation_dofs = shape.dofInfo[i].transSize;
			joint.rotation_dofs = shape.dofInfo[i].rotSize;
			const int dofs = joint.translation_dofs + joint.rotation_dofs;
			for (int j = 0; j < dofs; j++) {
				double limits[2] = { -Math::INF, Math::INF };
				if (dofs <= 3 && !shape.jointMinLimits.empty() && !shape.jointMaxLimits.empty()) {
					// With one degree of freedom, limits are multiplied by the axis. Otherwise there's one for each component.
					const mochi::Real3 &axis = shape.jointAxes[i];
					int component = j;
					if (dofs == 1) {
						component = Math::abs(axis[1]) > Math::abs(axis[0]) ? 1 : 0;
						component = Math::abs(axis[2]) > Math::abs(axis[component]) ? 2 : component;
					}
					const mochi::Real3 values[2] = { shape.jointMinLimits[i], shape.jointMaxLimits[i] };
					for (int k = 0; k < 2; k++) {
						if (Math::is_finite(values[k][component])) {
							limits[k] = values[k][component] / (dofs == 1 ? axis[component] : mochi::real(1));
						}
					}
				}
				joint.lower_limits.push_back(limits[0]);
				joint.upper_limits.push_back(limits[1]);
			}
			info.joints.push_back(joint);
			links.push_back(Pair<mochi::Actor *, String>(p_scene->GetActor(link_handles[i]), String::utf8(shape.linkNames[i].c_str())));
		}
		for (const mochi::ActorHandle &handle : p_actor->GetNestedSoftActors(error)) {
			nested_soft_actors.push_back(p_scene->GetActor(handle));
		}
	}

	actors.push_back(p_actor);
	has_visual_mesh.push_back(visual);
	new_infos.push_back(info);
	step_states.push_back(ActorState());
	CHECK_SUPERDEX(error, vformat("set up '%s'", info.name));

	for (const Pair<mochi::Actor *, String> &link : links) {
		_add_actor(p_scene, link.first, true, link.second);
	}
	for (mochi::Actor *actor : nested_soft_actors) {
		_add_actor(p_scene, actor, false, String());
	}
}

PackedVector3Array SuperdexActorGroup::_get_points(int p_actor, mochi::Error &r_error) const {
	const Deformable *deformable = deformables.getptr(p_actor);
	return deformable != nullptr && !deformable->new_points.is_empty() ? deformable->new_points : get_points(actors[p_actor], r_error);
}

PackedVector3Array SuperdexActorGroup::get_step_points(int p_index) const {
	mochi::Error error;
	const PackedVector3Array points = to_godot(actors[p_index]->GetRootTransform()).xform(_get_points(p_index, error));
	ERR_FAIL_COND_V_MSG(!error.IsOK(), PackedVector3Array(), vformat("Superdex failed to read the points of '%s': %s", new_infos[p_index].name, error.GetDescription()));
	return points;
}

PackedVector3Array SuperdexActorGroup::_get_point_velocities(int p_actor, mochi::Error &r_error) const {
	const Deformable *deformable = deformables.getptr(p_actor);
	return deformable != nullptr && !deformable->new_velocities.is_empty() ? deformable->new_velocities : to_vectors(actors[p_actor]->GetNodeVelocitiesLocal(r_error));
}

void SuperdexActorGroup::_set_points(int p_actor, const PackedVector3Array &p_points, mochi::Error &r_error) {
	const std::vector<mochi::real> values = to_reals(p_points);
	actors[p_actor]->SetNodePositionsLocal(mochi::Span<const mochi::real>(values.data(), values.size()), r_error);
	if (Deformable *deformable = deformables.getptr(p_actor)) {
		deformable->new_points = p_points;
	}
}

void SuperdexActorGroup::_set_point_velocities(int p_actor, const PackedVector3Array &p_velocities, mochi::Error &r_error) {
	const std::vector<mochi::real> values = to_reals(p_velocities);
	actors[p_actor]->SetNodeVelocitiesLocal(mochi::Span<const mochi::real>(values.data(), values.size()), r_error);
	if (Deformable *deformable = deformables.getptr(p_actor)) {
		deformable->new_velocities = p_velocities;
	}
}

void SuperdexActorGroup::_forget_new_points() {
	for (KeyValue<int, Deformable> &E : deformables) {
		E.value.new_points.clear();
		E.value.new_velocities.clear();
	}
}

void SuperdexActorGroup::_rebuild(mochi::Scene *p_scene) {
	struct Saved {
		// Global, because Superdex moves the transform along with the points.
		PackedVector3Array points;
		PackedVector3Array velocities;
		HashMap<int, Pin> pins;
		real_t pressure = 0.0;
		// Only for rods.
		mochi::TransformRT transform;
		std::vector<mochi::real> displacements;
		std::vector<mochi::real> axes;
	};
	mochi::Error error;
	HashMap<int, Saved> saved;
	if (rebuild_keeps_state) {
		for (const KeyValue<int, Deformable> &E : deformables) {
			if (actors[E.key]->IsNestedSoftActor()) {
				continue;
			}
			Saved state;
			if (new_infos[E.key].type == ACTOR_ROD) {
				const int point_count = E.value.weights.size();
				state.transform = actors[E.key]->GetRootTransform();
				state.displacements.resize(point_count * 3);
				state.axes.resize((point_count - 1) * 3);
				actors[E.key]->GetRodPose(mochi::Span<mochi::real>(state.displacements.data(), state.displacements.size()), mochi::Span<mochi::real>(state.axes.data(), state.axes.size()), error);
				for (const KeyValue<int, Pin> &F : E.value.pins) {
					Pin pin = F.value;
					pin.constraint = nullptr;
					state.pins.insert(F.key, pin);
				}
				saved.insert(E.key, state);
				continue;
			}
			const Transform3D transform = to_godot(actors[E.key]->GetRootTransform());
			state.points = transform.xform(_get_points(E.key, error));
			state.velocities = Transform3D(transform.basis).xform(_get_point_velocities(E.key, error));
			state.pins = E.value.pins;
			state.pressure = E.value.pressure;
			saved.insert(E.key, state);
		}
	}
	destroy(p_scene);
	create(p_scene);
	for (const KeyValue<int, Saved> &E : saved) {
		Deformable *deformable = deformables.getptr(E.key);
		if (deformable != nullptr && new_infos[E.key].type == ACTOR_ROD && deformable->weights.size() * 3 == E.value.displacements.size()) {
			actors[E.key]->SetRootTransform(E.value.transform, error);
			actors[E.key]->SetRodPose(mochi::Span<const mochi::real>(E.value.displacements.data(), E.value.displacements.size()), mochi::Span<const mochi::real>(E.value.axes.data(), E.value.axes.size()), error);
			deformable->pins = E.value.pins;
			deformable->pins_changed = !deformable->pins.is_empty();
			continue;
		}
		if (deformable == nullptr || (int)deformable->weights.size() != E.value.points.size()) {
			continue;
		}
		const Transform3D inverse = to_godot(actors[E.key]->GetRootTransform()).affine_inverse();
		_set_points(E.key, inverse.xform(E.value.points), error);
		_set_point_velocities(E.key, Transform3D(inverse.basis).xform(E.value.velocities), error);
		deformable->pins = E.value.pins;
		deformable->pins_changed = !deformable->pins.is_empty();
		deformable->pressure = E.value.pressure;
	}
	CHECK_SUPERDEX(error, "replace actors");
}

void SuperdexActorGroup::create(mochi::Scene *p_scene) {
	new_infos_ready = true;
	actors_changed = true;
	if (!step_builder(p_scene, result)) {
		return;
	}
	mochi::Error error;
	for (uint32_t i = 0; i < result.actors.size(); i++) {
		const int index = actors.size();
		_add_actor(p_scene, result.actors[i], false, String());
		if (const PackedVector3Array *points = result.start_points.getptr(i)) {
			_set_points(index, *points, error);
		}
	}
	CHECK_SUPERDEX(error, "set the shape of an actor");
}

void SuperdexActorGroup::destroy(mochi::Scene *p_scene) {
	for (const KeyValue<int, Deformable> &E : deformables) {
		for (const KeyValue<int, Pin> &F : E.value.pins) {
			if (F.value.constraint != nullptr) {
				p_scene->DestroyConstraint(F.value.constraint);
			}
		}
	}
	deformables.clear();
	for (mochi::Constraint *constraint : result.constraints) {
		p_scene->DestroyConstraint(constraint);
	}
	if (result.extension) {
		result.extension->destroy(p_scene);
	} else {
		for (mochi::Actor *actor : result.actors) {
			p_scene->DestroyActor(actor);
		}
	}
	result = BuildResult();
	actors.clear();
	new_infos.clear();
	step_states.clear();
	applied_forces.clear();
	joint_forces.clear();
	link_forces.clear();
	has_visual_mesh.clear();
	contact_queries.clear();
	new_contacts.clear();
}

void SuperdexActorGroup::_apply_pins(mochi::Scene *p_scene, int p_actor, Deformable &r_deformable, real_t p_fraction) {
	if (!r_deformable.pins_changed) {
		return;
	}
	mochi::Error error;
	mochi::Actor *actor = actors[p_actor];
	std::vector<int> points;
	std::vector<mochi::real> positions;
	for (KeyValue<int, Pin> &E : r_deformable.pins) {
		const mochi::Real3 position = to_superdex(E.value.previous.lerp(E.value.target, p_fraction));
		if (new_infos[p_actor].type == ACTOR_ROD) {
			if (E.value.constraint == nullptr) {
				mochi::DeformableNodePositionConstraintParams params;
				params.actor = actor->GetHandle();
				params.nodeIndex = E.key;
				params.position = position;
				E.value.constraint = p_scene->CreateDeformableNodePositionConstraint(params, error);
			} else {
				E.value.constraint->SetTargetPosition(position, error);
			}
			continue;
		}
		points.push_back(E.key);
		for (int i = 0; i < 3; i++) {
			positions.push_back(position[i]);
		}
	}
	if (new_infos[p_actor].type != ACTOR_ROD) {
		actor->ClearBoundaryConditions();
		if (!points.empty()) {
			actor->AddBoundaryConditionNodesWorld(mochi::Span<const int>(points.data(), points.size()), mochi::Span<const mochi::real>(positions.data(), positions.size()), error);
		}
	}
	if (p_fraction >= 1.0) {
		r_deformable.pins_changed = false;
		for (KeyValue<int, Pin> &E : r_deformable.pins) {
			// The next step still has to know that it stopped.
			r_deformable.pins_changed |= new_infos[p_actor].type == ACTOR_ROD && E.value.previous != E.value.target;
			E.value.previous = E.value.target;
		}
	}
	CHECK_SUPERDEX(error, vformat("pin '%s'", new_infos[p_actor].name));
}

void SuperdexActorGroup::_add_pressure(int p_actor, real_t p_pressure, LocalVector<Vector3> &r_forces) const {
	mochi::Error error;
	const mochi::Actor *actor = actors[p_actor];
	const PackedVector3Array points = _get_points(p_actor, error);
	const mochi::MeshDataView mesh = actor->GetMesh();
	if (points.is_empty() || !error.IsOK()) {
		return;
	}
	const auto get_volume = [&](const PackedVector3Array &p_points) {
		real_t volume = 0.0;
		const Vector3 origin = p_points[0];
		for (int i = 0; i + 2 < (int)mesh.connectivity.size(); i += 3) {
			volume += (p_points[mesh.connectivity[i]] - origin).dot((p_points[mesh.connectivity[i + 1]] - origin).cross(p_points[mesh.connectivity[i + 2]] - origin)) / 6.0;
		}
		return volume;
	};
	// It would explode if it got squashed completely.
	const real_t volume = MAX(get_volume(points), (real_t)0.05 * Math::abs(get_volume(to_vectors(mesh.coordinates))));
	if (volume < (real_t)CMP_EPSILON2) {
		return;
	}
	const Basis basis = to_godot(actor->GetRootTransform()).basis;
	for (int i = 0; i + 2 < (int)mesh.connectivity.size(); i += 3) {
		const int *nodes = &mesh.connectivity[i];
		const Vector3 area = (points[nodes[1]] - points[nodes[0]]).cross(points[nodes[2]] - points[nodes[0]]) * 0.5;
		const Vector3 force = basis.xform(area) * (p_pressure / volume / 3.0);
		for (int j = 0; j < 3; j++) {
			r_forces[nodes[j]] += force;
		}
	}
}

void SuperdexActorGroup::_apply_deformable_forces(int p_actor, const Force &p_force, double p_step, bool p_with_impulses) {
	mochi::Error error;
	mochi::Actor *actor = actors[p_actor];
	const Vector3 force = p_force.force + (p_with_impulses ? p_force.impulse / p_step : Vector3());

	if (new_infos[p_actor].type == ACTOR_SOFT) {
		// They don't support external forces, but the first thing that a step does with forces is the same as this.
		const Vector3 change = to_godot(actor->GetRootTransform()).basis.xform_inv(force * (p_step / MAX(new_infos[p_actor].mass, (real_t)CMP_EPSILON2)));
		if (change != Vector3()) {
			PackedVector3Array velocities = _get_point_velocities(p_actor, error);
			for (Vector3 &velocity : velocities) {
				velocity += change;
			}
			_set_point_velocities(p_actor, velocities, error);
		}
		CHECK_SUPERDEX(error, vformat("apply forces to '%s'", new_infos[p_actor].name));
		return;
	}

	const Deformable &deformable = deformables[p_actor];
	const LocalVector<real_t> &weights = deformable.weights;
	LocalVector<Vector3> forces;
	for (const real_t weight : weights) {
		forces.push_back(force * weight);
	}
	for (const Pair<int, Vector3> &point_force : p_force.point_forces) {
		if (point_force.first >= 0 && point_force.first < (int)forces.size()) {
			forces[point_force.first] += point_force.second;
		}
	}
	if (p_with_impulses) {
		for (const Pair<int, Vector3> &point_impulse : p_force.point_impulses) {
			if (point_impulse.first >= 0 && point_impulse.first < (int)forces.size()) {
				forces[point_impulse.first] += point_impulse.second / p_step;
			}
		}
	}
	if (deformable.pressure > 0.0) {
		_add_pressure(p_actor, deformable.pressure, forces);
	}
	// Rods also have an angle at each point.
	const int stride = new_infos[p_actor].type == ACTOR_ROD ? 4 : 3;
	std::vector<int> dofs;
	std::vector<mochi::real> values;
	for (uint32_t i = 0; i < forces.size(); i++) {
		for (int j = 0; j < 3 && forces[i] != Vector3(); j++) {
			dofs.push_back(i * stride + j);
			values.push_back((mochi::real)forces[i][j]);
		}
	}
	actor->SetExternalForcesOnDofs(mochi::Span<const int>(dofs.data(), dofs.size()), mochi::Span<const mochi::real>(values.data(), values.size()), error);
	applied_forces.insert(p_actor, force);
	CHECK_SUPERDEX(error, vformat("apply forces to '%s'", new_infos[p_actor].name));
}

void SuperdexActorGroup::_get_total_force(const mochi::Actor *p_actor, const Force &p_force, double p_step, bool p_with_impulses, Vector3 &r_force, Vector3 &r_torque) {
	mochi::Error error;
	const Vector3 center = to_godot(p_actor->GetCenterOfMassTransform(error)).origin - to_godot(p_actor->GetRootTransform()).origin;
	r_force = p_force.force;
	r_torque = p_force.torque;
	for (const Pair<Vector3, Vector3> &force_at : p_force.forces_at) {
		r_force += force_at.first;
		r_torque += (force_at.second - center).cross(force_at.first);
	}
	if (p_with_impulses) {
		r_force += p_force.impulse / p_step;
		r_torque += p_force.torque_impulse / p_step;
		for (const Pair<Vector3, Vector3> &impulse_at : p_force.impulses_at) {
			r_force += impulse_at.first / p_step;
			r_torque += (impulse_at.second - center).cross(impulse_at.first) / p_step;
		}
	}
	CHECK_SUPERDEX(error, "find the center of mass");
}

void SuperdexActorGroup::_apply_link_forces(double p_step, bool p_with_impulses) {
	HashMap<int, std::vector<double>> previous;
	SWAP(previous, link_forces);
	for (const KeyValue<int, Force> &E : step_forces) {
		if (E.key >= (int)actors.size() || new_infos[E.key].type != ACTOR_LINK) {
			continue;
		}
		// Links come after their articulation.
		int articulation = E.key;
		while (new_infos[articulation].type != ACTOR_ARTICULATED) {
			articulation--;
		}
		Vector3 force;
		Vector3 torque;
		_get_total_force(actors[E.key], E.value, p_step, p_with_impulses, force, torque);

		// How fast each joint moves the link, which is also how much of the force it feels.
		mochi::Error error;
		const mochi::Span<const mochi::real> jacobian = actors[E.key]->GetArticulatedJacobian(error);
		CHECK_SUPERDEX(error, vformat("apply forces to '%s'", new_infos[E.key].name));
		const int dof_count = new_infos[articulation].dof_count;
		ERR_CONTINUE((int)jacobian.size() != dof_count * 6);
		std::vector<double> &values = link_forces[articulation];
		values.resize(dof_count);
		for (int i = 0; i < dof_count; i++) {
			for (int j = 0; j < 3; j++) {
				values[i] += jacobian[j * dof_count + i] * force[j] + jacobian[(j + 3) * dof_count + i] * torque[j];
			}
		}
	}
	for (const KeyValue<int, std::vector<double>> &E : link_forces) {
		_apply_joint_forces(E.key);
	}
	for (const KeyValue<int, std::vector<double>> &E : previous) {
		if (!link_forces.has(E.key) && E.key < (int)actors.size()) {
			_apply_joint_forces(E.key);
		}
	}
	if (result.extension) {
		const std::vector<double> *values = link_forces.getptr(0);
		result.extension->link_forces = values != nullptr ? *values : std::vector<double>();
	}
}

void SuperdexActorGroup::_apply_joint_forces(int p_actor) {
	std::vector<int> dofs(new_infos[p_actor].dof_count);
	std::vector<mochi::real> values(dofs.size());
	for (const HashMap<int, std::vector<double>> *forces_by_actor : { &joint_forces, &link_forces }) {
		if (const std::vector<double> *forces_of_actor = forces_by_actor->getptr(p_actor)) {
			for (size_t i = 0; i < MIN(values.size(), forces_of_actor->size()); i++) {
				values[i] += (mochi::real)(*forces_of_actor)[i];
			}
		}
	}
	for (size_t i = 0; i < dofs.size(); i++) {
		dofs[i] = i;
	}
	mochi::Error error;
	actors[p_actor]->SetExternalForcesOnDofs(mochi::Span<const int>(dofs.data(), dofs.size()), mochi::Span<const mochi::real>(values.data(), values.size()), error);
	CHECK_SUPERDEX(error, "set joint forces");
}

void SuperdexActorGroup::_apply_changes(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {
	if (p_index > 0) {
		_forget_new_points();
	} else {
		if (rebuild) {
			rebuild = false;
			_rebuild(p_scene);
		}
		for (const Command &command : step_commands) {
			command(p_scene, actors);
		}
		step_commands.clear();
	}
	for (KeyValue<int, Deformable> &E : deformables) {
		_apply_pins(p_scene, E.key, E.value, real_t(p_index + 1) / p_count);
	}
	for (const KeyValue<int, Force> &E : step_forces) {
		if (E.key < (int)actors.size() && new_infos[E.key].type == ACTOR_SOFT) {
			_apply_deformable_forces(E.key, E.value, p_step, p_index == 0);
		}
	}
	// This depends on the shape, so it's different every time.
	for (const KeyValue<int, Deformable> &E : deformables) {
		if (E.value.pressure > 0.0) {
			const Force *force = step_forces.getptr(E.key);
			_apply_deformable_forces(E.key, force != nullptr ? *force : Force(), p_step, p_index == 0);
		}
	}
	_apply_link_forces(p_step, p_index == 0);
	if (p_index > 1) {
		return;
	}

	// Forces that ended have to be set to zero.
	HashMap<int, Vector3> previous_forces;
	SWAP(previous_forces, applied_forces);
	for (const KeyValue<int, Vector3> &E : previous_forces) {
		const Deformable *deformable = deformables.getptr(E.key);
		if (!step_forces.has(E.key) && E.key < (int)actors.size() && (deformable == nullptr || deformable->pressure <= 0.0)) {
			actors[E.key]->ClearExternalForces();
		}
	}
	for (const KeyValue<int, Force> &E : step_forces) {
		if (E.key < (int)actors.size() && (new_infos[E.key].type == ACTOR_SHELL || new_infos[E.key].type == ACTOR_ROD)) {
			if (deformables[E.key].pressure > 0.0) {
				continue;
			}
			_apply_deformable_forces(E.key, E.value, p_step, p_index == 0);
			continue;
		}
		if (E.key >= (int)actors.size() || new_infos[E.key].type != ACTOR_RIGID || new_infos[E.key].is_static) {
			continue;
		}
		mochi::Error error;
		mochi::Actor *actor = actors[E.key];
		Vector3 force;
		Vector3 torque;
		_get_total_force(actor, E.value, p_step, p_index == 0, force, torque);
		static constexpr int AXES[6] = { 0, 1, 2, 3, 4, 5 };
		const mochi::real values[6] = {
			(mochi::real)force.x, (mochi::real)force.y, (mochi::real)force.z,
			(mochi::real)torque.x, (mochi::real)torque.y, (mochi::real)torque.z
		};
		actor->SetExternalForcesOnDofs(mochi::Span<const int>(AXES, 6), mochi::Span<const mochi::real>(values, 6), error);
		applied_forces.insert(E.key, force);
		CHECK_SUPERDEX(error, "apply forces");
	}
}

void SuperdexActorGroup::_read_state(uint32_t p_index) {
	mochi::Error error;
	const mochi::Actor *actor = actors[p_index];
	const ActorInfo &info = new_infos[p_index];
	ActorState &state = step_states[p_index];
	state.transform = to_godot(actor->GetRootTransform());
	if (is_deformable(info.type)) {
		state.points = get_points(actor, error);
	}

	switch (info.type) {
		case ACTOR_RIGID:
		case ACTOR_LINK: {
			state.linear_velocity = to_godot(actor->GetLinearVelocity(error));
			state.angular_velocity = to_godot(actor->GetAngularVelocity(error));
		} break;
		case ACTOR_ARTICULATED: {
			std::vector<mochi::real> values(info.dof_count);
			actor->GetArticulatedPose(mochi::Span<mochi::real>(values.data(), values.size()), error);
			state.dof_positions = to_doubles(values);
			actor->GetArticulatedJointVelocities(mochi::Span<mochi::real>(values.data(), values.size()), error);
			state.dof_velocities = to_doubles(values);
		} break;
		case ACTOR_ROD:
			if (!has_visual_mesh[p_index]) {
				state.vertices = state.points;
				break;
			}
			[[fallthrough]];
		case ACTOR_SOFT:
		case ACTOR_SHELL: {
			state.vertices = to_vectors(has_visual_mesh[p_index] ? actor->GetVisualMeshNodePositionsLocal(error) : actor->GetSurfaceMeshNodePositionsLocal(error));
			state.normals = to_vectors(has_visual_mesh[p_index] ? actor->GetVisualMeshNodeNormalsLocal(error) : actor->GetSurfaceMeshNodeNormalsLocal(error));
		} break;
	}
	CHECK_SUPERDEX(error, vformat("read the state of '%s'", info.name));
}

void SuperdexActorGroup::pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {
	_apply_changes(p_scene, p_step, p_index, p_count);
	if (p_index == 0) {
		_update_contact_queries();
	}
	if (result.extension) {
		// After the forces from above, which would replace its own.
		result.extension->pre_substep(p_scene, p_step, p_index, p_count);
	}
}

LocalVector<int> SuperdexActorGroup::_get_articulation_parts(int p_index) const {
	LocalVector<int> parts;
	if (p_index < (int)actors.size() && new_infos[p_index].type == ACTOR_ARTICULATED) {
		for (int i = p_index + 1; i < (int)actors.size() && (new_infos[i].type == ACTOR_LINK || actors[i]->IsNestedSoftActor()); i++) {
			parts.push_back(i);
		}
	}
	return parts;
}

LocalVector<SuperdexActorGroup::Contact> SuperdexActorGroup::_get_contacts(int p_index) const {
	LocalVector<Contact> contacts;
	if (!step_monitored.has(p_index)) {
		return contacts;
	}
	if (const LocalVector<Contact> *own = new_contacts.getptr(p_index)) {
		contacts = *own;
	}
	const LocalVector<int> parts = _get_articulation_parts(p_index);
	const auto is_part = [&](uint64_t p_actor) {
		for (const int part : parts) {
			if (new_infos[part].handle == p_actor) {
				return true;
			}
		}
		return false;
	};
	HashMap<uint64_t, int> indices;
	for (const int part : parts) {
		const LocalVector<Contact> *part_contacts = new_contacts.getptr(part);
		if (part_contacts == nullptr) {
			continue;
		}
		for (const Contact &contact : *part_contacts) {
			if (is_part(contact.actor)) {
				continue;
			}
			const int *index = indices.getptr(contact.actor);
			if (index == nullptr) {
				indices.insert(contact.actor, contacts.size());
				contacts.push_back(contact);
				continue;
			}
			contacts[*index].force += contact.force;
			for (const ContactPoint &point : contact.points) {
				contacts[*index].points.push_back(point);
			}
		}
	}
	return contacts;
}

void SuperdexActorGroup::_update_contact_queries() {
	new_contacts.clear();
	HashSet<int> needed(step_monitored);
	for (const int index : step_monitored) {
		for (const int part : _get_articulation_parts(index)) {
			needed.insert(part);
		}
	}
	LocalVector<int> unused;
	for (const KeyValue<int, uint64_t> &E : contact_queries) {
		if (!needed.has(E.key)) {
			actors[E.key]->CancelQuery(mochi::QueryHandle{ E.value });
			unused.push_back(E.key);
		}
	}
	for (const int index : unused) {
		contact_queries.erase(index);
	}
	for (const int index : needed) {
		if (index >= (int)actors.size() || contact_queries.has(index) || !actors[index]->IsQuerySupported(mochi::QueryType::ContactPoints)) {
			continue;
		}
		mochi::Error error;
		contact_queries.insert(index, actors[index]->RegisterQuery(mochi::QueryType::ContactPoints, error).value);
		CHECK_SUPERDEX(error, vformat("report the contacts of '%s'", new_infos[index].name));
	}
}

void SuperdexActorGroup::post_substep(mochi::Scene *p_scene, int p_index, int p_count) {
	for (const KeyValue<int, uint64_t> &E : contact_queries) {
		mochi::Error error;
		const mochi::ActorHandle handle = actors[E.key]->GetHandle();
		const mochi::Span<const mochi::ContactPoint> points = actors[E.key]->GetContactPointsWorld(error);
		CHECK_SUPERDEX(error, vformat("read the contacts of '%s'", new_infos[E.key].name));
		LocalVector<Contact> &contacts = new_contacts[E.key];
		for (const mochi::ContactPoint &point : points) {
			const Vector3 force = to_godot(point.force);
			if (force == Vector3() && point.distance > 0) {
				// Only close to each other.
				continue;
			}
			if (point.actorA == point.actorB) {
				// Cloth that folds.
				continue;
			}
			const bool is_a = point.actorA == handle;
			const uint64_t other = (is_a ? point.actorB : point.actorA).value;
			Contact *contact = nullptr;
			for (Contact &existing : contacts) {
				if (existing.actor == other) {
					contact = &existing;
					break;
				}
			}
			if (contact == nullptr) {
				contacts.push_back(Contact());
				contact = &contacts[contacts.size() - 1];
				contact->actor = other;
			}
			const real_t direction = is_a ? 1.0 : -1.0;
			contact->force += force * direction / p_count;
			if (p_index == p_count - 1) {
				ContactPoint contact_point;
				contact_point.position = to_godot(is_a ? point.posA : point.posB);
				contact_point.normal = to_godot(point.normal) * direction;
				contact_point.force = force * direction;
				contact_point.velocity = (to_godot(point.pointVelocityA) - to_godot(point.pointVelocityB)) * direction;
				contact->points.push_back(contact_point);
			}
		}
	}
}

void SuperdexActorGroup::post_step(mochi::Scene *p_scene, double p_duration) {
	_forget_new_points();
	if (result.extension) {
		result.extension->post_step(p_scene, p_duration);
	}
	for (uint32_t i = 0; i < actors.size(); i++) {
		_read_state(i);
		step_states[i].contacts = _get_contacts(i);
	}
}

/* Physics server */

void SuperdexActorGroup::send_commands(int p_ticks) {
	MutexLock lock(mutex);
	step_builder = builder;
	step_commands = commands;
	commands.clear();
	step_forces.clear();
	SWAP(step_forces, forces);
	for (KeyValue<int, Force> &E : step_forces) {
		// Skipped ticks must not make forces stronger.
		E.value.force /= p_ticks;
		E.value.torque /= p_ticks;
		for (Pair<Vector3, Vector3> &force_at : E.value.forces_at) {
			force_at.first /= p_ticks;
		}
		for (Pair<int, Vector3> &point_force : E.value.point_forces) {
			point_force.second /= p_ticks;
		}
	}
	step_filter = filter;
	step_monitored = monitored;
	rebuild = rebuild_requested;
	rebuild_keeps_state = keep_state_requested;
	if (rebuild_requested) {
		rebuild_requested = false;
		// The previous results have a different number of actors.
		ready = ready && keep_state_requested;
	}
}

void SuperdexActorGroup::_create_query_bodies() {
	PhysicsServer3D *server = SuperdexPhysicsServer3D::get_singleton()->get_query_server();
	for (uint32_t i = 0; i < infos.size(); i++) {
		if (infos[i].faces.is_empty()) {
			continue;
		}
		QueryBody query_body;
		query_body.actor = i;
		query_body.shape = server->concave_polygon_shape_create();
		// Jolt ignores triangles that are smaller than about a millimeter, which are common in small objects.
		constexpr real_t MIN_SIZE = 0.004;
		constexpr real_t SCALE = 256.0;
		PackedVector3Array faces = infos[i].faces;
		bool has_small_faces = false;
		for (int j = 0; j + 2 < faces.size() && !has_small_faces; j += 3) {
			has_small_faces = (faces[j + 1] - faces[j]).cross(faces[j + 2] - faces[j]).length() < MIN_SIZE * MIN_SIZE;
		}
		if (has_small_faces) {
			for (Vector3 &vertex : faces) {
				vertex *= SCALE;
			}
		}
		Dictionary data;
		data["faces"] = faces;
		data["backface_collision"] = false;
		server->shape_set_data(query_body.shape, data);

		query_body.body = server->body_create();
		server->body_set_mode(query_body.body, infos[i].is_static ? PS3DE::BODY_MODE_STATIC : PS3DE::BODY_MODE_KINEMATIC);
		server->body_add_shape(query_body.body, query_body.shape, Transform3D(Basis::from_scale(Vector3(1, 1, 1) * (has_small_faces ? 1.0 / SCALE : 1.0))));
		server->body_set_state(query_body.body, PS3DE::BODY_STATE_TRANSFORM, step_states[i].transform);
		server->body_set_space(query_body.body, space);
		query_bodies.push_back(query_body);
	}
	query_settings_changed = true;
}

void SuperdexActorGroup::_free_query_bodies() {
	PhysicsServer3D *server = SuperdexPhysicsServer3D::get_singleton()->get_query_server();
	for (const QueryBody &query_body : query_bodies) {
		server->free_rid(query_body.body);
		server->free_rid(query_body.shape);
	}
	query_bodies.clear();
}

void SuperdexActorGroup::exit_space() {
	_free_query_bodies();
	space = RID();
}

void SuperdexActorGroup::apply_results() {
	MutexLock lock(mutex);
	if (new_infos_ready) {
		new_infos_ready = false;
		infos = new_infos;
		_free_query_bodies();
		_create_query_bodies();
	}
	PhysicsServer3D *server = SuperdexPhysicsServer3D::get_singleton()->get_query_server();
	for (const QueryBody &query_body : query_bodies) {
		if (query_settings_changed) {
			server->body_set_collision_layer(query_body.body, collision_layer);
			if (query_body.actor < (int)colliders.size()) {
				server->body_attach_object_instance_id(query_body.body, colliders[query_body.actor]);
			}
		}
		const Transform3D &transform = step_states[query_body.actor].transform;
		if (query_body.actor >= (int)states.size() || transform != states[query_body.actor].transform) {
			server->body_set_state(query_body.body, PS3DE::BODY_STATE_TRANSFORM, transform);
		}
	}
	query_settings_changed = false;
	states = step_states;
	ready = !rebuild_requested || keep_state_requested;
	just_updated = true;
}

bool SuperdexActorGroup::find_collider(uint64_t p_actor, RID &r_collider, ObjectID &r_collider_id) const {
	MutexLock lock(mutex);
	for (uint32_t i = 0; i < infos.size(); i++) {
		if (infos[i].handle != p_actor) {
			continue;
		}
		if (i < colliders.size()) {
			r_collider_id = colliders[i];
		}
		for (const QueryBody &query_body : query_bodies) {
			if (query_body.actor == (int)i) {
				r_collider = query_body.body;
			}
		}
		return true;
	}
	return false;
}

void SuperdexActorGroup::find_contact_colliders(const std::function<bool(uint64_t, Collider &)> &p_find) {
	LocalVector<Pair<uint64_t, Collider>> found;
	const auto find = [&](uint64_t p_actor) {
		for (const Pair<uint64_t, Collider> &pair : found) {
			if (pair.first == p_actor) {
				return pair.second;
			}
		}
		Collider collider;
		p_find(p_actor, collider);
		found.push_back({ p_actor, collider });
		return collider;
	};
	// Without locking, since this may ask this group as well. Nothing else changes the results of a step.
	for (ActorState &state : step_states) {
		for (Contact &contact : state.contacts) {
			contact.collider = find(contact.actor);
		}
	}
	MutexLock lock(mutex);
	for (uint32_t i = 0; i < states.size() && i < step_states.size(); i++) {
		states[i].contacts = step_states[i].contacts;
	}
}

void SuperdexActorGroup::call_queries() {
	Callable callback;
	{
		MutexLock lock(mutex);
		if (!just_updated) {
			return;
		}
		just_updated = false;
		callback = updated_callback;
	}
	if (callback.is_valid()) {
		callback.call();
	}
}

/* Any thread */

void SuperdexActorGroup::set_updated_callback(const Callable &p_callback) {
	MutexLock lock(mutex);
	updated_callback = p_callback;
}

void SuperdexActorGroup::set_colliders(const LocalVector<ObjectID> &p_colliders) {
	MutexLock lock(mutex);
	colliders = p_colliders;
	query_settings_changed = true;
}

void SuperdexActorGroup::set_collision_layer(uint32_t p_layer) {
	MutexLock lock(mutex);
	collision_layer = p_layer;
	query_settings_changed = true;
}

void SuperdexActorGroup::set_contact_monitor(int p_index, bool p_enabled) {
	MutexLock lock(mutex);
	if (p_enabled) {
		monitored.insert(p_index);
	} else {
		monitored.erase(p_index);
	}
}

bool SuperdexActorGroup::is_ready() const {
	MutexLock lock(mutex);
	return ready;
}

int SuperdexActorGroup::get_actor_count() const {
	MutexLock lock(mutex);
	return infos.size();
}

SuperdexActorGroup::ActorInfo SuperdexActorGroup::get_info(int p_index) const {
	MutexLock lock(mutex);
	ERR_FAIL_UNSIGNED_INDEX_V((uint32_t)p_index, infos.size(), ActorInfo());
	return infos[p_index];
}

SuperdexActorGroup::ActorState SuperdexActorGroup::get_state(int p_index) const {
	MutexLock lock(mutex);
	ERR_FAIL_UNSIGNED_INDEX_V((uint32_t)p_index, states.size(), ActorState());
	return states[p_index];
}

LocalVector<SuperdexActorGroup::ActorState> SuperdexActorGroup::get_states() const {
	MutexLock lock(mutex);
	return LocalVector<ActorState>(states);
}

void SuperdexActorGroup::queue_command(const Command &p_command) {
	MutexLock lock(mutex);
	commands.push_back(p_command);
}

void SuperdexActorGroup::set_contact_filter(const ContactFilter &p_filter) {
	MutexLock lock(mutex);
	filter = p_filter;
}

void SuperdexActorGroup::rebuild_actors(const Builder &p_builder, bool p_keep_state) {
	MutexLock lock(mutex);
	if (!p_keep_state) {
		commands.clear();
		forces.clear();
	}
	// If the state shouldn't be kept, asking for a second one before it happens doesn't change that.
	keep_state_requested = p_keep_state && (!rebuild_requested || keep_state_requested);
	rebuild_requested = true;
	builder = p_builder;
}

void SuperdexActorGroup::pin_point(int p_index, int p_point, const Vector3 &p_position) {
	queue_command([this, p_index, p_point, p_position](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		Deformable *deformable = deformables.getptr(p_index);
		ERR_FAIL_NULL_MSG(deformable, "Only soft, shell and rod actors have points.");
		ERR_FAIL_INDEX(p_point, (int)deformable->weights.size());
		Pin *pin = deformable->pins.getptr(p_point);
		if (pin == nullptr) {
			mochi::Error error;
			const PackedVector3Array points = get_points(p_actors[p_index], error);
			CHECK_SUPERDEX(error, "pin a point");
			pin = &deformable->pins.insert(p_point, Pin())->value;
			pin->previous = to_godot(p_actors[p_index]->GetRootTransform()).xform(points[p_point]);
		}
		pin->target = p_position;
		deformable->pins_changed = true;
	});
}

void SuperdexActorGroup::pin_point_in_place(int p_index, int p_point) {
	queue_command([this, p_index, p_point](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		Deformable *deformable = deformables.getptr(p_index);
		ERR_FAIL_NULL_MSG(deformable, "Only soft, shell and rod actors have points.");
		ERR_FAIL_INDEX(p_point, (int)deformable->weights.size());
		if (deformable->pins.has(p_point)) {
			return;
		}
		mochi::Error error;
		const PackedVector3Array points = _get_points(p_index, error);
		CHECK_SUPERDEX(error, "pin a point");
		Pin pin;
		pin.previous = to_godot(p_actors[p_index]->GetRootTransform()).xform(points[p_point]);
		pin.target = pin.previous;
		deformable->pins.insert(p_point, pin);
		deformable->pins_changed = true;
	});
}

void SuperdexActorGroup::set_point_position(int p_index, int p_point, const Vector3 &p_position) {
	queue_command([this, p_index, p_point, p_position](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		PackedVector3Array points = _get_points(p_index, error);
		PackedVector3Array velocities = _get_point_velocities(p_index, error);
		CHECK_SUPERDEX(error, "move a point");
		ERR_FAIL_INDEX(p_point, points.size());
		ERR_FAIL_COND(velocities.size() != points.size());
		points.set(p_point, to_godot(p_actors[p_index]->GetRootTransform()).xform_inv(p_position));
		velocities.set(p_point, Vector3());
		_set_points(p_index, points, error);
		_set_point_velocities(p_index, velocities, error);
		CHECK_SUPERDEX(error, "move a point");
	});
}

void SuperdexActorGroup::transform_points(int p_index, const Transform3D &p_transform) {
	queue_command([this, p_index, p_transform](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		const Transform3D root = to_godot(p_actors[p_index]->GetRootTransform());
		const Transform3D local = root.affine_inverse() * p_transform * root;
		PackedVector3Array points = _get_points(p_index, error);
		for (Vector3 &point : points) {
			point = local.xform(point);
		}
		PackedVector3Array velocities;
		velocities.resize_initialized(points.size());
		_set_points(p_index, points, error);
		_set_point_velocities(p_index, velocities, error);
		if (Deformable *deformable = deformables.getptr(p_index)) {
			for (KeyValue<int, Pin> &E : deformable->pins) {
				E.value.previous = p_transform.xform(E.value.previous);
				E.value.target = p_transform.xform(E.value.target);
			}
			deformable->pins_changed = true;
		}
		CHECK_SUPERDEX(error, "move an actor");
	});
}

void SuperdexActorGroup::set_pressure(int p_index, real_t p_pressure) {
	queue_command([this, p_index, p_pressure](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		Deformable *deformable = deformables.getptr(p_index);
		ERR_FAIL_NULL_MSG(deformable, "Only deformable actors have a pressure.");
		if (deformable->pressure > 0.0 && p_pressure <= 0.0) {
			p_actors[p_index]->ClearExternalForces();
		}
		deformable->pressure = p_pressure;
	});
}

void SuperdexActorGroup::unpin_point(int p_index, int p_point) {
	queue_command([this, p_index, p_point](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		Deformable *deformable = deformables.getptr(p_index);
		Pin *pin = deformable != nullptr ? deformable->pins.getptr(p_point) : nullptr;
		if (pin == nullptr) {
			return;
		}
		if (pin->constraint != nullptr) {
			p_scene->DestroyConstraint(pin->constraint);
		}
		deformable->pins.erase(p_point);
		deformable->pins_changed = true;
	});
}

void SuperdexActorGroup::unpin_all_points(int p_index) {
	queue_command([this, p_index](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		Deformable *deformable = deformables.getptr(p_index);
		if (deformable == nullptr) {
			return;
		}
		for (const KeyValue<int, Pin> &E : deformable->pins) {
			if (E.value.constraint != nullptr) {
				p_scene->DestroyConstraint(E.value.constraint);
			}
		}
		deformable->pins.clear();
		deformable->pins_changed = true;
	});
}

void SuperdexActorGroup::apply_point_force(int p_index, int p_point, const Vector3 &p_force) {
	MutexLock lock(mutex);
	forces[p_index].point_forces.push_back(Pair<int, Vector3>(p_point, p_force));
}

void SuperdexActorGroup::apply_point_impulse(int p_index, int p_point, const Vector3 &p_impulse) {
	MutexLock lock(mutex);
	forces[p_index].point_impulses.push_back(Pair<int, Vector3>(p_point, p_impulse));
}

void SuperdexActorGroup::set_transform(int p_index, const Transform3D &p_transform) {
	queue_command([p_index, transform = to_superdex(p_transform)](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		p_actors[p_index]->SetRootTransform(transform, error);
		if (error.IsOK() && p_actors[p_index]->IsStatic()) {
			// Otherwise it would sweep there, hitting everything on its way.
			p_actors[p_index]->SetVelocity(mochi::Real3{ 0, 0, 0 }, mochi::Real3{ 0, 0, 0 }, error);
		}
		CHECK_SUPERDEX(error, "move an actor");
	});
}

void SuperdexActorGroup::set_velocity(int p_index, const Vector3 &p_linear, const Vector3 &p_angular) {
	queue_command([p_index, linear = to_superdex(p_linear), angular = to_superdex(p_angular)](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		p_actors[p_index]->SetVelocity(linear, angular, error);
		CHECK_SUPERDEX(error, "set the velocity of an actor");
	});
}

void SuperdexActorGroup::apply_force(int p_index, const Vector3 &p_force, const Vector3 &p_position) {
	MutexLock lock(mutex);
	forces[p_index].forces_at.push_back(Pair<Vector3, Vector3>(p_force, p_position));
}

void SuperdexActorGroup::apply_central_force(int p_index, const Vector3 &p_force) {
	MutexLock lock(mutex);
	forces[p_index].force += p_force;
}

void SuperdexActorGroup::apply_torque(int p_index, const Vector3 &p_torque) {
	MutexLock lock(mutex);
	forces[p_index].torque += p_torque;
}

void SuperdexActorGroup::apply_impulse(int p_index, const Vector3 &p_impulse, const Vector3 &p_position) {
	MutexLock lock(mutex);
	forces[p_index].impulses_at.push_back(Pair<Vector3, Vector3>(p_impulse, p_position));
}

void SuperdexActorGroup::apply_central_impulse(int p_index, const Vector3 &p_impulse) {
	MutexLock lock(mutex);
	forces[p_index].impulse += p_impulse;
}

void SuperdexActorGroup::apply_torque_impulse(int p_index, const Vector3 &p_impulse) {
	MutexLock lock(mutex);
	forces[p_index].torque_impulse += p_impulse;
}

void SuperdexActorGroup::set_dof_positions(int p_index, const PackedFloat64Array &p_positions) {
	queue_command([p_index, values = to_reals(p_positions)](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		p_actors[p_index]->SetArticulatedPoseFromJoints(mochi::Span<const mochi::real>(values.data(), values.size()), error);
		CHECK_SUPERDEX(error, "set joint positions");
	});
}

void SuperdexActorGroup::set_dof_velocities(int p_index, const PackedFloat64Array &p_velocities) {
	queue_command([p_index, values = to_reals(p_velocities)](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		mochi::Error error;
		p_actors[p_index]->SetArticulatedJointVelocities(mochi::Span<const mochi::real>(values.data(), values.size()), error);
		CHECK_SUPERDEX(error, "set joint velocities");
	});
}

void SuperdexActorGroup::set_dof_forces(int p_index, const PackedFloat64Array &p_forces) {
	std::vector<double> values(p_forces.ptr(), p_forces.ptr() + p_forces.size());
	queue_command([this, p_index, values](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		ERR_FAIL_COND_MSG((int)values.size() != new_infos[p_index].dof_count, vformat("'%s' needs %d joint forces, but got %d.", new_infos[p_index].name, new_infos[p_index].dof_count, (int64_t)values.size()));
		joint_forces[p_index] = values;
		_apply_joint_forces(p_index);
	});
}
