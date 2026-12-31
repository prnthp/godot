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
		if (visual) {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::VisualNodePositions, error);
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::VisualNodeNormals, error);
		} else if (info.type == ACTOR_ROD) {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::NodePositions, error);
		} else {
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::SurfaceNodePositions, error);
			(void)p_actor->RegisterQueryAndCompute(mochi::QueryType::SurfaceNodeNormals, error);
		}
		if (visual || info.type != ACTOR_ROD) {
			const mochi::MeshDataView mesh = visual ? p_actor->GetVisualMesh() : p_actor->GetSurfaceMesh();
			info.indices.resize(mesh.connectivity.size() / 3 * 3);
			int32_t *indices_ptr = info.indices.ptrw();
			for (int i = 0; i + 2 < info.indices.size(); i += 3) {
				indices_ptr[i] = mesh.connectivity[i];
				indices_ptr[i + 1] = mesh.connectivity[i + 2];
				indices_ptr[i + 2] = mesh.connectivity[i + 1];
			}
		}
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
	}

	actors.push_back(p_actor);
	has_visual_mesh.push_back(visual);
	new_infos.push_back(info);
	step_states.push_back(ActorState());
	CHECK_SUPERDEX(error, vformat("set up '%s'", info.name));

	for (const Pair<mochi::Actor *, String> &link : links) {
		_add_actor(p_scene, link.first, true, link.second);
	}
}

void SuperdexActorGroup::create(mochi::Scene *p_scene) {
	new_infos_ready = true;
	if (!step_builder(p_scene, result)) {
		return;
	}
	for (mochi::Actor *actor : result.actors) {
		_add_actor(p_scene, actor, false, String());
	}
}

void SuperdexActorGroup::destroy(mochi::Scene *p_scene) {
	for (mochi::Constraint *constraint : result.constraints) {
		p_scene->DestroyConstraint(constraint);
	}
	for (mochi::Actor *actor : result.actors) {
		p_scene->DestroyActor(actor);
	}
	result = BuildResult();
	actors.clear();
	new_infos.clear();
	step_states.clear();
	applied_forces.clear();
	has_visual_mesh.clear();
}

void SuperdexActorGroup::pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {
	if (p_index == 0) {
		if (rebuild) {
			rebuild = false;
			destroy(p_scene);
			create(p_scene);
		}
		for (const Command &command : step_commands) {
			command(p_scene, actors);
		}
		step_commands.clear();
	}
	if (p_index > 1) {
		return;
	}

	// Forces that ended have to be set to zero.
	HashMap<int, Vector3> previous_forces;
	SWAP(previous_forces, applied_forces);
	for (const KeyValue<int, Vector3> &E : previous_forces) {
		if (!step_forces.has(E.key) && E.key < (int)actors.size()) {
			actors[E.key]->ClearExternalForces();
		}
	}
	for (const KeyValue<int, Force> &E : step_forces) {
		if (E.key >= (int)actors.size() || new_infos[E.key].type != ACTOR_RIGID || new_infos[E.key].is_static) {
			continue;
		}
		mochi::Error error;
		mochi::Actor *actor = actors[E.key];
		const Vector3 center = to_godot(actor->GetCenterOfMassTransform(error)).origin - to_godot(actor->GetRootTransform()).origin;
		Vector3 force = E.value.force;
		Vector3 torque = E.value.torque;
		for (const Pair<Vector3, Vector3> &force_at : E.value.forces_at) {
			force += force_at.first;
			torque += (force_at.second - center).cross(force_at.first);
		}
		if (p_index == 0) {
			force += E.value.impulse / p_step;
			torque += E.value.torque_impulse / p_step;
			for (const Pair<Vector3, Vector3> &impulse_at : E.value.impulses_at) {
				force += impulse_at.first / p_step;
				torque += (impulse_at.second - center).cross(impulse_at.first) / p_step;
			}
		}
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
				state.vertices = to_vectors(actor->GetNodePositionsLocal(error));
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

void SuperdexActorGroup::post_step(mochi::Scene *p_scene, double p_duration) {
	for (uint32_t i = 0; i < actors.size(); i++) {
		_read_state(i);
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
	}
	rebuild = rebuild_requested;
	if (rebuild_requested) {
		rebuild_requested = false;
		// The previous results have a different number of actors.
		ready = false;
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
		Dictionary data;
		data["faces"] = infos[i].faces;
		data["backface_collision"] = false;
		server->shape_set_data(query_body.shape, data);

		query_body.body = server->body_create();
		server->body_set_mode(query_body.body, infos[i].is_static ? PS3DE::BODY_MODE_STATIC : PS3DE::BODY_MODE_KINEMATIC);
		server->body_add_shape(query_body.body, query_body.shape);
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
	ready = !rebuild_requested;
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

void SuperdexActorGroup::rebuild_actors(const Builder &p_builder) {
	MutexLock lock(mutex);
	commands.clear();
	forces.clear();
	rebuild_requested = true;
	builder = p_builder;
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
	queue_command([p_index, values = to_reals(p_forces)](mochi::Scene *p_scene, const LocalVector<mochi::Actor *> &p_actors) {
		ERR_FAIL_INDEX(p_index, (int)p_actors.size());
		std::vector<int> dofs(values.size());
		for (size_t i = 0; i < dofs.size(); i++) {
			dofs[i] = i;
		}
		mochi::Error error;
		p_actors[p_index]->SetExternalForcesOnDofs(mochi::Span<const int>(dofs.data(), dofs.size()), mochi::Span<const mochi::real>(values.data(), values.size()), error);
		CHECK_SUPERDEX(error, "set joint forces");
	});
}
