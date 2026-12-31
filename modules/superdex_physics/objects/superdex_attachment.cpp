/**************************************************************************/
/*  superdex_attachment.cpp                                               */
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

#include "superdex_attachment.h"

#include "../misc/superdex_conversions.h"
#include "../spaces/superdex_simulation.h"

#include <mochi_physics/mochi_physics.h>

#define CHECK_SUPERDEX(m_error, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s: %s", m_what, m_error.GetDescription()))
#define CHECK_SUPERDEX_V(m_error, m_what) \
	ERR_FAIL_COND_V_MSG(!m_error.IsOK(), false, vformat("Superdex failed to %s: %s", m_what, m_error.GetDescription()))

static LocalVector<uint64_t> get_handles(const LocalVector<mochi::Actor *> &p_actors) {
	LocalVector<uint64_t> handles;
	for (const mochi::Actor *actor : p_actors) {
		handles.push_back(actor->GetHandle().value);
	}
	return handles;
}

static mochi::Constraint *get_constraint(mochi::Scene *p_scene, uint64_t p_handle) {
	mochi::ConstraintHandle handle;
	handle.value = p_handle;
	return p_scene->GetConstraint(handle);
}

/* Simulation */

bool SuperdexAttachment::_find_target(real_t p_fraction, Target &r_target) const {
	if (step_settings.body.is_valid()) {
		SuperdexSimulation::BodyPose pose;
		if (!simulation->get_body_pose(step_settings.body, p_fraction, pose)) {
			return false;
		}
		r_target.actor = pose.actor;
		r_target.local_transform = pose.local_transform;
		r_target.transform = pose.transform;
		r_target.colliders = simulation->get_body_actors(step_settings.body);
		return true;
	}
	if (step_settings.group.is_valid()) {
		mochi::Actor *actor = step_settings.group->get_step_actor(step_settings.group_index);
		if (actor == nullptr) {
			return false;
		}
		const SuperdexActorGroup::ActorType type = step_settings.group->get_step_type(step_settings.group_index);
		if (type == SuperdexActorGroup::ACTOR_ARTICULATED || (step_settings.group == step_settings.deformable && step_settings.group_index == step_settings.deformable_index)) {
			return false;
		}
		r_target.is_deformable = type != SuperdexActorGroup::ACTOR_RIGID && type != SuperdexActorGroup::ACTOR_LINK;
		if (r_target.is_deformable && actor->IsNestedSoftActor()) {
			return false;
		}
		r_target.actor = actor->IsStatic() ? nullptr : actor;
		r_target.transform = to_godot(actor->GetRootTransform());
		r_target.colliders.push_back(actor);
		return true;
	}
	r_target.transform = previous_transform.interpolate_with(step_settings.transform, p_fraction);
	return true;
}

void SuperdexAttachment::_find_points(const Target &p_target) {
	ties.clear();
	const PackedVector3Array points = step_settings.deformable->get_step_points(step_settings.deformable_index);
	const Vector3 center = step_settings.transform.origin;
	const auto add = [&](int p_point) {
		Tie tie;
		tie.point = p_point;
		tie.position = p_target.transform.affine_inverse().xform(points[p_point]);
		ties.push_back(tie);
	};

	if (!step_settings.points.is_empty()) {
		HashSet<int> added;
		for (const int point : step_settings.points) {
			ERR_CONTINUE_MSG(point < 0 || point >= points.size(), vformat("There's no point %d to attach. The deformable actor has %d points.", point, points.size()));
			if (!added.has(point)) {
				added.insert(point);
				add(point);
			}
		}
	} else {
		int closest = -1;
		for (int i = 0; i < points.size(); i++) {
			const real_t distance = points[i].distance_to(center);
			if (step_settings.radius > 0.0 && distance <= step_settings.radius) {
				add(i);
			}
			if (closest < 0 || distance < points[closest].distance_to(center)) {
				closest = i;
			}
		}
		if (step_settings.radius <= 0.0 && closest >= 0) {
			add(closest);
		}
	}

	if (!p_target.is_deformable) {
		return;
	}
	// Each point gets its own partner, or a whole region would be pulled into a single point.
	struct Candidate {
		real_t distance = 0.0;
		uint32_t tie = 0;
		int other_point = 0;
		bool operator<(const Candidate &p_other) const { return distance < p_other.distance; }
	};
	const PackedVector3Array other_points = step_settings.group->get_step_points(step_settings.group_index);
	LocalVector<Candidate> candidates;
	for (uint32_t i = 0; i < ties.size(); i++) {
		for (int j = 0; j < other_points.size(); j++) {
			candidates.push_back({ points[ties[i].point].distance_to(other_points[j]), i, j });
		}
	}
	candidates.sort();
	HashSet<int> used;
	for (const Candidate &candidate : candidates) {
		if (ties[candidate.tie].other_point < 0 && !used.has(candidate.other_point)) {
			ties[candidate.tie].other_point = candidate.other_point;
			used.insert(candidate.other_point);
		}
	}
	for (int i = (int)ties.size() - 1; i >= 0; i--) {
		if (ties[i].other_point < 0) {
			ties.remove_at(i);
		}
	}
}

bool SuperdexAttachment::_is_intact(mochi::Scene *p_scene, const Target &p_target) const {
	if (!attached || step_settings.deformable->get_step_actor(step_settings.deformable_index)->GetHandle().value != deformable_actor) {
		return false;
	}
	if ((p_target.actor != nullptr ? p_target.actor->GetHandle().value : 0) != target_actor || (p_target.actor == nullptr) != (anchor != nullptr)) {
		return false;
	}
	const LocalVector<uint64_t> colliders = get_handles(p_target.colliders);
	if (colliders.size() != target_colliders.size()) {
		return false;
	}
	for (uint32_t i = 0; i < colliders.size(); i++) {
		if (colliders[i] != target_colliders[i]) {
			return false;
		}
	}
	for (const Tie &tie : ties) {
		if (get_constraint(p_scene, tie.constraint) == nullptr) {
			return false;
		}
	}
	return step_settings.keep_direction == applied_settings.keep_direction && step_settings.exclude_collision == applied_settings.exclude_collision;
}

real_t SuperdexAttachment::_get_saturation() const {
	return step_settings.max_force > 0.0 && step_settings.stiffness > 0.0 ? step_settings.max_force / step_settings.stiffness : (real_t)-1.0;
}

bool SuperdexAttachment::_create_constraints(mochi::Scene *p_scene, const Target &p_target) {
	const Ref<SuperdexActorGroup> &group = step_settings.deformable;
	const mochi::Actor *deformable = group->get_step_actor(step_settings.deformable_index);
	mochi::ActorHandle rigid;
	if (p_target.actor != nullptr) {
		rigid = p_target.actor->GetHandle();
	} else {
		anchor_transform = p_target.transform.orthonormalized();
		anchor = simulation->create_anchor(anchor_transform);
		ERR_FAIL_NULL_V(anchor, false);
		rigid = anchor->GetHandle();
	}

	mochi::Error error;
	for (Tie &tie : ties) {
		mochi::Constraint *constraint = nullptr;
		if (p_target.is_deformable) {
			mochi::DeformableNodeToDeformableNodeConstraintParams params;
			params.actorA = deformable->GetHandle();
			params.nodeIndexA = tie.point;
			params.actorB = rigid;
			params.nodeIndexB = tie.other_point;
			params.stiffness = step_settings.stiffness;
			params.damping = step_settings.damping;
			params.saturation = _get_saturation();
			constraint = p_scene->CreateDeformableNodeToDeformableNodeConstraint(params, error);
		} else {
			mochi::DeformableNodeToRigidConstraintParams params;
			params.deformableActor = deformable->GetHandle();
			params.deformableNodeIndex = tie.point;
			params.rigidActor = rigid;
			params.rigidLocalPos = to_superdex(p_target.local_transform.affine_inverse().xform(tie.position));
			params.fixToDeformablePos = false;
			params.stiffness = step_settings.stiffness;
			params.damping = step_settings.damping;
			params.saturation = _get_saturation();
			constraint = p_scene->CreateDeformableNodeToRigidConstraint(params, error);
		}
		CHECK_SUPERDEX_V(error, "attach a point");
		tie.constraint = constraint->GetHandle().value;
		tie.query = constraint->RegisterQuery(mochi::QueryType::ConstraintForce, error).value;
		CHECK_SUPERDEX_V(error, "measure the force of an attachment");
	}

	if (step_settings.keep_direction && !p_target.is_deformable && group->get_step_type(step_settings.deformable_index) == SuperdexActorGroup::ACTOR_ROD) {
		const PackedVector3Array points = group->get_step_points(step_settings.deformable_index);
		HashSet<int> elements;
		for (const Tie &tie : ties) {
			// The last point only has a segment before it.
			elements.insert(MIN(tie.point, (int)points.size() - 2));
		}
		for (const int element : elements) {
			// As if both ends of the segment were attached.
			Direction direction;
			direction.length = points[element].distance_to(points[element + 1]);
			const real_t scale = direction.length * direction.length;
			mochi::RodElementRotationToRigidConstraintParams params;
			params.rigidActor = rigid;
			params.rodActor = deformable->GetHandle();
			params.elementIndex = element;
			params.stiffness = step_settings.stiffness * scale;
			params.damping = step_settings.damping * scale;
			params.saturation = step_settings.max_force > 0.0 ? _get_saturation() / direction.length : (real_t)-1.0;
			const mochi::Constraint *constraint = p_scene->CreateRodElementRotationToRigidConstraint(params, error);
			CHECK_SUPERDEX_V(error, "attach the direction of a rod");
			direction.constraint = constraint->GetHandle().value;
			directions.push_back(direction);
		}
	}
	return true;
}

void SuperdexAttachment::_attach(mochi::Scene *p_scene, const Target &p_target) {
	const mochi::Actor *deformable = step_settings.deformable->get_step_actor(step_settings.deformable_index);
	attached = true;
	deformable_actor = deformable->GetHandle().value;
	target_actor = p_target.actor != nullptr ? p_target.actor->GetHandle().value : 0;
	target_colliders = get_handles(p_target.colliders);
	if (!_create_constraints(p_scene, p_target)) {
		// Trying again wouldn't change anything.
		_detach(p_scene);
		ties.clear();
		return;
	}
	if (step_settings.exclude_collision) {
		for (const uint64_t collider : target_colliders) {
			if (collider != deformable_actor) {
				ignored_actors.push_back(collider);
				simulation->ignore_contact(deformable_actor, collider);
			}
		}
	}
}

void SuperdexAttachment::_detach(mochi::Scene *p_scene) {
	if (!attached) {
		return;
	}
	attached = false;
	// Superdex destroys them together with the actors that they belong to.
	for (Tie &tie : ties) {
		p_scene->DestroyConstraint(get_constraint(p_scene, tie.constraint));
		tie.constraint = 0;
	}
	for (const Direction &direction : directions) {
		p_scene->DestroyConstraint(get_constraint(p_scene, direction.constraint));
	}
	directions.clear();
	for (const uint64_t collider : ignored_actors) {
		simulation->restore_contact(deformable_actor, collider);
	}
	ignored_actors.clear();
	if (anchor != nullptr) {
		simulation->destroy_anchor(anchor);
		anchor = nullptr;
	}
}

void SuperdexAttachment::_update_strength(mochi::Scene *p_scene) {
	if (step_settings.stiffness == applied_settings.stiffness && step_settings.damping == applied_settings.damping && step_settings.max_force == applied_settings.max_force) {
		return;
	}
	mochi::Error error;
	for (const Tie &tie : ties) {
		mochi::Constraint *constraint = get_constraint(p_scene, tie.constraint);
		constraint->SetStiffness(step_settings.stiffness, error);
		constraint->SetDamping(step_settings.damping, error);
		constraint->SetSaturation(_get_saturation(), error);
	}
	for (const Direction &direction : directions) {
		mochi::Constraint *constraint = get_constraint(p_scene, direction.constraint);
		const real_t scale = direction.length * direction.length;
		constraint->SetStiffness(step_settings.stiffness * scale, error);
		constraint->SetDamping(step_settings.damping * scale, error);
		constraint->SetSaturation(step_settings.max_force > 0.0 ? _get_saturation() / direction.length : (real_t)-1.0, error);
	}
	CHECK_SUPERDEX(error, "change an attachment");
}

void SuperdexAttachment::destroy(mochi::Scene *p_scene) {
	_detach(p_scene);
	ties.clear();
}

void SuperdexAttachment::pre_solve(SuperdexSimulation &p_simulation, mochi::Scene *p_scene, int p_index, int p_count) {
	simulation = &p_simulation;
	Target target;
	if (p_index == 0) {
		step_state = State();
		step_state.selection = step_settings.selection;
		const bool is_new = step_settings.selection != applied_settings.selection;
		if (is_new) {
			_detach(p_scene);
			ties.clear();
			previous_transform = step_settings.transform;
		}
		const mochi::Actor *deformable = step_settings.deformable.is_valid() ? step_settings.deformable->get_step_actor(step_settings.deformable_index) : nullptr;
		if (is_new && deformable != nullptr && deformable->IsNestedSoftActor()) {
			applied_settings.selection = step_settings.selection;
			ERR_FAIL_MSG("Superdex can't attach the soft parts of an articulation. Attach something to its links instead.");
		}
		// They can come back, for example if the shape of a body changes.
		if (deformable == nullptr || deformable->IsNestedSoftActor() || !_find_target(0.0, target)) {
			_detach(p_scene);
			// Until they exist, there's nothing to choose from.
			applied_settings.selection = step_settings.selection - (ties.is_empty() && (deformable == nullptr || !deformable->IsNestedSoftActor()) ? 1 : 0);
			return;
		}
		if (!is_new && !attached) {
			// The actor could have been replaced by one with a different shape.
			const int point_count = step_settings.deformable->get_step_points(step_settings.deformable_index).size();
			const int other_point_count = target.is_deformable ? step_settings.group->get_step_points(step_settings.group_index).size() : 0;
			for (const Tie &tie : ties) {
				if (tie.point >= point_count || tie.other_point >= other_point_count) {
					_find_points(target);
					break;
				}
			}
		}
		if (is_new) {
			_find_points(target);
		}
		if (!ties.is_empty() && !_is_intact(p_scene, target)) {
			_detach(p_scene);
			_attach(p_scene, target);
		} else if (attached) {
			_update_strength(p_scene);
		}
		applied_settings = step_settings;
		for (const Tie &tie : ties) {
			step_state.points.push_back(tie.point);
		}
	}

	if (anchor != nullptr) {
		target = Target();
		if (_find_target(real_t(p_index + 1) / p_count, target)) {
			const Transform3D transform = target.transform.orthonormalized();
			if (transform != anchor_transform) {
				anchor_transform = transform;
				simulation->move_anchor(anchor, transform);
			}
		}
	}
	if (p_index == p_count - 1) {
		previous_transform = step_settings.transform;
	}
}

void SuperdexAttachment::post_substep(mochi::Scene *p_scene, int p_index, int p_count) {
	if (!attached) {
		return;
	}
	// The forces are in the coordinates of the actor.
	const Basis basis = to_godot(step_settings.deformable->get_step_actor(step_settings.deformable_index)->GetRootTransform()).basis;
	mochi::Error error;
	for (const Tie &tie : ties) {
		const mochi::Constraint *constraint = get_constraint(p_scene, tie.constraint);
		if (constraint == nullptr) {
			continue;
		}
		// The forces of all actors come one after the other.
		int first = 0;
		for (int i = 0; i < constraint->GetNumActors(); i++) {
			if (constraint->GetActor(i)->GetHandle().value == deformable_actor) {
				break;
			}
			first += constraint->GetDofIndicesForActor(i).size();
		}
		const mochi::Span<const mochi::real> force = constraint->GetForce(error);
		CHECK_SUPERDEX(error, "measure the force of an attachment");
		ERR_FAIL_COND(first + 3 > (int)force.size());
		step_state.force += basis.xform(Vector3(force[first], force[first + 1], force[first + 2])) / p_count;
	}
}

/* Physics server */

void SuperdexAttachment::send_commands(int p_ticks) {
	MutexLock lock(mutex);
	step_settings = settings;
}

void SuperdexAttachment::apply_results() {
	MutexLock lock(mutex);
	state = step_state;
}

/* Any thread */

void SuperdexAttachment::set_settings(const Settings &p_settings) {
	MutexLock lock(mutex);
	settings = p_settings;
}

SuperdexAttachment::State SuperdexAttachment::get_state() const {
	MutexLock lock(mutex);
	return state;
}
