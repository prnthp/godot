/**************************************************************************/
/*  superdex_simulation.cpp                                               */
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

#include "superdex_simulation.h"

#include "../misc/superdex_conversions.h"

#include "core/error/error_macros.h"

#include <string>

#define CHECK_SUPERDEX(m_error, m_body, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s for '%s': %s", m_what, m_body->name, m_error.GetDescription()))

// Slower than this, damping is left out, because a force that keeps changing prevents sleeping.
static constexpr real_t DAMPING_MIN_SPEED = 0.005;
static constexpr double TIME_TO_SLEEP = 0.5;

struct SuperdexSimulation::Body {
	RID rid;
	String name;
	PS3DE::BodyMode mode = PS3DE::BODY_MODE_STATIC;

	// Colliding actors, and where they are in the body. If dynamic, `root` moves them all: it's either
	// the only one, or an articulation whose links are welded together.
	LocalVector<mochi::Actor *> actors;
	LocalVector<Transform3D> local_transforms;
	mochi::Actor *root = nullptr;
	mochi::Actor *root_link = nullptr;
	Transform3D root_local_transform;
	bool welded = false;

	SuperdexMassProperties mass_properties;
	uint32_t locked_axes = 0;
	HashSet<RID> exceptions;
	uint32_t collision_layer = 0;
	uint32_t collision_mask = 0;

	uint32_t transform_id = 0;
	uint32_t velocity_id = 0;
	Transform3D transform;
	Transform3D previous_transform; // Where a kinematic body moves from.
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	bool moving = false;

	Vector3 force;
	Vector3 torque;
	Vector3 impulse;
	Vector3 torque_impulse;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	Vector3 applied_force;
	Vector3 applied_torque;

	bool can_sleep = true;
	bool sleeping = false;
	double time_at_rest = 0.0;

	bool is_dynamic() const { return mode >= PS3DE::BODY_MODE_RIGID; }
	Transform3D get_actor_transform(uint32_t p_index) const { return transform * local_transforms[p_index]; }
};

void SuperdexSimulation::_destroy_actors(Body *p_body) {
	if (p_body->root != nullptr) {
		// Takes its links with it.
		scene->DestroyActor(p_body->root);
	} else {
		for (mochi::Actor *actor : p_body->actors) {
			scene->DestroyActor(actor);
		}
	}
	p_body->actors.clear();
	p_body->local_transforms.clear();
	p_body->root = nullptr;
	p_body->root_link = nullptr;
}

static mochi::ColliderType get_collider_type(const Ref<SuperdexGeometry> &p_geometry) {
	switch (p_geometry->get_collider()) {
		case SuperdexGeometry::COLLIDER_BOX:
			return mochi::ColliderType::Box;
		case SuperdexGeometry::COLLIDER_SPHERE:
			return mochi::ColliderType::Sphere;
		case SuperdexGeometry::COLLIDER_PLANE:
			return mochi::ColliderType::Plane;
		default:
			return mochi::ColliderType::Sdf;
	}
}

void SuperdexSimulation::_create_static_actors(Body *p_body, const SuperdexBodyCommand &p_command) {
	for (const SuperdexBodyCommand::Shape &shape : p_command.shapes) {
		const mochi::ShapeHandle *handle = shape.geometry->get_handle();
		if (handle == nullptr) {
			continue;
		}
		mochi::RigidActorParams params;
		params.name = p_body->name.utf8().get_data();
		params.layer = _get_collision_layer(p_command.collision_layer, p_command.collision_mask);
		params.shape = *handle;
		params.colliderType = get_collider_type(shape.geometry);
		params.isStatic = true;
		params.worldFromLocal = to_superdex(p_body->transform * shape.transform);

		mochi::Error error;
		mochi::Actor *actor = scene->CreateRigidActor(params, error);
		CHECK_SUPERDEX(error, p_body, "create a static actor");
		p_body->actors.push_back(actor);
		p_body->local_transforms.push_back(shape.transform);
	}
}

void SuperdexSimulation::_create_rigid_actor(Body *p_body, const SuperdexBodyCommand &p_command) {
	const SuperdexBodyCommand::Shape &shape = p_command.shapes[0];
	SuperdexMassProperties local_mass = p_body->mass_properties;
	local_mass.transform(shape.transform.affine_inverse());

	mochi::RigidActorParams params;
	params.name = p_body->name.utf8().get_data();
	params.layer = _get_collision_layer(p_command.collision_layer, p_command.collision_mask);
	params.shape = *shape.geometry->get_handle();
	params.colliderType = get_collider_type(shape.geometry);
	params.worldFromLocal = to_superdex(p_body->transform * shape.transform);
	// Gravity is part of the body's force instead, because it can differ from the scene's.
	params.hasGravity = false;
	params.mass = (mochi::real)local_mass.mass;
	params.centerOfMass = to_superdex(local_mass.center_of_mass);
	params.momentOfInertia = inertia_to_superdex(local_mass.inertia);

	mochi::Error error;
	mochi::Actor *actor = scene->CreateRigidActor(params, error);
	CHECK_SUPERDEX(error, p_body, "create a rigid actor");
	p_body->actors.push_back(actor);
	p_body->local_transforms.push_back(shape.transform);
	p_body->root = actor;
	p_body->root_link = actor;
	p_body->root_local_transform = shape.transform;
	p_body->welded = false;
}

void SuperdexSimulation::_create_welded_actor(Body *p_body, const SuperdexBodyCommand &p_command) {
	// All the mass is in a root link without a shape. It's located at the center of mass, so that its
	// degrees of freedom are the same as those of a rigid actor.
	const Transform3D root_local_transform(Basis(), p_body->mass_properties.center_of_mass);

	mochi::ArticulatedActorParams params;
	params.name = p_body->name.utf8().get_data();
	mochi::ArticulatedJointParams root_joint;
	root_joint.type = mochi::ArticulatedJointType::Free;
	params.joints.push_back(root_joint);
	mochi::ArticulatedLinkParams root_link;
	root_link.hasGravity = false;
	root_link.mass = (mochi::real)p_body->mass_properties.mass;
	root_link.centerOfMass = mochi::Real3{ 0, 0, 0 };
	root_link.momentOfInertia = inertia_to_superdex(p_body->mass_properties.inertia);
	params.links.push_back(root_link);

	for (const SuperdexBodyCommand::Shape &shape : p_command.shapes) {
		const mochi::ShapeHandle *handle = shape.geometry->get_handle();
		if (handle == nullptr) {
			continue;
		}
		mochi::ArticulatedJointParams joint;
		joint.type = mochi::ArticulatedJointType::Hard;
		joint.parentLinkFromJoint = to_superdex(root_local_transform.affine_inverse() * shape.transform);
		params.joints.push_back(joint);
		mochi::ArticulatedLinkParams link;
		link.parentLink = 0;
		link.shape = *handle;
		link.layer = _get_collision_layer(p_command.collision_layer, p_command.collision_mask);
		link.colliderType = get_collider_type(shape.geometry);
		link.hasGravity = false;
		// A link with a shape can't be massless.
		link.mass = (mochi::real)(p_body->mass_properties.mass * 1e-6);
		params.links.push_back(link);
		p_body->local_transforms.push_back(shape.transform);
	}

	mochi::Error error;
	mochi::Actor *actor = scene->CreateArticulatedActor(params, error);
	if (!error.IsOK()) {
		p_body->local_transforms.clear();
	}
	CHECK_SUPERDEX(error, p_body, "create an actor with several shapes");

	const mochi::Span<const mochi::ActorHandle> links = actor->GetNestedLinkActors(error);
	p_body->root = actor;
	p_body->root_link = scene->GetActor(links[0]);
	p_body->root_local_transform = root_local_transform;
	p_body->welded = true;
	for (size_t i = 1; i < links.size(); i++) {
		p_body->actors.push_back(scene->GetActor(links[i]));
	}
	scene->EnableActorContactSymmetric(actor->GetHandle(), actor->GetHandle(), false, mochi::IncludeNestedActors::Yes, error);
	_apply_transform(p_body);
	CHECK_SUPERDEX(error, p_body, "set up an actor with several shapes");
}

void SuperdexSimulation::_create_actors(Body *p_body, const SuperdexBodyCommand &p_command) {
	p_body->mode = p_command.mode;
	p_body->mass_properties = p_command.mass_properties;
	p_body->applied_force = Vector3();
	p_body->applied_torque = Vector3();
	p_body->previous_transform = p_body->transform;
	p_body->moving = false;

	if (!p_body->is_dynamic()) {
		_create_static_actors(p_body, p_command);
	} else if (p_command.shapes.size() == 1 && p_command.shapes[0].geometry->get_handle() != nullptr) {
		_create_rigid_actor(p_body, p_command);
	} else {
		_create_welded_actor(p_body, p_command);
	}
}

void SuperdexSimulation::_apply_transform(Body *p_body) {
	mochi::Error error;
	if (p_body->root == nullptr) {
		for (uint32_t i = 0; i < p_body->actors.size(); i++) {
			p_body->actors[i]->SetRootTransform(to_superdex(p_body->get_actor_transform(i)), error);
			// Otherwise it would sweep there during the next step, hitting everything on its way.
			p_body->actors[i]->SetVelocity(mochi::Real3{ 0, 0, 0 }, mochi::Real3{ 0, 0, 0 }, error);
		}
	} else if (p_body->welded) {
		std::vector<mochi::TransformRT> links;
		links.push_back(to_superdex(p_body->transform * p_body->root_local_transform));
		for (uint32_t i = 0; i < p_body->actors.size(); i++) {
			links.push_back(to_superdex(p_body->get_actor_transform(i)));
		}
		p_body->root->SetArticulatedPoseFromLinks(mochi::Span<const mochi::TransformRT>(links.data(), links.size()), error);
	} else {
		p_body->root->SetRootTransform(to_superdex(p_body->transform * p_body->root_local_transform), error);
	}
	CHECK_SUPERDEX(error, p_body, "set the transform");
}

void SuperdexSimulation::_apply_velocity(Body *p_body) {
	if (p_body->root == nullptr) {
		return;
	}
	mochi::Error error;
	if (p_body->welded) {
		const mochi::real velocities[6] = {
			(mochi::real)p_body->linear_velocity.x, (mochi::real)p_body->linear_velocity.y, (mochi::real)p_body->linear_velocity.z,
			(mochi::real)p_body->angular_velocity.x, (mochi::real)p_body->angular_velocity.y, (mochi::real)p_body->angular_velocity.z
		};
		p_body->root->SetArticulatedJointVelocities(mochi::Span<const mochi::real>(velocities, 6), error);
	} else {
		p_body->root->SetVelocity(to_superdex(p_body->linear_velocity), to_superdex(p_body->angular_velocity), error);
	}
	CHECK_SUPERDEX(error, p_body, "set the velocity");
}

void SuperdexSimulation::_apply_axis_locks(Body *p_body) {
	if (p_body->root == nullptr) {
		return;
	}
	p_body->root->ClearBoundaryConditions();

	const Transform3D root_transform = p_body->transform * p_body->root_local_transform;
	const Vector3 center_of_mass = p_body->transform.xform(p_body->mass_properties.center_of_mass);
	mochi::real values[6];
	int axes[6];
	int count = 0;
	for (int i = 0; i < 3; i++) {
		if (p_body->locked_axes & (PS3DE::BODY_AXIS_LINEAR_X << i)) {
			axes[count] = i;
			values[count++] = (mochi::real)center_of_mass[i];
		}
	}
	constexpr uint32_t ALL_ANGULAR = PS3DE::BODY_AXIS_ANGULAR_X | PS3DE::BODY_AXIS_ANGULAR_Y | PS3DE::BODY_AXIS_ANGULAR_Z;
	const uint32_t locked_angular = p_body->locked_axes & ALL_ANGULAR;
	if (locked_angular == ALL_ANGULAR || p_body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
		const mochi::Real3 rotation = to_superdex(root_transform).GetRotation().ToRotationVector();
		for (int i = 0; i < 3; i++) {
			axes[count] = 3 + i;
			values[count++] = rotation[i];
		}
	} else if (locked_angular != 0) {
		WARN_PRINT_ONCE("Superdex physics can only lock rotation around all three axes at once. Locks on one or two rotation axes are ignored.");
	}

	if (count > 0) {
		mochi::Error error;
		p_body->root->AddBoundaryConditionDofsWorld(mochi::Span<const int>(axes, count), mochi::Span<const mochi::real>(values, count), error);
		CHECK_SUPERDEX(error, p_body, "lock axes");
	}
}

std::string SuperdexSimulation::_get_collision_layer(uint32_t p_layer, uint32_t p_mask) {
	const auto get_name = [](uint64_t p_key) {
		return "godot_" + std::to_string(p_key);
	};
	const uint64_t key = ((uint64_t)p_layer << 32) | p_mask;
	const std::string name = get_name(key);

	if (!collision_layers.has(key)) {
		collision_layers.insert(key);
		for (uint64_t other : collision_layers) {
			const bool collides = (p_mask & (uint32_t)(other >> 32)) != 0 || (p_layer & (uint32_t)other) != 0;
			if (!collides) {
				mochi::Error error;
				scene->EnableLayerContactSymmetric(name, get_name(other), false, error);
				ERR_CONTINUE_MSG(!error.IsOK(), vformat("Superdex failed to set up collision layers: %s", error.GetDescription()));
			}
		}
	}
	return name;
}

void SuperdexSimulation::_apply_settings(Body *p_body, const SuperdexBodyCommand &p_command) {
	mochi::Error error;
	const std::string layer = _get_collision_layer(p_command.collision_layer, p_command.collision_mask);
	for (mochi::Actor *actor : p_body->actors) {
		mochi::ContactParams contact = actor->GetContactParams(error);
		contact.coulombFrictionCoefficient = (mochi::real)p_command.friction;
		actor->SetContactParams(contact, error);
		actor->SetContactLayer(layer);
	}
	p_body->locked_axes = p_command.locked_axes;
	_apply_axis_locks(p_body);
	CHECK_SUPERDEX(error, p_body, "apply settings");
}

void SuperdexSimulation::_enable_contact(Body *p_a, Body *p_b, bool p_enable) {
	mochi::Error error;
	for (mochi::Actor *a : p_a->actors) {
		for (mochi::Actor *b : p_b->actors) {
			scene->EnableActorContactSymmetric(a->GetHandle(), b->GetHandle(), p_enable, mochi::IncludeNestedActors::No, error);
		}
	}
	CHECK_SUPERDEX(error, p_a, "set a collision exception");
}

void SuperdexSimulation::_apply_command(const SuperdexBodyCommand &p_command) {
	Body *&body = bodies[p_command.body];
	uint32_t flags = p_command.flags;
	if (body == nullptr) {
		body = memnew(Body);
		body->rid = p_command.body;
		flags |= SuperdexBodyCommand::CREATE | SuperdexBodyCommand::TRANSFORM | SuperdexBodyCommand::VELOCITY;
	}
	body->name = p_command.name;

	if (flags & SuperdexBodyCommand::TRANSFORM) {
		body->previous_transform = body->transform;
		body->transform = p_command.transform;
		body->transform_id = p_command.transform_id;
	}
	if (flags & SuperdexBodyCommand::VELOCITY) {
		body->linear_velocity = p_command.linear_velocity;
		body->angular_velocity = p_command.angular_velocity;
		body->velocity_id = p_command.velocity_id;
	}

	if (flags & SuperdexBodyCommand::CREATE) {
		_destroy_actors(body);
		_create_actors(body, p_command);
		flags |= SuperdexBodyCommand::VELOCITY | SuperdexBodyCommand::SETTINGS;
	} else if (flags & SuperdexBodyCommand::TRANSFORM) {
		if (body->mode == PS3DE::BODY_MODE_KINEMATIC) {
			body->moving = true;
		} else {
			_apply_transform(body);
			_apply_axis_locks(body);
		}
	}
	if (flags & SuperdexBodyCommand::VELOCITY) {
		_apply_velocity(body);
	}
	if (flags & SuperdexBodyCommand::SETTINGS) {
		_apply_settings(body, p_command);
	}

	body->force = p_command.force;
	body->torque = p_command.torque;
	body->impulse += p_command.impulse;
	body->torque_impulse += p_command.torque_impulse;
	body->linear_damp = p_command.linear_damp;
	body->angular_damp = p_command.angular_damp;
	body->can_sleep = p_command.can_sleep;
	body->time_at_rest = 0.0;
	body->sleeping = false;
}

void SuperdexSimulation::_apply_exceptions(const LocalVector<SuperdexBodyCommand> &p_commands) {
	// After all bodies were created, because an exception can come before the other body.
	for (const SuperdexBodyCommand &command : p_commands) {
		if (!(command.flags & (SuperdexBodyCommand::CREATE | SuperdexBodyCommand::SETTINGS))) {
			continue;
		}
		Body *body = bodies[command.body];

		HashSet<RID> new_exceptions;
		for (const RID &rid : command.exceptions) {
			new_exceptions.insert(rid);
		}
		for (const RID &rid : body->exceptions) {
			Body **other = bodies.getptr(rid);
			if (other != nullptr && !new_exceptions.has(rid) && !(*other)->exceptions.has(body->rid)) {
				_enable_contact(body, *other, true);
			}
		}
		body->exceptions = new_exceptions;

		for (const KeyValue<RID, Body *> &E : bodies) {
			if (E.value != body && (body->exceptions.has(E.key) || E.value->exceptions.has(body->rid))) {
				_enable_contact(body, E.value, false);
			}
		}
	}
}

void SuperdexSimulation::_pre_substep(Body *p_body, double p_step, int p_index, int p_count) {
	mochi::Error error;

	if (p_body->root == nullptr) {
		const bool has_surface_velocity = p_body->linear_velocity != Vector3() || p_body->angular_velocity != Vector3();
		if (p_body->moving) {
			const Transform3D target = p_body->previous_transform.interpolate_with(p_body->transform, (real_t)(p_index + 1) / p_count);
			for (uint32_t i = 0; i < p_body->actors.size(); i++) {
				p_body->actors[i]->SetRootTransform(to_superdex(target * p_body->local_transforms[i]), error);
			}
		} else if (has_surface_velocity) {
			// Moves everything that touches it like a conveyor belt, but ends where it started.
			for (uint32_t i = 0; i < p_body->actors.size(); i++) {
				// The velocity is that of the center of the shape.
				const Vector3 center = to_godot(p_body->actors[i]->GetAabbLocal(error).GetCenter());
				const Vector3 offset = p_body->get_actor_transform(i).xform(center) - p_body->transform.origin;
				p_body->actors[i]->SetVelocity(to_superdex(p_body->linear_velocity + p_body->angular_velocity.cross(offset)), to_superdex(p_body->angular_velocity), error);
			}
		}
		CHECK_SUPERDEX(error, p_body, "move a static actor");
		return;
	}

	Vector3 force = p_body->force;
	Vector3 torque = p_body->torque;
	if (p_index == 0) {
		force += p_body->impulse / p_step;
		torque += p_body->torque_impulse / p_step;
		p_body->impulse = Vector3();
		p_body->torque_impulse = Vector3();
	}
	if (p_body->linear_damp > 0.0) {
		const Vector3 velocity = to_godot(p_body->root_link->GetLinearVelocity(error));
		if (velocity.length_squared() > DAMPING_MIN_SPEED * DAMPING_MIN_SPEED) {
			force -= velocity * (p_body->mass_properties.mass * MIN(p_body->linear_damp, 1.0 / p_step));
		}
	}
	if (p_body->angular_damp > 0.0) {
		const Vector3 velocity = to_godot(p_body->root_link->GetAngularVelocity(error));
		if (velocity.length_squared() > DAMPING_MIN_SPEED * DAMPING_MIN_SPEED) {
			const Basis rotation = (to_godot(p_body->root_link->GetRootTransform()) * p_body->root_local_transform.affine_inverse()).basis;
			const Basis inertia = rotation * p_body->mass_properties.inertia * rotation.transposed();
			torque -= inertia.xform(velocity) * MIN(p_body->angular_damp, 1.0 / p_step);
		}
	}

	if (force != p_body->applied_force || torque != p_body->applied_torque) {
		static constexpr int AXES[6] = { 0, 1, 2, 3, 4, 5 };
		const mochi::real values[6] = {
			(mochi::real)force.x, (mochi::real)force.y, (mochi::real)force.z,
			(mochi::real)torque.x, (mochi::real)torque.y, (mochi::real)torque.z
		};
		p_body->root->SetExternalForcesOnDofs(mochi::Span<const int>(AXES, 6), mochi::Span<const mochi::real>(values, 6), error);
		p_body->applied_force = force;
		p_body->applied_torque = torque;
	}
	CHECK_SUPERDEX(error, p_body, "apply forces");
}

void SuperdexSimulation::_read_state(Body *p_body, double p_duration, LocalVector<SuperdexBodyState> &r_states) {
	SuperdexBodyState state;
	state.body = p_body->rid;
	state.transform_id = p_body->transform_id;
	state.velocity_id = p_body->velocity_id;

	if (p_body->mode == PS3DE::BODY_MODE_KINEMATIC) {
		if (!p_body->moving) {
			return;
		}
		p_body->moving = false;
		state.transform = p_body->transform;
		state.linear_velocity = (p_body->transform.origin - p_body->previous_transform.origin) / p_duration;
		Vector3 axis;
		real_t angle;
		(p_body->transform.basis * p_body->previous_transform.basis.transposed()).orthonormalized().get_axis_angle(axis, angle);
		state.angular_velocity = axis * (angle / p_duration);
		r_states.push_back(state);
		return;
	}
	if (p_body->root == nullptr) {
		return;
	}

	mochi::Error error;
	const Transform3D transform = to_godot(p_body->root_link->GetRootTransform()) * p_body->root_local_transform.affine_inverse();
	const Vector3 linear_velocity = to_godot(p_body->root_link->GetLinearVelocity(error));
	const Vector3 angular_velocity = to_godot(p_body->root_link->GetAngularVelocity(error));
	CHECK_SUPERDEX(error, p_body, "read the velocity");

	// Superdex doesn't tell which actors are asleep, but those don't change at all.
	const bool changed = transform != p_body->transform || linear_velocity != p_body->linear_velocity || angular_velocity != p_body->angular_velocity;
	p_body->time_at_rest = changed ? 0.0 : p_body->time_at_rest + p_duration;
	const bool was_sleeping = p_body->sleeping;
	p_body->sleeping = p_body->can_sleep && p_body->time_at_rest >= TIME_TO_SLEEP;
	p_body->transform = transform;
	p_body->linear_velocity = linear_velocity;
	p_body->angular_velocity = angular_velocity;
	if (was_sleeping && p_body->sleeping) {
		return;
	}

	state.transform = transform;
	state.sleeping = p_body->sleeping;
	if (!state.sleeping) {
		state.linear_velocity = linear_velocity;
		state.angular_velocity = angular_velocity;
	}
	r_states.push_back(state);
}

void SuperdexSimulation::run(mochi::Scene *p_scene, const SuperdexStep &p_step, LocalVector<SuperdexBodyState> &r_states) {
	scene = p_scene;

	for (const RID &rid : p_step.removed_bodies) {
		Body **body = bodies.getptr(rid);
		if (body != nullptr) {
			_destroy_actors(*body);
			memdelete(*body);
			bodies.erase(rid);
		}
	}
	for (const SuperdexBodyCommand &command : p_step.bodies) {
		_apply_command(command);
	}
	_apply_exceptions(p_step.bodies);
	for (const Ref<SuperdexSpaceObject> &object : p_step.removed_objects) {
		// It may have been removed before a step could create it.
		if (object->created) {
			object->created = false;
			object->destroy(scene);
		}
	}
	for (const Ref<SuperdexSpaceObject> &object : p_step.objects) {
		if (!object->created) {
			object->created = true;
			object->create(scene);
		}
	}
	for (const std::function<void(mochi::Scene *)> &callback : p_step.callbacks) {
		callback(scene);
	}

	const double substep = p_step.tick_duration / p_step.substeps;
	const int count = p_step.ticks * p_step.substeps;
	for (int i = 0; i < count; i++) {
		for (const KeyValue<RID, Body *> &E : bodies) {
			_pre_substep(E.value, substep, i, count);
		}
		for (const Ref<SuperdexSpaceObject> &object : p_step.objects) {
			object->pre_substep(scene, substep, i, count);
		}
		scene->Step(substep);
	}

	for (const Ref<SuperdexSpaceObject> &object : p_step.objects) {
		object->post_step(scene, p_step.tick_duration * p_step.ticks);
	}

	r_states.clear();
	for (const KeyValue<RID, Body *> &E : bodies) {
		_read_state(E.value, p_step.tick_duration * p_step.ticks, r_states);
	}
}

mochi::Actor *SuperdexSimulation::get_actor(RID p_body) const {
	Body *const *body = bodies.getptr(p_body);
	if (body == nullptr) {
		return nullptr;
	}
	if ((*body)->root_link != nullptr) {
		return (*body)->root_link;
	}
	return (*body)->actors.is_empty() ? nullptr : (*body)->actors[0];
}

SuperdexSimulation::~SuperdexSimulation() {
	for (const KeyValue<RID, Body *> &E : bodies) {
		memdelete(E.value);
	}
}
