/**************************************************************************/
/*  superdex_simulation_joints.cpp                                        */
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

#include "../shapes/superdex_mesh_builder.h"
#include "superdex_simulation_objects.h"

#include <string_view>

#define CHECK_JOINT(m_error, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s of a joint: %s", m_what, m_error.GetDescription()))

// Superdex's default is good for a few hundred kilograms.
static constexpr double STIFFNESS = 1e6;
static constexpr double STIFFNESS_PER_MASS = 1e4;
// How much stiffer motors are than what they move, within one step. The solver can't enforce the maximum
// torque if they are much stiffer.
static constexpr double MOTOR_STIFFNESS = 10.0;
static constexpr double UNLIMITED_ANGLE = Math::TAU;

static mochi::Real3 rotation_vector_to_superdex(const Basis &p_basis) {
	return to_superdex(Transform3D(p_basis, Vector3())).GetRotation().ToRotationVector();
}

static Vector3 get_rotation_vector(const Basis &p_basis) {
	Vector3 axis;
	real_t angle;
	p_basis.orthonormalized().get_axis_angle(axis, angle);
	return axis * angle;
}

// How hard it is to accelerate a body around an axis.
static double get_inverse_inertia(const Basis &p_inverse_inertia, const Vector3 &p_axis) {
	return p_axis.dot(p_inverse_inertia.xform(p_axis));
}

static Basis get_global_inverse_inertia(const Transform3D &p_transform, const SuperdexMassProperties &p_properties) {
	return p_transform.basis * p_properties.inertia.inverse() * p_transform.basis.transposed();
}

/* Helper actors */

mochi::Actor *SuperdexSimulation::_create_helper_actor(const Transform3D &p_transform, real_t p_mass) {
	constexpr real_t SIZE = 0.01;
	if (anchor_geometry.is_null()) {
		anchor_geometry = SuperdexGeometry::create_mesh(SuperdexMeshBuilder::build_box(Vector3(SIZE, SIZE, SIZE)), SuperdexGeometry::COLLIDER_BOX);
	}
	const mochi::ShapeHandle *handle = anchor_geometry->get_handle();
	ERR_FAIL_NULL_V(handle, nullptr);

	mochi::RigidActorParams params;
	params.name = "godot_joint";
	params.layer = _get_collision_layer(0, 0);
	params.shape = *handle;
	params.colliderType = mochi::ColliderType::None;
	params.worldFromLocal = to_superdex(p_transform);
	params.hasGravity = false;
	params.mass = (mochi::real)p_mass;
	params.centerOfMass = mochi::Real3{ 0, 0, 0 };
	params.momentOfInertia = inertia_to_superdex(Basis::from_scale(Vector3(1, 1, 1) * p_mass * 0.01));

	mochi::Error error;
	mochi::Actor *actor = scene->CreateRigidActor(params, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), nullptr, vformat("Superdex failed to create an actor for a joint: %s", error.GetDescription()));
	_enable_drawing(actor, false);
	return actor;
}

void SuperdexSimulation::_pin_actor(mochi::Actor *p_actor, const Transform3D &p_transform) {
	static constexpr int AXES[6] = { 0, 1, 2, 3, 4, 5 };
	const mochi::Real3 rotation = rotation_vector_to_superdex(p_transform.basis);
	const mochi::real values[6] = {
		(mochi::real)p_transform.origin.x, (mochi::real)p_transform.origin.y, (mochi::real)p_transform.origin.z,
		rotation[0], rotation[1], rotation[2]
	};
	mochi::Error error;
	p_actor->ClearBoundaryConditions();
	p_actor->AddBoundaryConditionDofsWorld(mochi::Span<const int>(AXES, 6), mochi::Span<const mochi::real>(values, 6), error);
	CHECK_JOINT(error, "pin an actor");
}

void SuperdexSimulation::_ignore_contacts_with_helpers() {
	// Actors that aren't bodies have layers of their own, which touch all others by default.
	std::vector<std::string> layers;
	scene->EnumerateContactLayerNames([&layers](std::string_view p_name) {
		layers.emplace_back(p_name.data(), p_name.size());
	});
	mochi::Error error;
	const std::string helper_layer = _get_collision_layer(0, 0);
	for (const std::string &layer : layers) {
		scene->EnableLayerContactSymmetric(helper_layer, layer, false, error);
	}
	CHECK_JOINT(error, "disable the collisions");
}

/* Setup */

void SuperdexSimulation::_destroy_joint_actors(Joint *p_joint) {
	for (mochi::Constraint *constraint : p_joint->constraints) {
		scene->DestroyConstraint(constraint);
	}
	p_joint->constraints.clear();
	p_joint->motor = nullptr;
	p_joint->motor_axis = -1;
	for (mochi::Actor *slider : p_joint->sliders) {
		scene->DestroyActor(slider);
	}
	p_joint->sliders.clear();
	for (Joint::Side &side : p_joint->sides) {
		if (side.anchor != nullptr) {
			scene->DestroyActor(side.anchor);
		}
		side = Joint::Side();
	}
	for (double &force : p_joint->steady_forces) {
		force = 0.0;
	}
	p_joint->needs_build = true;
}

void SuperdexSimulation::_destroy_joints_of(Body *p_body) {
	for (const KeyValue<RID, Joint *> &E : joints) {
		if (E.value->sides[0].body == p_body || E.value->sides[1].body == p_body) {
			_destroy_joint_actors(E.value);
		}
	}
}

void SuperdexSimulation::_apply_joint_command(const SuperdexJointCommand &p_command) {
	Joint *&joint = joints[p_command.joint];
	if (joint == nullptr) {
		joint = memnew(Joint);
	}

	const SuperdexJointCommand &old = joint->command;
	bool same = !joint->needs_build && old.body_a == p_command.body_a && old.body_b == p_command.body_b &&
			old.local_a == p_command.local_a && old.local_b == p_command.local_b && old.cone_angle == p_command.cone_angle;
	for (int i = 0; i < 3 && same; i++) {
		same = old.linear[i].has_same_limits(p_command.linear[i]) && old.angular[i].has_same_limits(p_command.angular[i]) &&
				old.angular[i].motor == p_command.angular[i].motor && old.angular[i].spring == p_command.angular[i].spring;
	}
	// Motors and springs can change all the time, but the rest has to be built again.
	if (!same) {
		_destroy_joint_actors(joint);
	}
	joint->command = p_command;
}

Transform3D SuperdexSimulation::_get_joint_frame(const Joint *p_joint, int p_side) const {
	const Joint::Side &side = p_joint->sides[p_side];
	const Transform3D &local = p_side == 0 ? p_joint->command.local_a : p_joint->command.local_b;
	return side.body != nullptr ? side.body->transform * local : local;
}

bool SuperdexSimulation::_setup_joint_sides(Joint *p_joint) {
	const RID rids[2] = { p_joint->command.body_a, p_joint->command.body_b };
	bool any_dynamic = false;
	for (int i = 0; i < 2; i++) {
		if (rids[i].is_null()) {
			continue;
		}
		Body *const *body = bodies.getptr(rids[i]);
		if (body == nullptr) {
			return false;
		}
		p_joint->sides[i].body = *body;
		any_dynamic = any_dynamic || (*body)->root_link != nullptr;
	}

	p_joint->needs_build = false;
	if (!any_dynamic) {
		return false;
	}
	for (int i = 0; i < 2; i++) {
		Joint::Side &side = p_joint->sides[i];
		if (side.body != nullptr && side.body->root_link != nullptr) {
			side.actor = side.body->root_link;
		} else {
			side.anchor_transform = _get_joint_frame(p_joint, i);
			side.anchor = _create_helper_actor(side.anchor_transform, 1.0);
			ERR_FAIL_NULL_V(side.anchor, false);
			_pin_actor(side.anchor, side.anchor_transform);
			side.actor = side.anchor;
		}
	}
	return true;
}

void SuperdexSimulation::_build_joint(Joint *p_joint) {
	if (!_setup_joint_sides(p_joint)) {
		return;
	}

	// Superdex takes the current pose as the origin of the joint, so B has to be there for a moment.
	Joint::Side &side_b = p_joint->sides[1];
	const Transform3D frame_a = _get_joint_frame(p_joint, 0);
	const Transform3D frame_b = _get_joint_frame(p_joint, 1);
	mochi::Error error;
	if (side_b.anchor != nullptr) {
		side_b.anchor->SetRootTransform(to_superdex(frame_a), error);
	} else {
		const Transform3D transform = side_b.body->transform;
		side_b.body->transform = frame_a * p_joint->command.local_b.affine_inverse();
		_apply_transform(side_b.body);
		side_b.body->transform = transform;
	}
	CHECK_JOINT(error, "place an actor");

	_create_joint_constraints(p_joint, frame_a, frame_a.xform_inv(frame_b.origin));

	if (side_b.anchor != nullptr) {
		side_b.anchor->SetRootTransform(to_superdex(frame_b), error);
		CHECK_JOINT(error, "place an actor");
	} else {
		_apply_transform(side_b.body);
		_apply_velocity(side_b.body);
	}
}

void SuperdexSimulation::_create_joint_constraints(Joint *p_joint, const Transform3D &p_frame, const Vector3 &p_offset) {
	const SuperdexJointCommand &command = p_joint->command;
	const Joint::Side &side_a = p_joint->sides[0];
	const Joint::Side &side_b = p_joint->sides[1];

	double min_mass = Math::INF;
	double max_mass = 0.0;
	double max_inertia = 0.0;
	for (int i = 0; i < 2; i++) {
		const Joint::Side &side = p_joint->sides[i];
		if (side.anchor != nullptr) {
			continue;
		}
		const SuperdexMassProperties &properties = side.body->mass_properties;
		const Vector3 arm = (i == 0 ? command.local_a : command.local_b).origin - properties.center_of_mass;
		min_mass = MIN(min_mass, (double)properties.mass);
		max_mass = MAX(max_mass, (double)properties.mass);
		max_inertia = MAX(max_inertia, (double)(properties.inertia[0][0] + properties.inertia[1][1] + properties.inertia[2][2] + properties.mass * arm.length_squared()));
	}
	const mochi::real linear_stiffness = (mochi::real)MAX(STIFFNESS, STIFFNESS_PER_MASS * max_mass);
	const mochi::real angular_stiffness = (mochi::real)MAX(STIFFNESS, STIFFNESS_PER_MASS * max_inertia);
	p_joint->motor_inertia = max_inertia;

	const auto limit_rotation = [&](mochi::Actor *p_a, mochi::Actor *p_b, const Basis &p_basis, const Vector3 &p_lower, const Vector3 &p_upper) {
		mochi::JointRotationRangeConstraintParams params;
		params.stiffness = angular_stiffness;
		params.refFrameRotVec = rotation_vector_to_superdex(p_basis);
		params.actorA = p_a->GetHandle();
		params.actorB = p_b->GetHandle();
		params.angleRangeX = mochi::Real2{ (mochi::real)p_lower.x, (mochi::real)p_upper.x };
		params.angleRangeY = mochi::Real2{ (mochi::real)p_lower.y, (mochi::real)p_upper.y };
		params.angleRangeZ = mochi::Real2{ (mochi::real)p_lower.z, (mochi::real)p_upper.z };
		mochi::Error error;
		mochi::Constraint *constraint = scene->CreateJointRotationRangeConstraint(params, error);
		CHECK_JOINT(error, "limit the rotation");
		p_joint->constraints.push_back(constraint);
	};
	const auto slide = [&](mochi::Actor *p_a, mochi::Actor *p_b, int p_axis) {
		mochi::RigidPrismaticJointConstraintParams params;
		params.stiffness = linear_stiffness;
		params.freeAxis = to_superdex(p_frame.basis.get_column(p_axis));
		params.actorA = p_a->GetHandle();
		params.actorB = p_b->GetHandle();
		if (command.linear[p_axis].limited) {
			params.min = (mochi::real)command.linear[p_axis].lower;
			params.max = (mochi::real)command.linear[p_axis].upper;
		}
		mochi::Error error;
		mochi::Constraint *constraint = scene->CreateRigidPrismaticJointConstraint(params, error);
		CHECK_JOINT(error, "limit the movement");
		p_joint->constraints.push_back(constraint);
	};

	// Rotation.
	const Vector3 unlimited = Vector3(1, 1, 1) * UNLIMITED_ANGLE;
	Vector3 lower = -unlimited;
	Vector3 upper = unlimited;
	bool limited = false;
	int locked_angles = 0;
	for (int i = 0; i < 3; i++) {
		const SuperdexJointCommand::Axis &axis = command.angular[i];
		// A full turn in either direction can't be told apart from none.
		if (axis.limited && (axis.lower > -Math::PI + CMP_EPSILON || axis.upper < Math::PI - CMP_EPSILON)) {
			lower[i] = MAX(axis.lower, (real_t)-Math::PI);
			upper[i] = MIN(axis.upper, (real_t)Math::PI);
			limited = true;
			locked_angles += axis.is_locked() ? 1 : 0;
		}
	}
	if (command.cone_angle >= 0.0 && command.cone_angle < Math::PI) {
		// Two squares make an octagon, which is close enough to a circle.
		const Vector3 cone = Vector3(0, 1, 1) * command.cone_angle + Vector3(1, 0, 0) * UNLIMITED_ANGLE;
		limit_rotation(side_a.actor, side_b.actor, p_frame.basis * Basis(Vector3(1, 0, 0), Math::PI * 0.25), -cone, cone);
		lower.y = lower.z = -command.cone_angle;
		upper.y = upper.z = command.cone_angle;
		limited = true;
	}
	if (limited) {
		limit_rotation(side_a.actor, side_b.actor, p_frame.basis, lower, upper);
	}

	// Position.
	LocalVector<int> free_axes;
	bool any_limit = false;
	for (int i = 0; i < 3; i++) {
		if (!command.linear[i].is_locked()) {
			free_axes.push_back(i);
		}
		any_limit = any_limit || command.linear[i].limited;
	}
	const auto attach = [&](mochi::Actor *p_actor, const Vector3 &p_local_position) {
		mochi::RigidSphericalJointConstraintParams params;
		params.stiffness = linear_stiffness;
		params.actorA = p_actor->GetHandle();
		params.actorB = side_b.actor->GetHandle();
		params.localPosA = to_superdex(p_local_position);
		params.localPosB = side_b.anchor != nullptr ? mochi::Real3{ 0, 0, 0 } : to_superdex(side_b.body->root_local_transform.xform_inv(command.local_b.origin));
		mochi::Error error;
		mochi::Constraint *constraint = scene->CreateRigidSphericalJointConstraint(params, error);
		CHECK_JOINT(error, "attach an actor");
		p_joint->constraints.push_back(constraint);
	};
	// Locked axes don't have to be locked at zero.
	Vector3 locked_offset;
	for (int i = 0; i < 3; i++) {
		if (command.linear[i].is_locked()) {
			locked_offset[i] = command.linear[i].lower;
		}
	}
	if (free_axes.is_empty()) {
		const Vector3 position = p_frame.xform(locked_offset);
		attach(side_a.actor, side_a.anchor != nullptr ? locked_offset : (side_a.body->transform * side_a.body->root_local_transform).xform_inv(position));
	} else if (any_limit && free_axes.size() == 1 && locked_angles == 3 && locked_offset == Vector3()) {
		slide(side_a.actor, side_b.actor, free_axes[0]);
	} else if (any_limit) {
		// Superdex can only free a single axis at once.
		mochi::Actor *previous = side_a.actor;
		for (int axis : free_axes) {
			mochi::Actor *slider = _create_helper_actor(p_frame, min_mass * 0.01);
			ERR_FAIL_NULL(slider);
			p_joint->sliders.push_back(slider);
			slide(previous, slider, axis);
			limit_rotation(previous, slider, p_frame.basis, Vector3(), Vector3());
			previous = slider;
		}
		attach(previous, locked_offset);

		Vector3 offset;
		mochi::Error error;
		for (uint32_t i = 0; i < free_axes.size(); i++) {
			offset[free_axes[i]] = p_offset[free_axes[i]];
			p_joint->sliders[i]->SetRootTransform(to_superdex(p_frame.translated_local(offset)), error);
			if (side_b.anchor == nullptr) {
				p_joint->sliders[i]->SetVelocity(to_superdex(side_b.body->linear_velocity), mochi::Real3{ 0, 0, 0 }, error);
			}
		}
		CHECK_JOINT(error, "place an actor");
	}

	// Motor.
	for (int i = 0; i < 3; i++) {
		if (command.angular[i].motor && !command.angular[i].spring && command.angular[(i + 1) % 3].is_locked() && command.angular[(i + 2) % 3].is_locked()) {
			mochi::JointRotationTrackingConstraintParams params;
			params.stiffness = 0;
			params.refFrameRotVec = rotation_vector_to_superdex(p_frame.basis);
			params.actorA = side_a.actor->GetHandle();
			params.actorB = side_b.actor->GetHandle();
			mochi::Error error;
			p_joint->motor = scene->CreateJointRotationTrackingConstraint(params, error);
			CHECK_JOINT(error, "create the motor");
			p_joint->constraints.push_back(p_joint->motor);
			p_joint->motor_axis = i;
			const Basis actor_basis = to_godot(side_a.actor->GetRootTransform()).basis;
			p_joint->motor_local_axis = actor_basis.xform_inv(p_frame.basis.get_column(i)).normalized();
		}
	}
}

/* Simulation */

void SuperdexSimulation::_drive_joint(Joint *p_joint, double p_step) {
	const SuperdexJointCommand &command = p_joint->command;
	mochi::Error error;

	if (p_joint->motor != nullptr) {
		// Always one step ahead, plus what the motor lags behind because of other forces.
		const SuperdexJointCommand::Axis &axis = command.angular[p_joint->motor_axis];
		const double stiffness = axis.max_force > 0.0 ? MOTOR_STIFFNESS * p_joint->motor_inertia / (p_step * p_step) : 0.0;
		const Basis basis_a = to_godot(p_joint->sides[0].actor->GetRootTransform()).basis;
		const Basis basis_b = to_godot(p_joint->sides[1].actor->GetRootTransform()).basis;
		const Vector3 global_axis = basis_a.xform(p_joint->motor_local_axis);
		double velocity = 0.0;
		for (int i = 0; i < 2; i++) {
			if (p_joint->sides[i].anchor == nullptr) {
				velocity += to_godot(p_joint->sides[i].actor->GetAngularVelocity(error)).dot(global_axis) * (i == 0 ? -1.0 : 1.0);
			}
		}
		const double max_lead = stiffness > 0.0 ? axis.max_force / stiffness : 0.0;
		double &lead = p_joint->steady_forces[3 + p_joint->motor_axis];
		lead = CLAMP(lead + 0.5 * (axis.motor_velocity - velocity) * p_step, -max_lead, max_lead);
		const Basis target = Basis(p_joint->motor_local_axis, axis.motor_velocity * p_step + lead) * basis_a.transposed() * basis_b;
		p_joint->motor->SetStiffness((mochi::real)stiffness, error);
		p_joint->motor->SetSaturation(stiffness > 0.0 && axis.max_force < 1e9 ? (mochi::real)max_lead : (mochi::real)-1.0, error);
		p_joint->motor->SetTargetRotation(to_superdex(Transform3D(target, Vector3())).GetRotation(), error);
		p_joint->motor->UpdateOldTarget(error);
		CHECK_JOINT(error, "drive the motor");
	}

	bool driven = false;
	for (int i = 0; i < 3; i++) {
		driven = driven || command.linear[i].is_driven() || (command.angular[i].is_driven() && i != p_joint->motor_axis);
	}
	if (!driven) {
		return;
	}

	// The rest are forces outside of the solver.
	struct {
		Body *body = nullptr;
		Transform3D frame;
		Basis inverse_inertia;
		Vector3 arm;
		Vector3 linear_velocity;
		Vector3 angular_velocity;
	} sides[2];
	for (int i = 0; i < 2; i++) {
		const Joint::Side &side = p_joint->sides[i];
		if (side.anchor != nullptr) {
			sides[i].frame = side.anchor_transform;
			continue;
		}
		// The body itself is only updated after the last substep.
		const Transform3D transform = to_godot(side.actor->GetRootTransform()) * side.body->root_local_transform.affine_inverse();
		sides[i].body = side.body;
		sides[i].frame = transform * (i == 0 ? command.local_a : command.local_b);
		sides[i].inverse_inertia = get_global_inverse_inertia(transform, side.body->mass_properties);
		sides[i].arm = -transform.xform(side.body->mass_properties.center_of_mass);
		sides[i].linear_velocity = to_godot(side.actor->GetLinearVelocity(error));
		sides[i].angular_velocity = to_godot(side.actor->GetAngularVelocity(error));
	}
	CHECK_JOINT(error, "read the state");
	const Transform3D &frame_a = sides[0].frame;
	const Transform3D &frame_b = sides[1].frame;
	for (auto &side : sides) {
		side.arm += frame_b.origin;
	}
	const Vector3 offset = frame_a.xform_inv(frame_b.origin);
	const Vector3 angle_error = get_rotation_vector(command.target_rotation * (frame_a.basis.transposed() * frame_b.basis).transposed());

	for (int i = 0; i < 6; i++) {
		const bool is_linear = i < 3;
		const SuperdexJointCommand::Axis &axis = is_linear ? command.linear[i] : command.angular[i - 3];
		if (!axis.is_driven() || axis.is_locked() || (!is_linear && i - 3 == p_joint->motor_axis)) {
			continue;
		}
		const Vector3 direction = frame_a.basis.get_column(i % 3);
		double velocity = 0.0;
		double inverse_mass = 0.0;
		for (int j = 0; j < 2; j++) {
			const auto &side = sides[j];
			if (side.body == nullptr) {
				continue;
			}
			const Vector3 side_velocity = is_linear ? side.linear_velocity + side.angular_velocity.cross(side.arm) : side.angular_velocity;
			velocity += side_velocity.dot(direction) * (j == 0 ? -1.0 : 1.0);
			if (is_linear) {
				inverse_mass += 1.0 / side.body->mass_properties.mass + get_inverse_inertia(side.inverse_inertia, side.arm.cross(direction));
			} else {
				inverse_mass += get_inverse_inertia(side.inverse_inertia, direction);
			}
		}
		const double mass = 1.0 / inverse_mass;

		double force = 0.0;
		if (axis.spring) {
			// Anything stiffer would overshoot.
			const double stiffness = MIN((double)axis.stiffness, mass / (p_step * p_step));
			const double damping = MIN((double)axis.damping, 0.5 * mass / p_step);
			const double position_error = is_linear ? command.target_position[i] - offset[i] : angle_error[i - 3];
			force = stiffness * position_error + damping * ((axis.motor ? axis.motor_velocity : 0.0) - velocity);
		} else {
			// Finds out over time how much is needed to hold the velocity against other forces.
			const double needed = (axis.motor_velocity - velocity) * mass / p_step;
			force = needed + p_joint->steady_forces[i];
			p_joint->steady_forces[i] = CLAMP(p_joint->steady_forces[i] + 0.25 * needed, -(double)axis.max_force, (double)axis.max_force);
		}
		force = CLAMP(force, -(double)axis.max_force, (double)axis.max_force);

		for (int j = 0; j < 2; j++) {
			const auto &side = sides[j];
			if (side.body == nullptr) {
				continue;
			}
			const Vector3 side_force = direction * force * (j == 0 ? -1.0 : 1.0);
			if (is_linear) {
				side.body->joint_force += side_force;
				side.body->joint_torque += side.arm.cross(side_force);
			} else {
				side.body->joint_torque += side_force;
			}
		}
	}
}

void SuperdexSimulation::_pre_substep_joint(Joint *p_joint, double p_step, int p_index, int p_count) {
	if (p_joint->constraints.is_empty() && p_joint->sides[0].actor == nullptr) {
		return;
	}
	for (int i = 0; i < 2; i++) {
		Joint::Side &side = p_joint->sides[i];
		if (side.anchor == nullptr || side.body == nullptr) {
			continue;
		}
		const Transform3D body_transform = side.body->moving ? side.body->previous_transform.interpolate_with(side.body->transform, (real_t)(p_index + 1) / p_count) : side.body->transform;
		const Transform3D transform = body_transform * (i == 0 ? p_joint->command.local_a : p_joint->command.local_b);
		if (transform != side.anchor_transform) {
			side.anchor_transform = transform;
			_pin_actor(side.anchor, transform);
		}
	}
	_drive_joint(p_joint, p_step);
}
