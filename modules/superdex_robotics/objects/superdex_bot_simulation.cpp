/**************************************************************************/
/*  superdex_bot_simulation.cpp                                           */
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

#include "superdex_bot_simulation.h"

#include "../misc/superdex_bot_loader.h"

#include "core/error/error_macros.h"
#include "core/templates/hash_set.h"

#include "modules/superdex_physics/misc/superdex_conversions.h"

#include <vector>

using namespace superdex::robotics;

#define CHECK_SUPERDEX(m_error, m_what) \
	ERR_FAIL_COND_MSG(!m_error.IsOK(), vformat("Superdex failed to %s: %s", m_what, m_error.GetDescription()))

template <typename T>
static mochi::Span<T> make_span(std::vector<T> &p_vector) {
	return mochi::Span<T>(p_vector.data(), p_vector.size());
}

template <typename T>
static mochi::Span<const T> make_const_span(const std::vector<T> &p_vector) {
	return mochi::Span<const T>(p_vector.data(), p_vector.size());
}

static String to_godot_string(std::string_view p_string) {
	return String::utf8(p_string.data(), p_string.size());
}

struct SuperdexBotSimulation::Extension : public SuperdexActorGroup::Extension {
	struct ActiveController {
		String name;
		ControllerBase *controller = nullptr;
		// Superdex applies this one by itself, with the same targets as the drive.
		bool uses_targets = false;
		std::vector<mochi::real> input;
	};

	Ref<SuperdexBotSimulation> simulation;
	RoboticsContext *context = nullptr;
	Bot *bot = nullptr;
	mochi::Actor *actor = nullptr;

	// The joints of the base come first in the actor, but aren't part of the robot's pose.
	int base_dofs = 0;
	int bot_dofs = 0;
	int actor_dofs = 0;
	bool has_pose_controller = false;
	bool drive_applied = false;
	std::vector<double> previous_targets;
	std::vector<double> targets;
	std::vector<mochi::real> pose;
	// What the drive has to move, per degree of freedom.
	std::vector<mochi::real> inertias;

	std::vector<ActiveController> controllers;
	std::vector<bool> controlled_dofs;
	std::vector<mochi::real> controller_forces;

	SensorGraph sensor_graph;
	double time = 0.0;
	double last_step = 0.0;
	int64_t step_count = 0;

	bool _create_controllers();
	void _create_sensors(mochi::Scene *p_scene);
	void _add_soft_inertias(mochi::Scene *p_scene, mochi::DynamicArray<ArticulatedLinkInertia> &r_inertias) const;
	void _compute_inertias(mochi::Scene *p_scene);
	mochi::PoseControllerParams _get_drive_params(const Drive &p_drive) const;
	void _apply_drive(const Drive &p_drive);
	void _run_controllers(double p_step);
	void _read_sensors();

	bool create(mochi::Scene *p_scene, const BotPrefab &p_prefab, const SuperdexBotLoader &p_loader);
	virtual void pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) override;
	virtual void post_step(mochi::Scene *p_scene, double p_duration) override;
	virtual void destroy(mochi::Scene *p_scene) override;

	virtual ~Extension() override {
		// The robot is gone already if the space was destroyed.
		sensor_graph.Clear();
		if (context != nullptr) {
			DestroyRoboticsContext(context);
		}
	}
};

bool SuperdexBotSimulation::Extension::create(mochi::Scene *p_scene, const BotPrefab &p_prefab, const SuperdexBotLoader &p_loader) {
	mochi::Error error;
	context = CreateRoboticsContext();
	bot = context->CreateBot(p_scene, p_prefab, p_loader, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK() || bot == nullptr, false, vformat("Failed to create the Superdex robot '%s': %s", simulation->settings.name, error.GetDescription()));
	actor = bot->GetArticulatedActor();
	actor_dofs = actor->GetNumDofs();
	bot_dofs = p_prefab._numDofs;
	base_dofs = actor_dofs - bot_dofs;

	pose.resize(actor_dofs);
	actor->GetArticulatedPose(make_span(pose), error);
	for (int i = 0; i < bot_dofs; i++) {
		previous_targets.push_back(pose[base_dofs + i]);
	}
	targets = previous_targets;
	controlled_dofs.resize(actor_dofs);
	_compute_inertias(p_scene);
	if (!_create_controllers()) {
		return false;
	}
	_create_sensors(p_scene);
	return true;
}

// SuperDex doesn't count what is attached to links, but soft fingertips can weigh more than the last link.
void SuperdexBotSimulation::Extension::_add_soft_inertias(mochi::Scene *p_scene, mochi::DynamicArray<ArticulatedLinkInertia> &r_inertias) const {
	mochi::Error error;
	const BotPrefab &prefab = bot->GetBotPrefab();
	const mochi::Span<const mochi::ActorHandle> handles = actor->GetNestedSoftActors(error);
	for (int i = 0; i < MIN((int)handles.size(), (int)prefab.nestedSoftActors.size()); i++) {
		const mochi::prefab::NestedSoftActorPrefab &soft = prefab.nestedSoftActors[i];
		const mochi::Actor *soft_actor = p_scene->GetActor(handles[i]);
		const int link = soft.link.empty() ? -1 : FindLinkIndexByName(prefab, std::string_view(soft.link));
		if (soft_actor == nullptr || link < 0 || r_inertias[link].mass <= 0) {
			continue;
		}
		const mochi::MeshDataView mesh = soft_actor->GetMesh();
		if (mesh.nodesPerElement != 4) {
			continue;
		}
		// The vertices are relative to the first link, for a pose of zero.
		const Transform3D to_link = SuperdexBotLoader::get_rest_transform(prefab, link).affine_inverse();
		const auto get_vertex = [&](int p_index) {
			const mochi::real *vertex = &mesh.coordinates[mesh.connectivity[p_index] * 3];
			return to_link.xform(Vector3(vertex[0], vertex[1], vertex[2]));
		};
		LocalVector<Pair<Vector3, real_t>> masses;
		real_t mass = 0.0;
		Vector3 moment;
		for (int j = 0; j + 3 < (int)mesh.connectivity.size(); j += 4) {
			const Vector3 a = get_vertex(j);
			const Vector3 b = get_vertex(j + 1);
			const Vector3 c = get_vertex(j + 2);
			const Vector3 d = get_vertex(j + 3);
			const real_t element_mass = Math::abs((b - a).cross(c - a).dot(d - a)) / 6.0 * soft.material.density;
			const Vector3 center = (a + b + c + d) / 4.0;
			masses.push_back(Pair<Vector3, real_t>(center, element_mass));
			mass += element_mass;
			moment += center * element_mass;
		}

		ArticulatedLinkInertia &inertia = r_inertias[link];
		const Vector3 old_center = to_godot(inertia.comLocal);
		const Vector3 new_center = (old_center * inertia.mass + moment) / (inertia.mass + mass);
		masses.push_back(Pair<Vector3, real_t>(old_center, inertia.mass));
		for (const Pair<Vector3, real_t> &part : masses) {
			const Vector3 offset = part.first - new_center;
			for (int row = 0; row < 3; row++) {
				for (int column = 0; column < 3; column++) {
					inertia.inertiaCom[row][column] += part.second * ((row == column ? offset.length_squared() : real_t(0.0)) - offset[row] * offset[column]);
				}
			}
		}
		inertia.mass += mass;
		inertia.comLocal = to_superdex(new_center);
	}
	CHECK_SUPERDEX(error, "calculate the inertia of soft parts");
}

// The same as what SuperDex Studio does for its pose control, except for soft parts.
void SuperdexBotSimulation::Extension::_compute_inertias(mochi::Scene *p_scene) {
	inertias.resize(bot_dofs);
	if (bot_dofs == 0) {
		return;
	}
	mochi::Error error;
	mochi::DynamicArray<ArticulatedLinkInertia> link_inertias;
	BuildArticulatedLinkInertias(actor, link_inertias, error);
	std::vector<mochi::TransformRT> link_transforms(link_inertias.size());
	std::vector<mochi::real> mass_matrix((size_t)actor_dofs * actor_dofs);
	actor->GetArticulatedLinkTransforms(make_span(link_transforms), error);
	_add_soft_inertias(p_scene, link_inertias);
	ComputeArticulatedMassMatrix(actor, link_inertias, make_const_span(link_transforms), actor_dofs, make_span(mass_matrix), error);
	CHECK_SUPERDEX(error, "calculate the inertia of a robot's joints");

	const BotPrefab &prefab = bot->GetBotPrefab();
	for (int i = 0; i < bot_dofs; i++) {
		// The inertia of a motor isn't part of the matrix.
		const BotJointPrefab &joint = prefab.joints[prefab._dofIndices[i]];
		const mochi::real motor = joint.inertia.value_or(0) * details::JointGainScale(joint.type, prefab.scale);
		const int dof = base_dofs + i;
		inertias[i] = MAX((mochi::real)0, mass_matrix[(size_t)dof * actor_dofs + dof] + MAX((mochi::real)0, motor));
	}
}

mochi::PoseControllerParams SuperdexBotSimulation::Extension::_get_drive_params(const Drive &p_drive) const {
	const BotPrefab &prefab = bot->GetBotPrefab();
	mochi::PoseControllerParams params(prefab.links.size());
	if (!p_drive.enabled) {
		return params;
	}
	mochi::Error error;
	const mochi::DynamicArray<mochi::real> effort_limits = GetEffortLimitsPerDof(prefab, error);
	const double omega = Math::TAU * p_drive.frequency;
	for (int i = 0; i < bot_dofs; i++) {
		// Every joint has the same index as the link that it moves.
		const int joint = prefab._dofIndices[i];
		const mochi::real effort_limit = i < (int)effort_limits.size() ? effort_limits[i] : mochi::real(-1);
		// Without any effort there's no motor.
		if (inertias[i] <= 0 || effort_limit == 0 || controlled_dofs[base_dofs + i] || p_drive.passive_joints.has(to_godot_string(prefab.joints[joint].name))) {
			continue;
		}
		const mochi::real stiffness = inertias[i] * omega * omega;
		mochi::PoseTrackingParams &tracking = params.jointTracking[joint];
		if (stiffness > tracking.stiffness) {
			tracking.stiffness = stiffness;
			tracking.damping = 2.0 * p_drive.damping_ratio * inertias[i] * omega;
			tracking.saturation = p_drive.effort_limits && effort_limit > 0 ? effort_limit / stiffness : mochi::real(-1);
		}
	}
	return params;
}

void SuperdexBotSimulation::Extension::_apply_drive(const Drive &p_drive) {
	for (const ActiveController &controller : controllers) {
		if (controller.uses_targets) {
			return;
		}
	}
	mochi::Error error;
	const mochi::PoseControllerParams params = _get_drive_params(p_drive);
	if (has_pose_controller) {
		actor->SetArticulatedPoseControllerParams(params, error);
	} else if (p_drive.enabled && bot_dofs > 0) {
		actor->AddArticulatedPoseController(params, error);
		has_pose_controller = error.IsOK();
	}
	CHECK_SUPERDEX(error, "set up the drive of a robot");
}

bool SuperdexBotSimulation::Extension::_create_controllers() {
	for (const Controller &settings : simulation->settings.controllers) {
		mochi::Error error;
		const CharString type = settings.type.utf8();
		const CharString name = settings.name.utf8();
		ControllerBase *controller = bot->CreateController(std::string_view(type.get_data()), std::string_view(name.get_data()), error);
		if (error.IsOK() && controller != nullptr) {
			const CharString params = settings.params.utf8();
			const CharString init_args = settings.init_args.is_empty() ? CharString("{}") : settings.init_args.utf8();
			controller->ConfigureFromSceneEntry(std::string_view(params.get_data()), std::string_view(init_args.get_data()), error);
		}
		if (!error.IsOK() || controller == nullptr) {
			ERR_PRINT(vformat("Failed to create the controller '%s' for the Superdex robot '%s': %s", settings.name, simulation->settings.name, error.GetDescription()));
			continue;
		}
		ActiveController active;
		active.name = settings.name;
		active.controller = controller;
		active.uses_targets = controller->GetInputKind() == ControllerInputKind::None && actor->HasArticulatedPoseController(error);
		has_pose_controller = has_pose_controller || active.uses_targets;
		if (!active.uses_targets) {
			active.input.resize(controller->GetInputSize());
			controller->GetCurrentInput(make_span(active.input), error);
			for (int dof : controller->GetControlledDofs()) {
				controlled_dofs[dof] = true;
			}
		}
		controllers.push_back(active);
	}
	return true;
}

void SuperdexBotSimulation::Extension::_run_controllers(double p_step) {
	mochi::Error error;
	std::vector<mochi::real> forces;
	std::vector<mochi::real> total;
	for (ActiveController &controller : controllers) {
		if (controller.uses_targets) {
			continue;
		}
		Transform3D controller_pose;
		bool has_pose = false;
		{
			MutexLock lock(simulation->mutex);
			if (const PackedFloat64Array *input = simulation->controller_inputs.getptr(controller.name)) {
				// The base isn't a joint, so there may be no values for it.
				int offset = (int)controller.input.size() - (int)input->size();
				if (offset == base_dofs && controller.controller->GetInputKind() == ControllerInputKind::JointPositions) {
					for (int i = 0; i < input->size(); i++) {
						controller.input[offset + i] = (*input)[i];
					}
				} else if (offset == 0) {
					for (int i = 0; i < input->size(); i++) {
						controller.input[i] = (*input)[i];
					}
				} else {
					ERR_PRINT(vformat("The controller '%s' needs %d values, but got %d.", controller.name, (int64_t)controller.input.size(), input->size()));
					simulation->controller_inputs.erase(controller.name);
				}
			}
			if (const Transform3D *transform = simulation->controller_poses.getptr(controller.name)) {
				controller_pose = *transform;
				has_pose = controller.controller->GetInputKind() == ControllerInputKind::Pose;
			}
		}
		if (has_pose) {
			// Superdex wants it relative to the first link, which can move.
			std::vector<mochi::TransformRT> links(bot->GetBotPrefab().links.size());
			actor->GetArticulatedLinkTransforms(make_span(links), error);
			const mochi::TransformRT local = to_superdex(to_godot(links[0]).affine_inverse() * controller_pose);
			for (int i = 0; i < 3; i++) {
				controller.input[i] = local.GetTranslation()[i];
			}
			memcpy(&controller.input[3], &local.GetRotation(), sizeof(mochi::real) * 4);
		}
		forces.assign(actor_dofs, 0);
		controller.controller->ComputeOutputFromInput(make_const_span(controller.input), p_step, make_span(forces), error);
		CHECK_SUPERDEX(error, vformat("run the controller '%s'", controller.name));
		total.resize(actor_dofs);
		for (int i = 0; i < actor_dofs; i++) {
			total[i] += forces[i];
		}
	}
	if (total.empty()) {
		return;
	}
	std::vector<int> dofs;
	std::vector<mochi::real> dof_forces;
	for (int i = 0; i < actor_dofs; i++) {
		const double link_force = i < (int)link_forces.size() ? link_forces[i] : 0.0;
		if (controlled_dofs[i] || link_force != 0.0) {
			dofs.push_back(i);
			dof_forces.push_back(total[i] + (mochi::real)link_force);
		}
	}
	actor->SetExternalForcesOnDofs(make_const_span(dofs), make_const_span(dof_forces), error);
	CHECK_SUPERDEX(error, "apply the forces of controllers");
}

void SuperdexBotSimulation::Extension::_create_sensors(mochi::Scene *p_scene) {
	mochi::Error error;
	Vector<Sensor> sensors;
	for (const BotLinkPrefab &link : bot->GetBotPrefab().links) {
		const String link_name = to_godot_string(link.name);
		for (const BotSensorPrefab &sensor : link.sensors) {
			// Superdex skips types that it doesn't have.
			for (const SensorHandle &handle : bot->FindSensorsByName(std::string_view(sensor.name))) {
				if (String::utf8(bot->GetSensorLinkName(handle, error)) != link_name) {
					continue;
				}
				const std::string_view type(sensor.type);
				if (type == SensorLinkContactForce::TypeName() || type == SensorLinkVertexForce::TypeName()) {
					// One sensor that doesn't work would disable the others too.
					const mochi::Actor *link_actor = bot->GetSensor(handle, error)->GetActor();
					if (link_actor == nullptr || !link_actor->IsQuerySupported(mochi::QueryType::TotalContactForce)) {
						WARN_PRINT(vformat("The sensor '%s' of the Superdex robot '%s' is ignored, since only links that have a shape and can move measure contact forces.", link_name + "/" + to_godot_string(sensor.name), simulation->settings.name));
						continue;
					}
				}
				mochi::DynamicArray<mochi::DynamicString> inputs;
				for (const mochi::DynamicString &input : sensor.inputs) {
					String name = to_godot_string(input);
					if (name.begins_with("./")) {
						name = link_name + "/" + name.trim_prefix("./");
					} else if (name.begins_with("../")) {
						name = name.trim_prefix("../");
					}
					inputs.push_back(mochi::DynamicString(name.utf8().get_data()));
				}
				Sensor info;
				info.name = link_name + "/" + to_godot_string(sensor.name);
				info.type = to_godot_string(sensor.type);
				const CharString name = info.name.utf8();
				sensor_graph.Add(std::string_view(name.get_data()), handle, bot->GetSensor(handle, error), inputs, error);
				sensor_graph.SetOutputEnabled(std::string_view(name.get_data()), true, error);
				sensors.push_back(info);
				break;
			}
		}
	}
	if (!sensors.is_empty()) {
		SensorScope scope;
		scope.scene = p_scene;
		scope.robotics = context;
		sensor_graph.Build(scope, error);
		if (error.IsOK()) {
			for (Sensor &sensor : sensors) {
				const CharString name = sensor.name.utf8();
				for (int32_t size : sensor_graph.Find(std::string_view(name.get_data()))->GetFormat().shape) {
					sensor.shape.push_back(size);
				}
			}
		} else {
			sensor_graph.Clear();
			sensors.clear();
			ERR_PRINT(vformat("Failed to set up the sensors of the Superdex robot '%s': %s", simulation->settings.name, error.GetDescription()));
		}
	}
	MutexLock lock(simulation->mutex);
	simulation->sensors = sensors;
}

void SuperdexBotSimulation::Extension::_read_sensors() {
	if (last_step <= 0.0) {
		return;
	}
	time += last_step;
	StepTime step_time;
	step_time.t = time;
	step_time.dt = last_step;
	step_time.step = ++step_count;
	last_step = 0.0;
	mochi::Error error;
	sensor_graph.Step(step_time, error);
	CHECK_SUPERDEX(error, "read the sensors of a robot");
}

void SuperdexBotSimulation::Extension::pre_substep(mochi::Scene *p_scene, double p_step, int p_index, int p_count) {
	const bool has_sensors = !sensor_graph.GetEnabledNodes().empty();
	if (has_sensors) {
		// What happened in the previous one.
		_read_sensors();
		last_step = p_step;
	}

	if (p_index == 0) {
		Drive new_drive;
		bool drive_changed = false;
		{
			MutexLock lock(simulation->mutex);
			drive_changed = simulation->drive_changed;
			simulation->drive_changed = false;
			new_drive = simulation->drive;
			previous_targets = targets;
			for (int i = 0; i < MIN(bot_dofs, (int)simulation->targets.size()); i++) {
				targets[i] = simulation->targets[i];
			}
		}
		if (drive_changed || !drive_applied) {
			drive_applied = true;
			_apply_drive(new_drive);
		}
	}
	if (has_pose_controller) {
		// The speed of the targets matters, so they have to move evenly.
		const double fraction = double(p_index + 1) / p_count;
		for (int i = 0; i < bot_dofs; i++) {
			pose[base_dofs + i] = Math::lerp(previous_targets[i], targets[i], fraction);
		}
		mochi::Error error;
		actor->SetArticulatedTargetPose(make_const_span(pose), error);
		CHECK_SUPERDEX(error, "set the target pose of a robot");
	}
	if (!controllers.empty()) {
		_run_controllers(p_step);
	}
}

void SuperdexBotSimulation::Extension::post_step(mochi::Scene *p_scene, double p_duration) {
	if (sensor_graph.GetEnabledNodes().empty()) {
		return;
	}
	_read_sensors();
	MutexLock lock(simulation->mutex);
	for (Sensor &sensor : simulation->sensors) {
		const CharString name = sensor.name.utf8();
		const SensorBase *source = sensor_graph.Find(std::string_view(name.get_data()));
		const SensorSample sample = source != nullptr ? source->Latest() : SensorSample();
		if (sample.data != nullptr) {
			const mochi::Span<const float> values = sample.Floats();
			sensor.values.resize(values.size());
			memcpy(sensor.values.ptrw(), values.data(), values.size() * sizeof(float));
		}
	}
}

void SuperdexBotSimulation::Extension::destroy(mochi::Scene *p_scene) {
	sensor_graph.Clear();
	controllers.clear();
	if (bot != nullptr) {
		context->DestroyBot(p_scene, bot->GetHandle());
		bot = nullptr;
		actor = nullptr;
	}
}

bool SuperdexBotSimulation::create(mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
	const SuperdexBotLoader *loader = static_cast<const SuperdexBotLoader *>(settings.loader.ptr());
	ERR_FAIL_COND_V(loader == nullptr || !loader->is_valid(), false);
	BotPrefab prefab = loader->get_prefab();
	const mochi::real scale = (mochi::real)settings.scale;
	Transform3D root = to_godot(prefab.worldFromRoot);
	root.origin *= settings.scale;
	prefab.worldFromRoot = to_superdex(settings.transform * root);
	prefab.scale *= scale;
	if (settings.pose.size() == prefab._numDofs) {
		prefab.defaultPose.clear();
		for (double value : settings.pose) {
			prefab.defaultPose.push_back((mochi::real)value);
		}
	}
	if (settings.base_mode != BASE_MODE_DEFAULT && !prefab.joints.empty()) {
		prefab.joints[0].type = settings.base_mode == BASE_MODE_FIXED ? mochi::ArticulatedJointType::Hard : mochi::ArticulatedJointType::Free;
	}
	if (!settings.gravity) {
		for (BotLinkPrefab &link : prefab.links) {
			link.hasGravity = false;
		}
	}
	for (const SensorSettings &sensor_settings : settings.sensors) {
		const int link = FindLinkIndexByName(prefab, std::string_view(sensor_settings.link.utf8().get_data()));
		if (link < 0) {
			ERR_PRINT(vformat("The Superdex robot '%s' has no link called '%s' for the sensor '%s'.", settings.name, sensor_settings.link, sensor_settings.name));
			continue;
		}
		BotSensorPrefab sensor;
		sensor.name = mochi::DynamicString(sensor_settings.name.utf8().get_data());
		sensor.type = mochi::DynamicString(sensor_settings.type.utf8().get_data());
		sensor.params = mochi::DynamicString(sensor_settings.params.utf8().get_data());
		sensor.parentFromSensor = to_superdex(sensor_settings.transform);
		for (const String &input : sensor_settings.inputs) {
			sensor.inputs.push_back(mochi::DynamicString(input.utf8().get_data()));
		}
		prefab.links[link].sensors.push_back(sensor);
	}

	std::shared_ptr<Extension> extension = std::make_shared<Extension>();
	extension->simulation = Ref<SuperdexBotSimulation>(this);
	r_result.extension = extension;
	if (!extension->create(p_scene, prefab, *loader)) {
		return false;
	}
	r_result.actors.push_back(extension->actor);
	return true;
}

/* Any thread */

void SuperdexBotSimulation::set_targets(const PackedFloat64Array &p_targets) {
	MutexLock lock(mutex);
	targets = p_targets;
}

void SuperdexBotSimulation::set_drive(const Drive &p_drive) {
	MutexLock lock(mutex);
	drive = p_drive;
	drive_changed = true;
}

void SuperdexBotSimulation::set_controller_input(const String &p_name, const PackedFloat64Array &p_input) {
	MutexLock lock(mutex);
	controller_inputs[p_name] = p_input;
	controller_poses.erase(p_name);
}

void SuperdexBotSimulation::set_controller_pose(const String &p_name, const Transform3D &p_transform) {
	MutexLock lock(mutex);
	controller_poses[p_name] = p_transform;
}

Vector<SuperdexBotSimulation::Sensor> SuperdexBotSimulation::get_sensors() const {
	MutexLock lock(mutex);
	return sensors;
}
