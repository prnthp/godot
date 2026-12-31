/**************************************************************************/
/*  superdex_space_3d.cpp                                                 */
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

#include "superdex_space_3d.h"

#include "../joints/superdex_joint_3d.h"
#include "../misc/superdex_conversions.h"
#include "../objects/superdex_body_3d.h"
#include "../superdex_context.h"
#include "../superdex_project_settings.h"

#include "core/error/error_macros.h"
#include "core/os/os.h"
#include "servers/physics_3d/physics_server_3d.h"

static constexpr int MAX_LINEAR_SOLVER_ITERATIONS = 1000;

SuperdexSpace3D::~SuperdexSpace3D() {
	_wait_before_closing();
	for (const Ref<SuperdexSpaceObject> &object : objects) {
		object->exit_space();
	}
	for (const Ref<SuperdexSpaceObject> &object : removed_objects) {
		object->exit_space();
	}
	while (!bodies.is_empty()) {
		bodies.begin()->value->set_space(nullptr);
	}
	// Destroying the context also destroys its scenes.
	if (scene != nullptr && SuperdexContext::get() != nullptr) {
		SuperdexContext::get()->DestroyAsyncScene(scene);
	}
}

void SuperdexSpace3D::_wait_before_closing() {
	if (!stepping) {
		return;
	}
	// The debugger can pause the simulation in the middle of a step. Nobody could resume it if the game
	// waited for that while it closes.
	constexpr uint64_t DEBUGGER_TIMEOUT = 2'000'000;
	const uint64_t start = OS::get_singleton()->get_ticks_usec();
	while (SuperdexContext::is_debugger_connected()) {
		if (step_finished.try_wait()) {
			stepping = false;
			return;
		}
		if (OS::get_singleton()->get_ticks_usec() - start > DEBUGGER_TIMEOUT) {
			SuperdexContext::disconnect_debugger();
			break;
		}
		OS::get_singleton()->delay_usec(1000);
	}
	step_finished.wait();
	stepping = false;
}

void SuperdexSpace3D::set_param(PS3DE::AreaParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY: {
			gravity = p_value;
			gravity_changed = true;
		} break;
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR: {
			gravity_direction = p_value;
			gravity_changed = true;
		} break;
		case PS3DE::AREA_PARAM_LINEAR_DAMP: {
			linear_damp = p_value;
		} break;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP: {
			angular_damp = p_value;
		} break;
		default: {
			return;
		}
	}
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		E.value->environment_changed();
	}
}

Variant SuperdexSpace3D::get_param(PS3DE::AreaParameter p_param) const {
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY:
			return gravity;
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR:
			return gravity_direction;
		case PS3DE::AREA_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP:
			return angular_damp;
		default:
			return Variant();
	}
}

void SuperdexSpace3D::add_body(SuperdexBody3D *p_body) {
	bodies.insert(p_body->get_rid(), p_body);
	changed_bodies.insert(p_body);
}

void SuperdexSpace3D::update_area_effects(PhysicsServer3D *p_query_server, bool p_has_effects) {
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		if (!E.value->is_dynamic()) {
			continue;
		}
		const PhysicsDirectBodyState3D *state = p_has_effects ? p_query_server->body_get_direct_state(E.key) : nullptr;
		if (state != nullptr) {
			E.value->set_area_effects(state->get_total_gravity(), state->get_total_linear_damp(), state->get_total_angular_damp());
		} else {
			E.value->clear_area_effects();
		}
	}
}

void SuperdexSpace3D::remove_body(SuperdexBody3D *p_body) {
	bodies.erase(p_body->get_rid());
	changed_bodies.erase(p_body);
	updated_bodies.erase(p_body->get_rid());
	if (scene != nullptr) {
		removed_bodies.push_back(p_body->get_rid());
	}
}

void SuperdexSpace3D::body_changed(SuperdexBody3D *p_body) {
	changed_bodies.insert(p_body);
}

void SuperdexSpace3D::remove_joint(SuperdexJoint3D *p_joint) {
	changed_joints.erase(p_joint);
	if (scene != nullptr) {
		removed_joints.push_back(p_joint->get_rid());
	}
}

void SuperdexSpace3D::joint_changed(SuperdexJoint3D *p_joint) {
	changed_joints.insert(p_joint);
}

void SuperdexSpace3D::set_max_debug_contacts(int p_count) {
	max_debug_contacts = p_count;
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		E.value->debug_contacts_changed();
	}
}

Vector<Vector3> SuperdexSpace3D::get_debug_contacts() const {
	Vector<Vector3> positions;
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		for (const SuperdexContact &contact : E.value->get_contacts()) {
			if (positions.size() == max_debug_contacts) {
				return positions;
			}
			positions.push_back(contact.position);
		}
	}
	return positions;
}

int SuperdexSpace3D::get_active_body_count() const {
	int count = 0;
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		if (E.value->is_dynamic() && !E.value->is_sleeping()) {
			count++;
		}
	}
	return count;
}

void SuperdexSpace3D::_apply_results() {
	stepping = false;
	steps_finished++;
	last_step = step_data.tick_duration;
	const SuperdexSimulation::Statistics &simulated = simulation.get_statistics();
	statistics.tick_time = tick_cost;
	statistics.solver_time = simulated.solver_time / step_data.ticks;
	statistics.simulated_time = simulated.simulated_time;
	statistics.steps = simulated.steps;
	statistics.solver_iterations = simulated.solver_iterations;
	statistics.actors = simulated.actors;
	statistics.constraints = simulated.constraints;
	statistics.skipped_ticks = ticks_skipped;

	for (const Ref<SuperdexSpaceObject> &object : step_data.objects) {
		object->apply_results();
	}
	const auto find_collider = [this](uint64_t p_actor, SuperdexSpaceObject::Collider &r_collider) {
		if (simulation.find_body(p_actor, r_collider.rid, r_collider.shape)) {
			SuperdexBody3D **collider = bodies.getptr(r_collider.rid);
			r_collider.id = collider != nullptr ? (*collider)->get_instance_id() : ObjectID();
			return true;
		}
		for (const Ref<SuperdexSpaceObject> &object : step_data.objects) {
			if (object->find_collider(p_actor, r_collider.rid, r_collider.id)) {
				return true;
			}
		}
		return false;
	};
	for (const Ref<SuperdexSpaceObject> &object : step_data.objects) {
		object->find_contact_colliders(find_collider);
	}
	for (SuperdexBodyState &state : states) {
		for (SuperdexContact &contact : state.contacts) {
			if (contact.collider.is_valid()) {
				SuperdexBody3D **collider = bodies.getptr(contact.collider);
				contact.collider_id = collider != nullptr ? (*collider)->get_instance_id() : ObjectID();
				continue;
			}
			for (const Ref<SuperdexSpaceObject> &object : step_data.objects) {
				if (object->find_collider(contact.collider_actor, contact.collider, contact.collider_id)) {
					break;
				}
			}
		}
		SuperdexBody3D **body = bodies.getptr(state.body);
		if (body != nullptr) {
			(*body)->apply_state(state);
			updated_bodies.insert(state.body);
		}
	}
	states.clear();
}

void SuperdexSpace3D::add_object(const Ref<SuperdexSpaceObject> &p_object) {
	MutexLock lock(objects_mutex);
	objects.push_back(p_object);
	new_objects.push_back(p_object);
}

void SuperdexSpace3D::remove_object(const Ref<SuperdexSpaceObject> &p_object) {
	MutexLock lock(objects_mutex);
	if (objects.erase(p_object) && !new_objects.erase(p_object)) {
		removed_objects.push_back(p_object);
	}
}

void SuperdexSpace3D::wait_for_step() {
	if (stepping) {
		step_finished.wait();
		_apply_results();
	}
}

void SuperdexSpace3D::sync() {
	if (!SuperdexProjectSettings::async_stepping || must_wait) {
		must_wait = false;
		wait_for_step();
	} else if (stepping && step_finished.try_wait()) {
		_apply_results();
	}
}

void SuperdexSpace3D::run_command(const std::function<void(mochi::Scene *)> &p_command) {
	if (scene != nullptr) {
		scene->QueueCommand(p_command);
	} else {
		callbacks.push_back(p_command);
	}
}

void SuperdexSpace3D::step(double p_step) {
	if (p_step <= 0.0) {
		return;
	}
	const bool is_single_tick = paused.is_set();
	if (!is_single_tick) {
		ticks_since_step++;
	}
	sync();
	if (stepping) {
		return;
	}
	if (is_single_tick) {
		if (requested_ticks.get() == 0) {
			return;
		}
		requested_ticks.decrement();
		ticks_since_step = 1;
	} else {
		requested_ticks.set(0);
	}

	if (scene == nullptr) {
		// Not created earlier, because spaces can be created on any thread.
		mochi::Context *context = SuperdexContext::get();
		ERR_FAIL_NULL(context);
		mochi::Error error;
		scene = context->CreateAsyncScenePaused("Godot space", error);
		ERR_FAIL_COND_MSG(!error.IsOK(), vformat("Failed to create a Superdex scene: %s", error.GetDescription()));
	}

	// Several ticks can come at once when the frame rate is low.
	constexpr int MAX_TICKS = 8;
	const double affordable_ticks = tick_cost > 0.0 ? ticks_since_step * p_step / tick_cost : 1.0;
	step_data.tick_duration = p_step;
	step_data.ticks = MIN(ticks_since_step, (int)CLAMP(affordable_ticks, 1.0, MAX_TICKS));
	ticks_skipped += ticks_since_step - step_data.ticks;
	step_data.substeps = SuperdexProjectSettings::substeps;
	step_data.draw_bodies = !bodies_not_drawn.is_set();
	step_data.removed_bodies = removed_bodies;
	removed_bodies.clear();
	step_data.removed_joints = removed_joints;
	removed_joints.clear();
	step_data.joints.clear();
	step_data.joints.resize(changed_joints.size());
	uint32_t joint_index = 0;
	for (const SuperdexJoint3D *joint : changed_joints) {
		joint->fill_command(step_data.joints[joint_index++], p_step);
	}
	changed_joints.clear();
	step_data.callbacks = callbacks;
	callbacks.clear();
	if (gravity_changed) {
		gravity_changed = false;
		step_data.callbacks.push_back([gravity_vector = to_superdex(get_gravity())](mochi::Scene *p_scene) {
			p_scene->SetGravity(gravity_vector);
		});
	}
	if (integration_method != SuperdexProjectSettings::integration_method || max_solver_iterations != SuperdexProjectSettings::max_solver_iterations) {
		integration_method = SuperdexProjectSettings::integration_method;
		max_solver_iterations = SuperdexProjectSettings::max_solver_iterations;
		step_data.callbacks.push_back([method = (mochi::IntegrationMethod)integration_method, iterations = max_solver_iterations](mochi::Scene *p_scene) {
			mochi::Error error;
			mochi::SolverParams params = p_scene->GetSolverParams();
			params.integrationMethod = method;
			params.nonLinearSolver.maxIter = iterations;
			// The limit that Superdex picks by itself is too low for chains of light and heavy bodies.
			params.linearSolver.maxIter = MAX_LINEAR_SOLVER_ITERATIONS;
			p_scene->SetSolverParams(params, error);
			ERR_FAIL_COND_MSG(!error.IsOK(), vformat("Failed to change the settings of the Superdex solver: %s", error.GetDescription()));
		});
	}

	const HashSet<SuperdexBody3D *> changed(changed_bodies);
	changed_bodies.clear();
	step_data.bodies.clear();
	step_data.bodies.resize(changed.size());
	uint32_t index = 0;
	for (SuperdexBody3D *body : changed) {
		body->fill_command(step_data.bodies[index++], ticks_since_step);
	}
	{
		MutexLock lock(objects_mutex);
		step_data.objects = objects;
		step_data.removed_objects = removed_objects;
		removed_objects.clear();
		for (const Ref<SuperdexSpaceObject> &object : new_objects) {
			object->enter_space(rid);
		}
		must_wait = !new_objects.is_empty();
		new_objects.clear();
	}
	for (const Ref<SuperdexSpaceObject> &object : step_data.removed_objects) {
		object->exit_space();
	}
	for (const Ref<SuperdexSpaceObject> &object : step_data.objects) {
		object->send_commands(ticks_since_step);
	}
	ticks_since_step = 0;

	// The scene stays paused, so that it only advances when a tick tells it to.
	stepping = true;
	scene->QueueCommand([this](mochi::Scene *p_scene) {
		const uint64_t start = OS::get_singleton()->get_ticks_usec();
		simulation.run(p_scene, step_data, states);
		tick_cost = (OS::get_singleton()->get_ticks_usec() - start) / 1'000'000.0 / step_data.ticks;
		step_finished.post();
	});
}

void SuperdexSpace3D::call_queries() {
	// Look them up again for every call, because callbacks can remove bodies.
	LocalVector<RID> integrated;
	for (const KeyValue<RID, SuperdexBody3D *> &E : bodies) {
		if (E.value->has_force_integration_callback() && E.value->is_dynamic() && !E.value->is_sleeping()) {
			integrated.push_back(E.key);
		}
	}
	for (const RID &body_rid : integrated) {
		SuperdexBody3D **body = bodies.getptr(body_rid);
		if (body != nullptr) {
			(*body)->call_force_integration();
		}
	}

	LocalVector<Ref<SuperdexSpaceObject>> current_objects;
	{
		MutexLock lock(objects_mutex);
		current_objects = objects;
	}
	for (const Ref<SuperdexSpaceObject> &object : current_objects) {
		object->call_queries();
	}

	const HashSet<RID> updated(updated_bodies);
	updated_bodies.clear();
	for (const RID &body_rid : updated) {
		SuperdexBody3D **body = bodies.getptr(body_rid);
		if (body != nullptr) {
			(*body)->call_state_sync();
		}
	}
}
