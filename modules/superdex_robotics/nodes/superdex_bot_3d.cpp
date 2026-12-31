/**************************************************************************/
/*  superdex_bot_3d.cpp                                                   */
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

#include "superdex_bot_3d.h"

#include "../misc/superdex_bot_loader.h"

#include "core/io/json.h"
#include "core/object/class_db.h"

#include "modules/superdex_physics/nodes/superdex_articulation_3d.h"

void SuperdexBot3D::set_bot(const Ref<SuperdexBot> &p_bot) {
	if (bot == p_bot) {
		return;
	}
	bot = p_bot;
	target_positions.clear();
	_update_joints();
	recreate();
}

void SuperdexBot3D::_update_joints() {
	joint_indices.clear();
	if (!has_source()) {
		return;
	}
	const PackedStringArray names = bot->get_joint_names();
	for (int i = names.size() - 1; i >= 0; i--) {
		joint_indices[names[i]] = i;
	}
}

int SuperdexBot3D::_find_joint(const String &p_name) const {
	const int *index = joint_indices.getptr(p_name);
	ERR_FAIL_NULL_V_MSG(index, -1, vformat("The robot has no joint called '%s'.", p_name));
	return *index;
}

bool SuperdexBot3D::get_layout(LocalVector<SuperdexActorLayout> &r_actors) const {
	return bot->get_loader()->get_layout(initial_pose, r_actors);
}

static String to_json(const Dictionary &p_dictionary) {
	return p_dictionary.is_empty() ? String() : JSON::stringify(p_dictionary, "", false, true);
}

SuperdexActorGroup::Builder SuperdexBot3D::make_builder(const Transform3D &p_transform, real_t p_scale) const {
	SuperdexBotSimulation::Settings settings;
	settings.loader = bot->get_loader();
	settings.name = get_name();
	settings.transform = p_transform;
	settings.scale = p_scale;
	settings.base_mode = (SuperdexBotSimulation::BaseMode)base_mode;
	settings.gravity = gravity_enabled;
	settings.pose = initial_pose;
	if (!initial_pose.is_empty() && initial_pose.size() != get_joint_count()) {
		WARN_PRINT(vformat("The initial pose of '%s' has %d values, but %d are needed. The default pose is used instead.", get_name(), initial_pose.size(), get_joint_count()));
	}
	for (const Variant &element : controllers) {
		const Ref<SuperdexBotController> controller = element;
		if (controller.is_valid()) {
			SuperdexBotSimulation::Controller controller_settings;
			controller_settings.name = controller->get_controller_name();
			controller_settings.type = controller->get_type();
			controller_settings.params = to_json(controller->get_parameters());
			controller_settings.init_args = to_json(controller->get_init_arguments());
			settings.controllers.push_back(controller_settings);
		}
	}
	for (const Variant &element : sensors) {
		const Ref<SuperdexBotSensor> sensor = element;
		if (sensor.is_valid()) {
			SuperdexBotSimulation::SensorSettings sensor_settings;
			sensor_settings.name = sensor->get_sensor_name();
			sensor_settings.type = sensor->get_type();
			sensor_settings.link = sensor->get_link();
			sensor_settings.transform = sensor->get_transform();
			sensor_settings.params = to_json(sensor->get_parameters());
			sensor_settings.inputs = sensor->get_inputs();
			settings.sensors.push_back(sensor_settings);
		}
	}
	if (simulation.is_valid()) {
		// This is a reset, so the previous targets are outdated.
		target_positions.clear();
	}
	simulation = Ref<SuperdexBotSimulation>(memnew(SuperdexBotSimulation(settings, target_positions, drive)));
	return [created = simulation](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) mutable {
		return created->create(p_scene, r_result);
	};
}

SuperdexArticulation3D *SuperdexBot3D::_get_articulation() const {
	for (int i = 0; i < get_child_count(); i++) {
		SuperdexArticulation3D *articulation = Object::cast_to<SuperdexArticulation3D>(get_child(i));
		if (articulation != nullptr && articulation->get_actor_index() == 0) {
			return articulation;
		}
	}
	return nullptr;
}

/* Drive */

void SuperdexBot3D::_update_drive() {
	if (simulation.is_valid()) {
		simulation->set_drive(drive);
	}
}

void SuperdexBot3D::set_drive_enabled(bool p_enabled) {
	drive.enabled = p_enabled;
	_update_drive();
}

void SuperdexBot3D::set_drive_frequency(double p_frequency) {
	ERR_FAIL_COND(p_frequency < 0.0);
	drive.frequency = p_frequency;
	_update_drive();
}

void SuperdexBot3D::set_drive_damping_ratio(double p_ratio) {
	ERR_FAIL_COND(p_ratio < 0.0);
	drive.damping_ratio = p_ratio;
	_update_drive();
}

void SuperdexBot3D::set_drive_effort_limits_enabled(bool p_enabled) {
	drive.effort_limits = p_enabled;
	_update_drive();
}

void SuperdexBot3D::set_passive_joints(const PackedStringArray &p_joints) {
	drive.passive_joints = p_joints;
	_update_drive();
}

/* Joints */

int SuperdexBot3D::get_joint_count() const {
	return has_source() ? bot->get_joint_names().size() : 0;
}

PackedStringArray SuperdexBot3D::get_joint_names() const {
	return has_source() ? bot->get_joint_names() : PackedStringArray();
}

PackedFloat64Array SuperdexBot3D::get_joint_positions() const {
	if (get_group().is_null() || !get_group()->is_ready()) {
		const PackedFloat64Array pose = initial_pose.size() == get_joint_count() || !has_source() ? initial_pose : bot->get_default_pose();
		return pose;
	}
	const PackedFloat64Array positions = get_group()->get_state(0).dof_positions;
	return positions.slice(positions.size() - get_joint_count());
}

PackedFloat64Array SuperdexBot3D::get_joint_velocities() const {
	if (get_group().is_null() || !get_group()->is_ready()) {
		PackedFloat64Array velocities;
		velocities.resize_initialized(get_joint_count());
		return velocities;
	}
	const PackedFloat64Array velocities = get_group()->get_state(0).dof_velocities;
	return velocities.slice(velocities.size() - get_joint_count());
}

double SuperdexBot3D::get_joint_position(const String &p_joint) const {
	const int index = _find_joint(p_joint);
	const PackedFloat64Array positions = get_joint_positions();
	return index >= 0 && index < positions.size() ? positions[index] : 0.0;
}

PackedFloat64Array SuperdexBot3D::get_joint_lower_limits() const {
	PackedFloat64Array limits;
	if (const SuperdexArticulation3D *articulation = _get_articulation()) {
		limits = articulation->get_dof_lower_limits();
	}
	return limits.slice(MAX(0, limits.size() - get_joint_count()));
}

PackedFloat64Array SuperdexBot3D::get_joint_upper_limits() const {
	PackedFloat64Array limits;
	if (const SuperdexArticulation3D *articulation = _get_articulation()) {
		limits = articulation->get_dof_upper_limits();
	}
	return limits.slice(MAX(0, limits.size() - get_joint_count()));
}

void SuperdexBot3D::set_target_positions(const PackedFloat64Array &p_positions) {
	ERR_FAIL_COND_MSG(p_positions.size() != get_joint_count(), vformat("Expected %d values, but got %d.", get_joint_count(), p_positions.size()));
	target_positions = p_positions;
	if (simulation.is_valid()) {
		simulation->set_targets(target_positions);
	}
}

PackedFloat64Array SuperdexBot3D::get_target_positions() const {
	if (!target_positions.is_empty() || !has_source()) {
		return target_positions;
	}
	// Until something else is set, the robot holds the pose that it started with.
	return bot->get_loader()->get_scaled_pose(initial_pose, is_inside_tree() ? Math::abs(get_global_basis().get_scale().x) : 1.0);
}

void SuperdexBot3D::set_target_position(const String &p_joint, double p_position) {
	const int index = _find_joint(p_joint);
	if (index >= 0) {
		PackedFloat64Array positions = get_target_positions();
		positions.write[index] = p_position;
		set_target_positions(positions);
	}
}

double SuperdexBot3D::get_target_position(const String &p_joint) const {
	const int index = _find_joint(p_joint);
	return index >= 0 ? get_target_positions()[index] : 0.0;
}

/* Controllers and sensors */

void SuperdexBot3D::set_controller_input(const String &p_controller, const PackedFloat64Array &p_input) {
	ERR_FAIL_COND_MSG(simulation.is_null(), "Controllers only exist in the scene tree while the game runs.");
	simulation->set_controller_input(p_controller, p_input);
}

void SuperdexBot3D::set_controller_target(const String &p_controller, const Transform3D &p_transform) {
	ERR_FAIL_COND_MSG(simulation.is_null(), "Controllers only exist in the scene tree while the game runs.");
	simulation->set_controller_pose(p_controller, p_transform.orthonormalized());
}

PackedStringArray SuperdexBot3D::get_sensor_names() const {
	PackedStringArray names;
	if (simulation.is_valid()) {
		for (const SuperdexBotSimulation::Sensor &sensor : simulation->get_sensors()) {
			names.push_back(sensor.name);
		}
	}
	return names;
}

SuperdexBotSimulation::Sensor SuperdexBot3D::_get_sensor(const String &p_name) const {
	if (is_active()) {
		for (const SuperdexBotSimulation::Sensor &sensor : simulation->get_sensors()) {
			if (sensor.name == p_name) {
				return sensor;
			}
		}
		ERR_PRINT(vformat("The robot has no sensor called '%s'.", p_name));
	}
	return SuperdexBotSimulation::Sensor();
}

PackedFloat32Array SuperdexBot3D::get_sensor_values(const String &p_sensor) const {
	return _get_sensor(p_sensor).values;
}

PackedInt32Array SuperdexBot3D::get_sensor_shape(const String &p_sensor) const {
	return _get_sensor(p_sensor).shape;
}

Transform3D SuperdexBot3D::get_base_transform() const {
	if (get_group().is_valid() && get_group()->is_ready()) {
		// The robot itself comes before its links.
		return get_group()->get_state(1).transform.orthonormalized();
	}
	LocalVector<SuperdexActorLayout> actors;
	Transform3D base = get_global_transform().orthonormalized() * get_studio_to_godot();
	if (has_source() && get_layout(actors) && actors.size() > 1) {
		Transform3D local = actors[1].transform;
		local.origin *= get_simulation_scale();
		base *= local;
	}
	return base.orthonormalized();
}

real_t SuperdexBot3D::get_simulation_scale() const {
	return Math::abs(get_global_basis().get_scale().x);
}

SuperdexActor3D *SuperdexBot3D::get_link(const String &p_link) const {
	return has_source() ? get_actor(bot->get_loader()->get_layout_name() + "/" + p_link) : nullptr;
}

PackedStringArray SuperdexBot3D::get_configuration_warnings() const {
	PackedStringArray warnings = SuperdexActorGroup3D::get_configuration_warnings();
	if (!has_source()) {
		warnings.push_back(RTR("A robot is needed. Import a robot from SuperDex Studio and add it to the scene."));
	}
	return warnings;
}

void SuperdexBot3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_bot", "bot"), &SuperdexBot3D::set_bot);
	ClassDB::bind_method(D_METHOD("get_bot"), &SuperdexBot3D::get_bot);
	ClassDB::bind_method(D_METHOD("set_base_mode", "mode"), &SuperdexBot3D::set_base_mode);
	ClassDB::bind_method(D_METHOD("get_base_mode"), &SuperdexBot3D::get_base_mode);
	ClassDB::bind_method(D_METHOD("set_gravity_enabled", "enabled"), &SuperdexBot3D::set_gravity_enabled);
	ClassDB::bind_method(D_METHOD("is_gravity_enabled"), &SuperdexBot3D::is_gravity_enabled);
	ClassDB::bind_method(D_METHOD("set_initial_pose", "pose"), &SuperdexBot3D::set_initial_pose);
	ClassDB::bind_method(D_METHOD("get_initial_pose"), &SuperdexBot3D::get_initial_pose);
	ClassDB::bind_method(D_METHOD("set_drive_enabled", "enabled"), &SuperdexBot3D::set_drive_enabled);
	ClassDB::bind_method(D_METHOD("is_drive_enabled"), &SuperdexBot3D::is_drive_enabled);
	ClassDB::bind_method(D_METHOD("set_drive_frequency", "frequency"), &SuperdexBot3D::set_drive_frequency);
	ClassDB::bind_method(D_METHOD("get_drive_frequency"), &SuperdexBot3D::get_drive_frequency);
	ClassDB::bind_method(D_METHOD("set_drive_damping_ratio", "ratio"), &SuperdexBot3D::set_drive_damping_ratio);
	ClassDB::bind_method(D_METHOD("get_drive_damping_ratio"), &SuperdexBot3D::get_drive_damping_ratio);
	ClassDB::bind_method(D_METHOD("set_drive_effort_limits_enabled", "enabled"), &SuperdexBot3D::set_drive_effort_limits_enabled);
	ClassDB::bind_method(D_METHOD("is_drive_effort_limits_enabled"), &SuperdexBot3D::is_drive_effort_limits_enabled);
	ClassDB::bind_method(D_METHOD("set_passive_joints", "joints"), &SuperdexBot3D::set_passive_joints);
	ClassDB::bind_method(D_METHOD("get_passive_joints"), &SuperdexBot3D::get_passive_joints);

	ClassDB::bind_method(D_METHOD("get_joint_count"), &SuperdexBot3D::get_joint_count);
	ClassDB::bind_method(D_METHOD("get_joint_names"), &SuperdexBot3D::get_joint_names);
	ClassDB::bind_method(D_METHOD("get_joint_positions"), &SuperdexBot3D::get_joint_positions);
	ClassDB::bind_method(D_METHOD("get_joint_velocities"), &SuperdexBot3D::get_joint_velocities);
	ClassDB::bind_method(D_METHOD("get_joint_position", "joint"), &SuperdexBot3D::get_joint_position);
	ClassDB::bind_method(D_METHOD("get_joint_lower_limits"), &SuperdexBot3D::get_joint_lower_limits);
	ClassDB::bind_method(D_METHOD("get_joint_upper_limits"), &SuperdexBot3D::get_joint_upper_limits);
	ClassDB::bind_method(D_METHOD("set_target_positions", "positions"), &SuperdexBot3D::set_target_positions);
	ClassDB::bind_method(D_METHOD("get_target_positions"), &SuperdexBot3D::get_target_positions);
	ClassDB::bind_method(D_METHOD("set_target_position", "joint", "position"), &SuperdexBot3D::set_target_position);
	ClassDB::bind_method(D_METHOD("get_target_position", "joint"), &SuperdexBot3D::get_target_position);
	ClassDB::bind_method(D_METHOD("get_link", "link"), &SuperdexBot3D::get_link);

	ClassDB::bind_method(D_METHOD("set_controllers", "controllers"), &SuperdexBot3D::set_controllers);
	ClassDB::bind_method(D_METHOD("get_controllers"), &SuperdexBot3D::get_controllers);
	ClassDB::bind_method(D_METHOD("set_controller_input", "controller", "input"), &SuperdexBot3D::set_controller_input);
	ClassDB::bind_method(D_METHOD("set_controller_target", "controller", "transform"), &SuperdexBot3D::set_controller_target);
	ClassDB::bind_method(D_METHOD("set_sensors", "sensors"), &SuperdexBot3D::set_sensors);
	ClassDB::bind_method(D_METHOD("get_sensors"), &SuperdexBot3D::get_sensors);
	ClassDB::bind_method(D_METHOD("get_sensor_names"), &SuperdexBot3D::get_sensor_names);
	ClassDB::bind_method(D_METHOD("get_sensor_values", "sensor"), &SuperdexBot3D::get_sensor_values);
	ClassDB::bind_method(D_METHOD("get_sensor_shape", "sensor"), &SuperdexBot3D::get_sensor_shape);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "bot", PROPERTY_HINT_RESOURCE_TYPE, SuperdexBot::get_class_static()), "set_bot", "get_bot");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "base_mode", PROPERTY_HINT_ENUM, "Default,Fixed,Free"), "set_base_mode", "get_base_mode");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "gravity_enabled"), "set_gravity_enabled", "is_gravity_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT64_ARRAY, "initial_pose"), "set_initial_pose", "get_initial_pose");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "passive_joints"), "set_passive_joints", "get_passive_joints");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "controllers", PROPERTY_HINT_ARRAY_TYPE, MAKE_RESOURCE_TYPE_HINT(SuperdexBotController::get_class_static())), "set_controllers", "get_controllers");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "sensors", PROPERTY_HINT_ARRAY_TYPE, MAKE_RESOURCE_TYPE_HINT(SuperdexBotSensor::get_class_static())), "set_sensors", "get_sensors");
	ADD_GROUP("Drive", "drive_");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "drive_enabled"), "set_drive_enabled", "is_drive_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "drive_frequency", PROPERTY_HINT_RANGE, "0.1,100,0.05,or_greater,suffix:Hz"), "set_drive_frequency", "get_drive_frequency");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "drive_damping_ratio", PROPERTY_HINT_RANGE, "0,2,0.01,or_greater"), "set_drive_damping_ratio", "get_drive_damping_ratio");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "drive_effort_limits_enabled"), "set_drive_effort_limits_enabled", "is_drive_effort_limits_enabled");

	BIND_ENUM_CONSTANT(BASE_MODE_DEFAULT);
	BIND_ENUM_CONSTANT(BASE_MODE_FIXED);
	BIND_ENUM_CONSTANT(BASE_MODE_FREE);
}
