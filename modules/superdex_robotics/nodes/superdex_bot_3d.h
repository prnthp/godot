/**************************************************************************/
/*  superdex_bot_3d.h                                                     */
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

#pragma once

#include "../objects/superdex_bot_simulation.h"
#include "../resources/superdex_bot.h"
#include "../resources/superdex_bot_controller.h"
#include "../resources/superdex_bot_sensor.h"

#include "modules/superdex_physics/nodes/superdex_actor_group_3d.h"

class SuperdexArticulation3D;

// Simulates a robot in the physics space it's in, and moves its joints.
class SuperdexBot3D : public SuperdexActorGroup3D {
	GDCLASS(SuperdexBot3D, SuperdexActorGroup3D);

public:
	enum BaseMode {
		BASE_MODE_DEFAULT = SuperdexBotSimulation::BASE_MODE_DEFAULT,
		BASE_MODE_FIXED = SuperdexBotSimulation::BASE_MODE_FIXED,
		BASE_MODE_FREE = SuperdexBotSimulation::BASE_MODE_FREE,
	};

private:
	Ref<SuperdexBot> bot;
	BaseMode base_mode = BASE_MODE_DEFAULT;
	bool gravity_enabled = true;
	PackedFloat64Array initial_pose;
	SuperdexBotSimulation::Drive drive;
	TypedArray<SuperdexBotController> controllers;
	TypedArray<SuperdexBotSensor> sensors;

	// Null while it isn't in the scene tree of a running game.
	mutable Ref<SuperdexBotSimulation> simulation;
	mutable PackedFloat64Array target_positions;
	HashMap<String, int> joint_indices;

	SuperdexArticulation3D *_get_articulation() const;
	void _update_drive();
	void _update_joints();
	int _find_joint(const String &p_name) const;
	SuperdexBotSimulation::Sensor _get_sensor(const String &p_name) const;

protected:
	static void _bind_methods();

	virtual bool has_source() const override { return bot.is_valid() && !bot->is_empty(); }
	virtual bool get_layout(LocalVector<SuperdexActorLayout> &r_actors) const override;
	virtual PackedByteArray get_model_data(const String &p_path) const override { return bot->get_model_data(p_path); }
	virtual String get_root_path() const override { return bot->get_root_path(); }
	virtual SuperdexActorGroup::Builder make_builder(const Transform3D &p_transform, real_t p_scale) const override;
	virtual void group_destroyed() override { simulation.unref(); }

public:
	void set_bot(const Ref<SuperdexBot> &p_bot);
	Ref<SuperdexBot> get_bot() const { return bot; }

	// These need a `reset()` while the robot exists.
	void set_base_mode(BaseMode p_mode) { base_mode = p_mode; }
	BaseMode get_base_mode() const { return base_mode; }
	void set_gravity_enabled(bool p_enabled) { gravity_enabled = p_enabled; }
	bool is_gravity_enabled() const { return gravity_enabled; }
	void set_initial_pose(const PackedFloat64Array &p_pose) { initial_pose = p_pose; }
	PackedFloat64Array get_initial_pose() const { return initial_pose; }
	void set_controllers(const TypedArray<SuperdexBotController> &p_controllers) { controllers = p_controllers; }
	TypedArray<SuperdexBotController> get_controllers() const { return controllers; }
	void set_sensors(const TypedArray<SuperdexBotSensor> &p_sensors) { sensors = p_sensors; }
	TypedArray<SuperdexBotSensor> get_sensors() const { return sensors; }

	void set_drive_enabled(bool p_enabled);
	bool is_drive_enabled() const { return drive.enabled; }
	void set_drive_frequency(double p_frequency);
	double get_drive_frequency() const { return drive.frequency; }
	void set_drive_damping_ratio(double p_ratio);
	double get_drive_damping_ratio() const { return drive.damping_ratio; }
	void set_drive_effort_limits_enabled(bool p_enabled);
	bool is_drive_effort_limits_enabled() const { return drive.effort_limits; }
	void set_passive_joints(const PackedStringArray &p_joints);
	PackedStringArray get_passive_joints() const { return drive.passive_joints; }

	int get_joint_count() const;
	PackedStringArray get_joint_names() const;
	// One value for each joint, in the order of the names. Joints that move along three axes have three.
	PackedFloat64Array get_joint_positions() const;
	PackedFloat64Array get_joint_velocities() const;
	double get_joint_position(const String &p_joint) const;
	PackedFloat64Array get_joint_lower_limits() const;
	PackedFloat64Array get_joint_upper_limits() const;

	void set_target_positions(const PackedFloat64Array &p_positions);
	PackedFloat64Array get_target_positions() const;
	void set_target_position(const String &p_joint, double p_position);
	double get_target_position(const String &p_joint) const;

	void set_controller_input(const String &p_controller, const PackedFloat64Array &p_input);
	// Only for controllers that move a link to a global transform.
	void set_controller_target(const String &p_controller, const Transform3D &p_transform);

	// These start with the name of the link.
	PackedStringArray get_sensor_names() const;
	PackedFloat32Array get_sensor_values(const String &p_sensor) const;
	PackedInt32Array get_sensor_shape(const String &p_sensor) const;

	// Where the first link is, without scale.
	Transform3D get_base_transform() const;
	real_t get_simulation_scale() const;

	SuperdexActor3D *get_link(const String &p_link) const;

	virtual PackedStringArray get_configuration_warnings() const override;
};

VARIANT_ENUM_CAST(SuperdexBot3D::BaseMode);
