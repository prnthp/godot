/**************************************************************************/
/*  superdex_bot_simulation.h                                             */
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

#include "modules/superdex_physics/objects/superdex_actor_group.h"

// What a robot does while it's simulated. Any thread can change its targets and read its sensors.
class SuperdexBotSimulation : public RefCounted {
	GDSOFTCLASS(SuperdexBotSimulation, RefCounted);

public:
	enum BaseMode {
		// What the robot's file says.
		BASE_MODE_DEFAULT,
		BASE_MODE_FIXED,
		BASE_MODE_FREE,
	};

	// Moves joints towards their targets, with the same settings as in SuperDex Studio.
	struct Drive {
		bool enabled = true;
		double frequency = 5.0;
		double damping_ratio = 1.0;
		bool effort_limits = true;
		// These aren't driven.
		PackedStringArray passive_joints;
	};

	// One of Superdex's own controllers, which applies forces to joints.
	struct Controller {
		String name;
		String type;
		// Both are JSON.
		String params;
		String init_args;
	};

	struct SensorSettings {
		String name;
		String type;
		String link;
		Transform3D transform;
		String params; // JSON.
		PackedStringArray inputs;
	};

	struct Sensor {
		// Starts with the name of the link.
		String name;
		String type;
		PackedInt32Array shape;
		PackedFloat32Array values;
	};

	// Doesn't change after the robot was created.
	struct Settings {
		// A `SuperdexBotLoader`. That can only be used in .cpp files.
		Ref<RefCounted> loader;
		String name;
		// Without scale, and with SuperDex Studio's axes.
		Transform3D transform;
		real_t scale = 1.0;
		BaseMode base_mode = BASE_MODE_DEFAULT;
		bool gravity = true;
		// One value for each joint. Not scaled.
		PackedFloat64Array pose;
		// `LocalVector` can't move all of these.
		Vector<Controller> controllers;
		// In addition to those that the robot has already.
		Vector<SensorSettings> sensors;
	};

private:
	struct Extension;

	const Settings settings;

	mutable Mutex mutex;
	PackedFloat64Array targets;
	Drive drive;
	bool drive_changed = false;
	HashMap<String, PackedFloat64Array> controller_inputs;
	HashMap<String, Transform3D> controller_poses;
	Vector<Sensor> sensors;

public:
	// The targets are in the same units as what the articulation returns, so they are scaled.
	SuperdexBotSimulation(const Settings &p_settings, const PackedFloat64Array &p_targets, const Drive &p_drive) :
			settings(p_settings), targets(p_targets), drive(p_drive) {}
	SuperdexBotSimulation() = default;

	// Runs on the simulation's thread.
	bool create(mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result);

	void set_targets(const PackedFloat64Array &p_targets);
	void set_drive(const Drive &p_drive);

	void set_controller_input(const String &p_name, const PackedFloat64Array &p_input);
	// For controllers that move a link. The transform is global, with SuperDex Studio's axes for the link.
	void set_controller_pose(const String &p_name, const Transform3D &p_transform);

	Vector<Sensor> get_sensors() const;
};
