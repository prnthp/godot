/**************************************************************************/
/*  superdex_project_settings.cpp                                         */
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

#include "superdex_project_settings.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"

void SuperdexProjectSettings::register_settings() {
	GLOBAL_DEF(PropertyInfo(Variant::BOOL, "physics/superdex_physics_3d/simulation/async_stepping"), true);
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/superdex_physics_3d/simulation/substeps", PROPERTY_HINT_RANGE, "1,32,or_greater"), 1);
	// The order must match `mochi::IntegrationMethod`.
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/superdex_physics_3d/simulation/integration_method", PROPERTY_HINT_ENUM, "Backward Euler,BDF2,BDF3,DIRK22"), 0);
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/superdex_physics_3d/simulation/max_solver_iterations", PROPERTY_HINT_RANGE, "1,50,or_greater"), 4);
	GLOBAL_DEF_RST(PropertyInfo(Variant::BOOL, "physics/superdex_physics_3d/debugger/enabled"), false);
	GLOBAL_DEF_RST(PropertyInfo(Variant::INT, "physics/superdex_physics_3d/debugger/port", PROPERTY_HINT_RANGE, "1024,65535"), 7333);
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/superdex_physics_3d/joints/world_node", PROPERTY_HINT_ENUM, "Node A,Node B"), JOINT_WORLD_NODE_A);

	read_settings();
	ProjectSettings::get_singleton()->connect("settings_changed", callable_mp_static(&SuperdexProjectSettings::read_settings));
}

void SuperdexProjectSettings::read_settings() {
	// Movies aren't recorded in real time, so there's no reason not to wait.
	const bool recording = !Engine::get_singleton()->get_write_movie_path().is_empty();

	async_stepping = !recording && (bool)GLOBAL_GET("physics/superdex_physics_3d/simulation/async_stepping");
	debugger_enabled = GLOBAL_GET("physics/superdex_physics_3d/debugger/enabled");
	debugger_port = CLAMP((int)GLOBAL_GET("physics/superdex_physics_3d/debugger/port"), 1024, 65535);
	integration_method = CLAMP((int)GLOBAL_GET("physics/superdex_physics_3d/simulation/integration_method"), 0, 3);
	joint_world_node = GLOBAL_GET("physics/superdex_physics_3d/joints/world_node");
	max_solver_iterations = MAX(1, (int)GLOBAL_GET("physics/superdex_physics_3d/simulation/max_solver_iterations"));
	substeps = MAX(1, (int)GLOBAL_GET("physics/superdex_physics_3d/simulation/substeps"));
}
