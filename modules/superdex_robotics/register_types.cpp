/**************************************************************************/
/*  register_types.cpp                                                    */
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

#include "register_types.h"

#include "nodes/superdex_bot_3d.h"
#include "nodes/superdex_bot_ik_3d.h"
#include "nodes/superdex_ik_goal_3d.h"
#include "resources/superdex_bot.h"
#include "resources/superdex_bot_controller.h"
#include "resources/superdex_bot_sensor.h"

#include "core/object/callable_mp.h"
#include "core/object/class_db.h"

#ifdef TOOLS_ENABLED
#include "editor/editor_node.h"
#include "editor/file_system/editor_file_system.h"
#include "editor/resource_importer_superdex_bot.h"
#include "editor/resource_importer_superdex_controller.h"
#include "editor/resource_importer_superdex_scene.h"

static void initialize_editor() {
	Ref<ResourceImporterSuperdexBot> bot_importer;
	bot_importer.instantiate();
	ResourceFormatImporter::get_singleton()->add_importer(bot_importer);

	Ref<ResourceImporterSuperdexController> controller_importer;
	controller_importer.instantiate();
	ResourceFormatImporter::get_singleton()->add_importer(controller_importer);

	Ref<ResourceImporterSuperdexScene> scene_importer;
	scene_importer.instantiate();
	ResourceFormatImporter::get_singleton()->add_importer(scene_importer);
}
#endif

void initialize_superdex_robotics_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
		GDREGISTER_CLASS(SuperdexBot);
		GDREGISTER_CLASS(SuperdexBotController);
		GDREGISTER_CLASS(SuperdexBotSensor);
		GDREGISTER_CLASS(SuperdexBot3D);
		GDREGISTER_CLASS(SuperdexBotIK3D);
		GDREGISTER_CLASS(SuperdexIKGoal3D);
	}
#ifdef TOOLS_ENABLED
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		GDREGISTER_CLASS(ResourceImporterSuperdexBot);
		GDREGISTER_CLASS(ResourceImporterSuperdexController);
		GDREGISTER_CLASS(ResourceImporterSuperdexScene);
		EditorNode::add_init_callback(initialize_editor);
	}
#endif
}

void uninitialize_superdex_robotics_module(ModuleInitializationLevel p_level) {
}
