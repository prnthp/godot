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

#include "nodes/superdex_articulation_3d.h"
#include "nodes/superdex_attachment_3d.h"
#include "nodes/superdex_debugger_3d.h"
#include "nodes/superdex_deformable_3d.h"
#include "nodes/superdex_deformable_body_3d.h"
#include "nodes/superdex_prefab_3d.h"
#include "nodes/superdex_skin_3d.h"
#include "resources/superdex_model.h"
#include "resources/superdex_prefab.h"
#include "resources/superdex_sdf_shape_3d.h"
#include "superdex_physics_server_3d.h"
#include "superdex_project_settings.h"

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "servers/physics_3d/physics_server_3d_manager.h"
#include "servers/physics_3d/physics_server_3d_wrap_mt.h"

#ifdef TOOLS_ENABLED
#include "editor/editor_node.h"
#include "editor/file_system/editor_file_system.h"
#include "editor/resource_importer_superdex_model.h"
#include "editor/resource_importer_superdex_prefab.h"
#include "editor/superdex_sdf_bake_plugin.h"

static void initialize_editor() {
	Ref<ResourceImporterSuperdexModel> model_importer;
	model_importer.instantiate();
	ResourceFormatImporter::get_singleton()->add_importer(model_importer);

	Ref<ResourceImporterSuperdexPrefab> prefab_importer;
	prefab_importer.instantiate();
	ResourceFormatImporter::get_singleton()->add_importer(prefab_importer);
	EditorFileSystem::get_singleton()->connect("resources_reimported", callable_mp_static(&ResourceImporterSuperdexPrefab::handle_reimported_files));
}
#endif

static PhysicsServer3D *create_superdex_physics_server() {
#ifdef THREADS_ENABLED
	bool run_on_separate_thread = GLOBAL_GET("physics/3d/run_on_separate_thread");
#else
	bool run_on_separate_thread = false;
#endif

	return memnew(PhysicsServer3DWrapMT(memnew(SuperdexPhysicsServer3D(run_on_separate_thread)), run_on_separate_thread));
}

void initialize_superdex_physics_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SERVERS) {
		PhysicsServer3DManager::get_singleton()->register_server(SuperdexPhysicsServer3D::SERVER_NAME, callable_mp_static(&create_superdex_physics_server));
		SuperdexProjectSettings::register_settings();
	}
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
		// These also work with other physics engines, so that a project can switch between them.
		GDREGISTER_CLASS(SuperdexModel);
		GDREGISTER_CLASS(SuperdexSDFShape3D);
		GDREGISTER_CLASS(SuperdexPrefab);
		GDREGISTER_CLASS(SuperdexActor3D);
		GDREGISTER_CLASS(SuperdexArticulation3D);
		GDREGISTER_CLASS(SuperdexDeformable3D);
		GDREGISTER_ABSTRACT_CLASS(SuperdexDeformableBody3D);
		GDREGISTER_CLASS(SuperdexShell3D);
		GDREGISTER_CLASS(SuperdexRod3D);
		GDREGISTER_CLASS(SuperdexSoft3D);
		GDREGISTER_CLASS(SuperdexAttachment3D);
		GDREGISTER_CLASS(SuperdexSkin3D);
		GDREGISTER_CLASS(SuperdexDebugger3D);
		GDREGISTER_ABSTRACT_CLASS(SuperdexActorGroup3D);
		GDREGISTER_CLASS(SuperdexPrefab3D);
	}
#ifdef TOOLS_ENABLED
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		GDREGISTER_CLASS(ResourceImporterSuperdexModel);
		GDREGISTER_CLASS(ResourceImporterSuperdexPrefab);
		EditorNode::add_init_callback(initialize_editor);
		EditorPlugins::add_by_type<SuperdexSDFBakePlugin>();
	}
#endif
}

void uninitialize_superdex_physics_module(ModuleInitializationLevel p_level) {
}
