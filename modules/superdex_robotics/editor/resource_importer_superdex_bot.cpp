/**************************************************************************/
/*  resource_importer_superdex_bot.cpp                                    */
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

#include "resource_importer_superdex_bot.h"

#include "../nodes/superdex_bot_3d.h"

#include "core/io/resource_saver.h"
#include "scene/resources/packed_scene.h"

void ResourceImporterSuperdexBot::get_import_options(const String &p_path, List<ImportOption> *r_options, int p_preset) const {
	r_options->push_back(ImportOption(PropertyInfo(Variant::INT, "base_mode", PROPERTY_HINT_ENUM, "Default,Fixed,Free"), 0));
}

Error ResourceImporterSuperdexBot::import(ResourceUID::ID p_source_id, const String &p_source_file, const String &p_save_path, const HashMap<StringName, Variant> &p_options, List<String> *r_platform_variants, List<String> *r_gen_files, Variant *r_metadata) {
	Ref<SuperdexBot> bot;
	bot.instantiate();
	Error error = bot->load_file(p_source_file);
	if (error != OK) {
		return error;
	}

	SuperdexBot3D *root = memnew(SuperdexBot3D);
	root->set_name(p_source_file.get_file().get_basename().to_pascal_case().validate_node_name());
	root->set_bot(bot);
	root->set_base_mode((SuperdexBot3D::BaseMode)(int)p_options["base_mode"]);
	root->create_actor_nodes(root);
	Ref<PackedScene> scene;
	scene.instantiate();
	error = scene->pack(root);
	memdelete(root);
	ERR_FAIL_COND_V(error != OK, error);

	if (r_metadata != nullptr) {
		*r_metadata = ResourceImporterSuperdexPrefab::make_dependency_metadata(bot->get_source_files(), p_source_file);
	}
	return ResourceSaver::save(scene, p_save_path + ".scn", ResourceSaver::FLAG_COMPRESS);
}
