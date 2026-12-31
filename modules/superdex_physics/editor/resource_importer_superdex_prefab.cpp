/**************************************************************************/
/*  resource_importer_superdex_prefab.cpp                                 */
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

#include "resource_importer_superdex_prefab.h"

#include "../nodes/superdex_prefab_3d.h"

#include "core/io/file_access.h"
#include "core/io/resource_saver.h"
#include "core/object/callable_mp.h"
#include "editor/file_system/editor_file_system.h"
#include "scene/resources/packed_scene.h"

void ResourceImporterSuperdexPrefab::get_recognized_extensions(List<String> *p_extensions) const {
	p_extensions->push_back("mochi_prefab");
	p_extensions->push_back("superdex_prefab");
}

void ResourceImporterSuperdexPrefab::get_import_options(const String &p_path, List<ImportOption> *r_options, int p_preset) const {
	r_options->push_back(ImportOption(PropertyInfo(Variant::STRING, "root_folder", PROPERTY_HINT_DIR), ""));
	r_options->push_back(ImportOption(PropertyInfo(Variant::BOOL, "apply_scene_settings"), false));
}

Error ResourceImporterSuperdexPrefab::import(ResourceUID::ID p_source_id, const String &p_source_file, const String &p_save_path, const HashMap<StringName, Variant> &p_options, List<String> *r_platform_variants, List<String> *r_gen_files, Variant *r_metadata) {
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	Error error = prefab->load_file(p_source_file, p_options["root_folder"]);
	if (error != OK) {
		return error;
	}

	SuperdexPrefab3D *root = memnew(SuperdexPrefab3D);
	root->set_name(p_source_file.get_file().get_slicec('.', 0).to_pascal_case().validate_node_name());
	root->set_prefab(prefab);
	root->set_apply_scene_settings(p_options["apply_scene_settings"]);
	root->create_actor_nodes(root);
	Ref<PackedScene> scene;
	scene.instantiate();
	error = scene->pack(root);
	memdelete(root);
	ERR_FAIL_COND_V(error != OK, error);

	if (r_metadata != nullptr) {
		PackedStringArray files;
		for (const String &file : prefab->get_source_files()) {
			files.push_back(prefab->get_root_path().path_join(file));
		}
		*r_metadata = make_dependency_metadata(files, p_source_file);
	}
	return ResourceSaver::save(scene, p_save_path + ".scn", ResourceSaver::FLAG_COMPRESS);
}

Dictionary ResourceImporterSuperdexPrefab::make_dependency_metadata(const PackedStringArray &p_files, const String &p_source_file) {
	Dictionary dependencies;
	for (const String &path : p_files) {
		if (path != p_source_file) {
			Array state;
			state.push_back(FileAccess::get_modified_time(path));
			state.push_back(FileAccess::get_md5(path));
			dependencies[path] = state;
		}
	}
	Dictionary metadata;
	metadata["dependencies"] = dependencies;
	return metadata;
}

bool ResourceImporterSuperdexPrefab::are_dependencies_valid(const Dictionary &p_metadata) {
	const Dictionary dependencies = p_metadata.get("dependencies", Dictionary());
	for (const KeyValue<Variant, Variant> &E : dependencies) {
		const String path = E.key;
		const Array state = E.value;
		if (!FileAccess::exists(path) || state.size() != 2) {
			return false;
		}
		// Version control changes the time of files without changing the contents.
		if (FileAccess::get_modified_time(path) != (uint64_t)state[0] && FileAccess::get_md5(path) != (String)state[1]) {
			return false;
		}
	}
	return true;
}

// Files that can use others, including those of the robotics module.
static bool has_dependencies(const String &p_path) {
	const String extension = p_path.get_extension();
	return extension == "mochi_prefab" || extension == "superdex_prefab" || extension == "superdex_bot" || extension == "superdex_scene";
}

static void find_outdated_prefabs(EditorFileSystemDirectory *p_directory, Vector<String> &r_files) {
	for (int i = 0; i < p_directory->get_subdir_count(); i++) {
		find_outdated_prefabs(p_directory->get_subdir(i), r_files);
	}
	for (int i = 0; i < p_directory->get_file_count(); i++) {
		const String path = p_directory->get_file_path(i);
		if (has_dependencies(path) && FileAccess::exists(path + ".import") && !ResourceFormatImporter::get_singleton()->are_import_settings_valid(path)) {
			r_files.push_back(path);
		}
	}
}

static void reimport_outdated_prefabs() {
	// Importing them ends up here again, because other prefabs can use them. Those that failed are still
	// outdated then, so each file only gets one attempt.
	static HashSet<String> attempted;
	Vector<String> outdated;
	find_outdated_prefabs(EditorFileSystem::get_singleton()->get_filesystem(), outdated);
	Vector<String> files;
	for (const String &path : outdated) {
		if (!attempted.has(path)) {
			attempted.insert(path);
			files.push_back(path);
		}
	}
	if (files.is_empty()) {
		attempted.clear();
	} else {
		EditorFileSystem::get_singleton()->reimport_files(files);
	}
}

void ResourceImporterSuperdexPrefab::handle_reimported_files(const PackedStringArray &p_files) {
	for (const String &file : p_files) {
		if (file.get_extension() == "h5" || has_dependencies(file)) {
			callable_mp_static(&reimport_outdated_prefabs).call_deferred();
			return;
		}
	}
}
