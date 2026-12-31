/**************************************************************************/
/*  superdex_prefab.cpp                                                   */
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

#include "superdex_prefab.h"

#include "../misc/superdex_prefab_loader.h"

#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/object/class_db.h"

String SuperdexPrefab::find_root(const String &p_path) {
	String folder = p_path.get_base_dir();
	while (true) {
		if (FileAccess::exists(folder.path_join(".superdex_root"))) {
			return folder;
		}
		const String parent = folder.get_base_dir();
		if (parent == folder || parent.is_empty()) {
			break;
		}
		folder = parent;
	}
	return p_path.begins_with("res://") ? String("res://") : p_path.get_base_dir();
}

// Some files expect that the folder they are in is the root, even if there's a different one.
static bool needs_own_folder(const String &p_path, const String &p_root) {
	const String folder = p_path.get_base_dir();
	mochi::Error error;
	const mochi::prefab::ScenePrefab prefab = mochi::prefab::ShallowLoadFromJsonString(FileAccess::get_file_as_string(p_path).utf8().get_data(), error);
	if (folder == p_root || !error.IsOK()) {
		return false;
	}
	const auto has_all_files = [&](const String &p_folder) {
		HashSet<String> prefabs;
		HashSet<String> models;
		HashSet<String> render_models;
		SuperdexPrefabLoader::get_references(prefab, p_path.trim_prefix(p_folder.path_join("")), prefabs, models, render_models);
		for (const HashSet<String> *paths : { &prefabs, &models }) {
			for (const String &path : *paths) {
				if (!FileAccess::exists(p_folder.path_join(path))) {
					return false;
				}
			}
		}
		return true;
	};
	return !has_all_files(p_root) && has_all_files(folder);
}

Error SuperdexPrefab::load_file(const String &p_path, const String &p_root) {
	String root = p_root.is_empty() ? find_root(p_path) : p_root;
	if (p_root.is_empty() && needs_own_folder(p_path, root)) {
		root = p_path.get_base_dir();
	}
	const String root_prefix = root.ends_with("/") ? root : root + "/";
	ERR_FAIL_COND_V_MSG(!p_path.begins_with(root_prefix), ERR_INVALID_PARAMETER, vformat("'%s' isn't inside the root folder '%s'.", p_path, root));

	Dictionary new_prefabs;
	Dictionary new_models;
	const String new_main_path = p_path.trim_prefix(root_prefix);
	LocalVector<String> queue = { new_main_path };
	HashSet<String> model_paths;
	while (!queue.is_empty()) {
		const String path = queue[queue.size() - 1];
		queue.resize(queue.size() - 1);
		if (new_prefabs.has(path)) {
			continue;
		}
		Error file_error;
		const String json = FileAccess::get_file_as_string(root_prefix + path, &file_error);
		ERR_FAIL_COND_V_MSG(file_error != OK, file_error, vformat("Failed to open '%s', which '%s' needs.", root_prefix + path, p_path));
		mochi::Error error;
		const mochi::prefab::ScenePrefab prefab = mochi::prefab::ShallowLoadFromJsonString(json.utf8().get_data(), error);
		ERR_FAIL_COND_V_MSG(!error.IsOK(), ERR_PARSE_ERROR, vformat("'%s' isn't a valid SuperDex prefab: %s", root_prefix + path, error.GetDescription()));
		new_prefabs[path] = json;

		HashSet<String> prefab_paths;
		HashSet<String> render_models;
		SuperdexPrefabLoader::get_references(prefab, path, prefab_paths, model_paths, render_models);
		for (const String &nested : prefab_paths) {
			queue.push_back(nested);
		}
	}
	for (const String &path : model_paths) {
		Error file_error;
		const PackedByteArray data = FileAccess::get_file_as_bytes(root_prefix + path, &file_error);
		ERR_FAIL_COND_V_MSG(file_error != OK, file_error, vformat("Failed to open '%s', which '%s' needs.", root_prefix + path, p_path));
		new_models[path] = data;
	}

	prefabs = new_prefabs;
	models = new_models;
	main_path = new_main_path;
	root_path = root.begins_with("res://") ? root : String();
	loader.unref();
	emit_changed();
	return OK;
}

Ref<SuperdexPrefabLoader> SuperdexPrefab::get_loader() {
	if (loader.is_null()) {
		loader = Ref<SuperdexPrefabLoader>(memnew(SuperdexPrefabLoader(prefabs.duplicate(), models.duplicate(), main_path)));
	}
	return Ref<SuperdexPrefabLoader>(static_cast<SuperdexPrefabLoader *>(loader.ptr()));
}

PackedStringArray SuperdexPrefab::get_source_files() const {
	PackedStringArray files;
	for (const Dictionary &dictionary : { prefabs, models }) {
		for (const Variant &path : dictionary.keys()) {
			files.push_back(path);
		}
	}
	return files;
}

PackedStringArray SuperdexPrefab::get_actor_paths() {
	PackedStringArray paths;
	LocalVector<SuperdexPrefabLoader::ActorInfo> actors;
	if (!is_empty() && get_loader()->get_actors(actors)) {
		for (const SuperdexPrefabLoader::ActorInfo &actor : actors) {
			paths.push_back(actor.path);
		}
	}
	return paths;
}

void SuperdexPrefab::set_prefabs(const Dictionary &p_prefabs) {
	prefabs = p_prefabs;
	loader.unref();
	emit_changed();
}

void SuperdexPrefab::set_models(const Dictionary &p_models) {
	models = p_models;
	loader.unref();
	emit_changed();
}

void SuperdexPrefab::set_main_path(const String &p_path) {
	main_path = p_path;
	loader.unref();
	emit_changed();
}

void SuperdexPrefab::_bind_methods() {
	ClassDB::bind_method(D_METHOD("load_file", "path", "root"), &SuperdexPrefab::load_file, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("is_empty"), &SuperdexPrefab::is_empty);
	ClassDB::bind_method(D_METHOD("get_actor_paths"), &SuperdexPrefab::get_actor_paths);

	ClassDB::bind_method(D_METHOD("_set_prefabs", "prefabs"), &SuperdexPrefab::set_prefabs);
	ClassDB::bind_method(D_METHOD("_get_prefabs"), &SuperdexPrefab::get_prefabs);
	ClassDB::bind_method(D_METHOD("_set_models", "models"), &SuperdexPrefab::set_models);
	ClassDB::bind_method(D_METHOD("_get_models"), &SuperdexPrefab::get_models);
	ClassDB::bind_method(D_METHOD("_set_main_path", "path"), &SuperdexPrefab::set_main_path);
	ClassDB::bind_method(D_METHOD("_get_main_path"), &SuperdexPrefab::get_main_path);
	ClassDB::bind_method(D_METHOD("_set_root_path", "path"), &SuperdexPrefab::set_root_path);
	ClassDB::bind_method(D_METHOD("_get_root_path"), &SuperdexPrefab::get_root_path);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "root_path", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_root_path", "_get_root_path");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "main_path", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_main_path", "_get_main_path");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "prefabs", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_prefabs", "_get_prefabs");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "models", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_models", "_get_models");
}
