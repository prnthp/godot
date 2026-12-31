/**************************************************************************/
/*  resource_importer_superdex_scene.cpp                                  */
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

#include "resource_importer_superdex_scene.h"

#include "../misc/superdex_bot_loader.h"
#include "../nodes/superdex_bot_3d.h"

#include "core/config/project_settings.h"
#include "core/io/file_access.h"
#include "core/io/json.h"
#include "core/io/resource_saver.h"
#include "scene/resources/packed_scene.h"

#include "modules/superdex_physics/editor/resource_importer_superdex_prefab.h"
#include "modules/superdex_physics/misc/superdex_conversions.h"
#include "modules/superdex_physics/nodes/superdex_prefab_3d.h"

using namespace superdex::robotics;

static String to_godot_string(std::string_view p_string) {
	return String::utf8(p_string.data(), p_string.size());
}

// Settings are JSON or the path of a file with JSON in it.
static Dictionary load_settings(const mochi::DynamicString &p_settings, PackedStringArray &r_files) {
	String text = to_godot_string(p_settings).strip_edges();
	if (!text.is_empty() && !text.begins_with("{")) {
		const String path = text.simplify_path();
		text = FileAccess::get_file_as_string(path);
		ERR_FAIL_COND_V_MSG(text.is_empty(), Dictionary(), vformat("Failed to open '%s'.", path));
		r_files.push_back(path);
	}
	const Variant settings = text.is_empty() ? Variant() : JSON::parse_string(text);
	return settings.get_type() == Variant::DICTIONARY ? (Dictionary)settings : Dictionary();
}

static TypedArray<SuperdexBotController> load_controllers(const BotEntry &p_entry, const String &p_path, PackedStringArray &r_files) {
	TypedArray<SuperdexBotController> controllers;
	PackedStringArray skipped;
	for (const ControllerEntry &entry : p_entry.controllers) {
		const String type = to_godot_string(entry.type);
		if (type != "BASIC_JSC_PD" && type != "BASIC_OSC_PD" && type != "MOCHI_ARTICULATED_POSE") {
			skipped.push_back(vformat("%s (%s)", to_godot_string(entry.name), type));
			continue;
		}
		Ref<SuperdexBotController> controller;
		controller.instantiate();
		controller->set_controller_name(to_godot_string(entry.name));
		controller->set_type(type);
		controller->set_parameters(load_settings(entry.params, r_files));
		controller->set_init_arguments(load_settings(entry.initArgs, r_files));
		controllers.push_back(controller);
	}
	if (!skipped.is_empty()) {
		WARN_PRINT(vformat("'%s' has controllers for the robot '%s' that Godot doesn't support, so its joints use the normal drive instead: %s.", p_path, to_godot_string(p_entry.name), String(", ").join(skipped)));
	}
	return controllers;
}

// Only the direction of gravity tells which axis is up.
static bool is_y_up(const String &p_prefab) {
	const Variant content = JSON::parse_string(FileAccess::get_file_as_string(p_prefab));
	const Dictionary prefab = content.get_type() == Variant::DICTIONARY ? (Dictionary)content : Dictionary();
	const Variant settings = prefab.get("scene", Variant());
	const Variant gravity = settings.get_type() == Variant::DICTIONARY ? ((Dictionary)settings).get("gravity", Variant()) : Variant();
	if (gravity.get_type() != Variant::ARRAY || ((Array)gravity).size() != 3) {
		return false;
	}
	const Array vector = gravity;
	return (double)vector[1] < -Math::abs((double)vector[2]);
}

Node3D *ResourceImporterSuperdexScene::load_scene(const String &p_path, bool p_all_bots, bool p_apply_settings, PackedStringArray &r_files) {
	const String absolute_path = ProjectSettings::get_singleton()->globalize_path(p_path).simplify_path();
	ERR_FAIL_COND_V_MSG(!FileAccess::exists(absolute_path), nullptr, vformat("Failed to find '%s'.", p_path));
	mochi::Error error;
	const BotScenePrefab source = LoadBotScenePrefabFromFile(std::string_view(absolute_path.utf8().get_data()), error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), nullptr, vformat("'%s' isn't a valid SuperDex scene: %s", p_path, error.GetDescription()));

	Node3D *root = memnew(Node3D);
	root->set_name(p_path.get_file().get_slicec('.', 0).to_pascal_case().validate_node_name());

	// Nodes for prefabs and robots expect that Z is up, as in most scenes.
	const Transform3D studio_to_godot = SuperdexActorGroup3D::get_studio_to_godot();
	Transform3D scene_to_godot = studio_to_godot;
	if (!source.scene.baseScene.empty()) {
		Ref<SuperdexPrefab> prefab;
		prefab.instantiate();
		const String path = ProjectSettings::get_singleton()->localize_path(to_godot_string(source.scene.baseScene).simplify_path());
		if (prefab->load_file(path) != OK) {
			memdelete(root);
			return nullptr;
		}
		for (const String &file : prefab->get_source_files()) {
			r_files.push_back(prefab->get_root_path().path_join(file));
		}
		if (is_y_up(path)) {
			scene_to_godot = Transform3D();
		}
		SuperdexPrefab3D *node = memnew(SuperdexPrefab3D);
		node->set_name("Surroundings");
		node->set_prefab(prefab);
		node->set_transform(scene_to_godot * studio_to_godot.affine_inverse());
		node->set_apply_scene_settings(p_apply_settings);
		root->add_child(node);
		node->set_owner(root);
		node->create_actor_nodes(root);
	}

	// Only one robot can be in each slot at a time.
	HashSet<String> skipped_bots;
	if (!p_all_bots) {
		HashSet<String> used_bots;
		for (const SlotEntry &slot : source.slots) {
			if (!slot.controlledBots.empty()) {
				used_bots.insert(to_godot_string(slot.controlledBots[0]));
			}
			for (const mochi::DynamicString &bot : slot.controlledBots) {
				skipped_bots.insert(to_godot_string(bot));
			}
		}
		for (const String &bot : used_bots) {
			skipped_bots.erase(bot);
		}
	}

	HashMap<String, Ref<SuperdexBot>> bots;
	Vector<Transform3D> transforms;
	for (const BotEntry &entry : source.bots) {
		const String name = to_godot_string(entry.name);
		if (skipped_bots.has(name)) {
			continue;
		}
		const Transform3D transform = scene_to_godot * to_godot(entry.parentFromBot);
		if (!p_all_bots) {
			bool occupied = false;
			for (const Transform3D &other : transforms) {
				occupied = occupied || other.is_equal_approx(transform);
			}
			if (occupied) {
				WARN_PRINT(vformat("The robot '%s' of '%s' isn't imported, because it's in the same place as another one. Turn on 'All Robots' in the import settings to choose between them.", name, p_path));
				continue;
			}
			transforms.push_back(transform);
		}
		const String path = ProjectSettings::get_singleton()->localize_path(to_godot_string(entry.path).simplify_path());
		Ref<SuperdexBot> &bot = bots[path];
		if (bot.is_null()) {
			bot.instantiate();
			if (bot->load_file(path) != OK) {
				memdelete(root);
				return nullptr;
			}
			for (const String &file : bot->get_source_files()) {
				r_files.push_back(file);
			}
		}

		SuperdexBot3D *node = memnew(SuperdexBot3D);
		node->set_name(name.validate_node_name());
		node->set_bot(bot);
		// The scene replaces the transform of the robot's file, which the node still applies.
		const Transform3D bot_root = to_godot(bot->get_loader()->get_prefab().worldFromRoot);
		node->set_transform((transform * bot_root.affine_inverse() * studio_to_godot.affine_inverse()).orthonormalized());
		node->set_gravity_enabled(entry.hasGravity);
		PackedFloat64Array pose;
		for (mochi::real position : entry.initialPose) {
			pose.push_back(position);
		}
		node->set_initial_pose(pose);
		node->set_controllers(load_controllers(entry, p_path, r_files));
		root->add_child(node);
		node->set_owner(root);
		node->create_actor_nodes(root);
	}

	if (!source.sensors.empty()) {
		WARN_PRINT(vformat("'%s' has sensors that don't belong to a robot, which Godot doesn't support.", p_path));
	}
	if (!source.scene.spawnablePrefabs.empty()) {
		// The project decides what to do with these.
		Dictionary spawnable;
		for (const PrefabEntry &entry : source.scene.spawnablePrefabs) {
			spawnable[to_godot_string(entry.name)] = ProjectSettings::get_singleton()->localize_path(to_godot_string(entry.path).simplify_path());
		}
		root->set_meta("spawnable_prefabs", spawnable);
	}
	return root;
}

void ResourceImporterSuperdexScene::get_import_options(const String &p_path, List<ImportOption> *r_options, int p_preset) const {
	r_options->push_back(ImportOption(PropertyInfo(Variant::BOOL, "all_robots"), false));
	r_options->push_back(ImportOption(PropertyInfo(Variant::BOOL, "apply_scene_settings"), true));
}

Error ResourceImporterSuperdexScene::import(ResourceUID::ID p_source_id, const String &p_source_file, const String &p_save_path, const HashMap<StringName, Variant> &p_options, List<String> *r_platform_variants, List<String> *r_gen_files, Variant *r_metadata) {
	PackedStringArray files;
	Node3D *root = load_scene(p_source_file, p_options["all_robots"], p_options["apply_scene_settings"], files);
	if (root == nullptr) {
		return ERR_PARSE_ERROR;
	}
	Ref<PackedScene> scene;
	scene.instantiate();
	const Error error = scene->pack(root);
	memdelete(root);
	ERR_FAIL_COND_V(error != OK, error);

	if (r_metadata != nullptr) {
		*r_metadata = ResourceImporterSuperdexPrefab::make_dependency_metadata(files, p_source_file);
	}
	return ResourceSaver::save(scene, p_save_path + ".scn", ResourceSaver::FLAG_COMPRESS);
}

bool ResourceImporterSuperdexScene::are_import_settings_valid(const String &p_path, const Dictionary &p_meta) const {
	return ResourceImporterSuperdexPrefab::are_dependencies_valid(p_meta);
}
