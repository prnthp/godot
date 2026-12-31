/**************************************************************************/
/*  superdex_bot_loader.cpp                                               */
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

#include "superdex_bot_loader.h"

#include "core/config/project_settings.h"
#include "core/io/file_access.h"

#include "modules/superdex_physics/misc/superdex_conversions.h"
#include "modules/superdex_physics/misc/superdex_prefab_loader.h"
#include "modules/superdex_physics/resources/superdex_prefab.h"

#include <mochi_physics/utils/mochi_model_utils.h>

using namespace superdex::robotics;

static String to_godot_string(std::string_view p_string) {
	return String::utf8(p_string.data(), p_string.size());
}

static mochi::DynamicString to_superdex_string(const String &p_string) {
	return mochi::DynamicString(p_string.utf8().get_data());
}

/* Importing */

// Superdex's own loader, which knows how paths in robots work and how to put robots together.
struct RecordingLoader : public FileBotLoader {
	mutable HashSet<String> files;

	virtual BotPrefab LoadBotPrefab(std::string_view p_path, mochi::Error &r_error) const override {
		files.insert(to_godot_string(p_path));
		return FileBotLoader::LoadBotPrefab(p_path, r_error);
	}
	virtual ModBotPrefab LoadModBotPrefab(std::string_view p_path, mochi::Error &r_error) const override {
		files.insert(to_godot_string(p_path));
		return FileBotLoader::LoadModBotPrefab(p_path, r_error);
	}
};

Error SuperdexBotLoader::import_file(const String &p_path, ImportedBot &r_bot) {
	const String absolute_path = ProjectSettings::get_singleton()->globalize_path(p_path).simplify_path();
	ERR_FAIL_COND_V_MSG(!FileAccess::exists(absolute_path), ERR_FILE_NOT_FOUND, vformat("Failed to find '%s'.", p_path));
	const String root = SuperdexPrefab::find_root(p_path);
	const String absolute_root = ProjectSettings::get_singleton()->globalize_path(root).simplify_path();
	const String root_prefix = absolute_root.ends_with("/") ? absolute_root : absolute_root + "/";

	const String project_prefix = ProjectSettings::get_singleton()->globalize_path("res://").trim_suffix("/") + "/";

	mochi::Error error;
	RecordingLoader loader;
	BotPrefab bot = superdex::robotics::LoadBotPrefab(std::string_view(absolute_path.utf8().get_data()), loader, true, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), ERR_PARSE_ERROR, vformat("'%s' isn't a valid SuperDex robot: %s", p_path, error.GetDescription()));

	HashSet<String> files(loader.files);
	const auto shorten = [&](const String &p_file) {
		// The result is also used on other computers, so there must not be absolute paths in it.
		return p_file.begins_with(root_prefix) ? p_file.trim_prefix(root_prefix) : "external/" + p_file.md5_text().left(8) + "_" + p_file.get_file();
	};
	Error result = OK;
	const auto add_model = [&](mochi::DynamicString &r_file) {
		if (r_file.empty()) {
			return;
		}
		const String file = to_godot_string(r_file).simplify_path();
		const String path = shorten(file);
		if (!r_bot.models.has(path)) {
			Error file_error;
			const PackedByteArray data = FileAccess::get_file_as_bytes(file, &file_error);
			if (file_error != OK) {
				ERR_PRINT(vformat("Failed to open '%s', which '%s' needs.", file, p_path));
				result = file_error;
				return;
			}
			r_bot.models[path] = data;
			files.insert(file);
		}
		r_file = to_superdex_string(path);
	};
	const auto add_render_model = [&](mochi::DynamicString &r_file) {
		if (!r_file.empty()) {
			// Only the path is kept, since Godot imports these. They can be in another folder with assets.
			const String file = to_godot_string(r_file).simplify_path();
			r_file = to_superdex_string(file.begins_with(project_prefix) && root_prefix.begins_with(project_prefix) ? root_prefix.path_to_file(file) : shorten(file));
		}
	};
	// Settings can be in a file of their own. Returns false if they can't be used without other files.
	const auto add_params = [&](mochi::DynamicString &r_params) {
		if (r_params.empty() || to_godot_string(r_params).strip_edges().begins_with("{")) {
			return true;
		}
		const String file = to_godot_string(r_params).simplify_path();
		const String text = FileAccess::get_file_as_string(file);
		if (text.is_empty() || !text.strip_edges().begins_with("{")) {
			return false;
		}
		files.insert(file);
		r_params = to_superdex_string(text.strip_edges());
		return true;
	};

	for (BotLinkPrefab &link : bot.links) {
		add_model(link.shapeFile);
		add_render_model(link.renderModelFile);
		for (size_t i = 0; i < link.sensors.size();) {
			BotSensorPrefab &sensor = link.sensors[i];
			// The first type refers to more files from its settings, and the second one needs its own renderer. One
			// sensor that doesn't work would disable the others too.
			if (sensor.type == "SENSOR_SEED_V1_MLP" || sensor.type == "SENSOR_CAMERA" || !add_params(sensor.params)) {
				WARN_PRINT(vformat("The sensor '%s' of '%s' can't be imported.", to_godot_string(sensor.name), p_path));
				link.sensors.erase(link.sensors.begin() + i);
			} else {
				i++;
			}
		}
		for (BotActuatorPrefab &actuator : link.actuators) {
			add_params(actuator.params);
		}
	}
	if (bot.skin.has_value()) {
		add_model(bot.skin->shapeFile);
		add_render_model(bot.skin->renderModelFile);
	}
	for (mochi::prefab::NestedSoftActorPrefab &soft : bot.nestedSoftActors) {
		add_model(soft.shapeFile);
		add_render_model(soft.renderModelFile);
	}
	if (result != OK) {
		return result;
	}

	const mochi::DynamicString json = WriteToJsonString(bot, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), ERR_BUG, vformat("Failed to convert '%s': %s", p_path, error.GetDescription()));
	r_bot.json = to_godot_string(json);
	r_bot.root_path = root.begins_with("res://") ? root : String();
	for (const String &file : files) {
		r_bot.source_files.push_back(ProjectSettings::get_singleton()->localize_path(file));
	}
	return OK;
}

/* Loading */

SuperdexBotLoader::SuperdexBotLoader(const String &p_json, const Dictionary &p_models) :
		models(p_models) {
	mochi::Error error;
	prefab = ReadFromJsonString(std::string_view(p_json.utf8().get_data()), error);
	ERR_FAIL_COND_MSG(!error.IsOK(), vformat("Failed to read a Superdex robot: %s", error.GetDescription()));
	valid = true;
}

SuperdexBotLoader::~SuperdexBotLoader() {
	unregister_shapes();
}

void SuperdexBotLoader::release_shapes() {
	shapes.clear();
}

String SuperdexBotLoader::get_name() const {
	return to_godot_string(prefab.name);
}

PackedStringArray SuperdexBotLoader::get_link_names() const {
	PackedStringArray names;
	for (const BotLinkPrefab &link : prefab.links) {
		names.push_back(to_godot_string(link.name));
	}
	return names;
}

PackedStringArray SuperdexBotLoader::get_joint_names() const {
	PackedStringArray names;
	for (int joint : prefab._dofIndices) {
		names.push_back(to_godot_string(prefab.joints[joint].name));
	}
	return names;
}

PackedFloat64Array SuperdexBotLoader::get_default_pose() const {
	PackedFloat64Array pose;
	pose.resize_initialized(prefab._numDofs);
	for (int i = 0; i < MIN(prefab._numDofs, (int)prefab.defaultPose.size()); i++) {
		pose.write[i] = prefab.defaultPose[i];
	}
	return pose;
}

PackedFloat64Array SuperdexBotLoader::get_scaled_pose(const PackedFloat64Array &p_pose, real_t p_scale) const {
	PackedFloat64Array pose = p_pose.size() == prefab._numDofs ? p_pose : get_default_pose();
	for (int i = 0; i < pose.size(); i++) {
		if (prefab.joints[prefab._dofIndices[i]].type == mochi::ArticulatedJointType::Prismatic) {
			pose.write[i] *= p_scale * prefab.scale;
		}
	}
	return pose;
}

Transform3D SuperdexBotLoader::get_rest_transform(const BotPrefab &p_prefab, int p_link) {
	Transform3D transform = to_godot(p_prefab.links[0]._rootFromLink).affine_inverse() * to_godot(p_prefab.links[p_link]._rootFromLink);
	transform.origin *= p_prefab.scale;
	return transform;
}

bool SuperdexBotLoader::get_layout(const PackedFloat64Array &p_pose, LocalVector<SuperdexActorLayout> &r_actors) const {
	if (!valid) {
		return false;
	}
	mochi::prefab::ArticulatedActorPrefab articulated;
	articulated.name = to_superdex_string(get_layout_name());
	articulated.rotation = prefab.worldFromRoot.GetRotation();
	articulated.translation = prefab.worldFromRoot.GetTranslation();
	articulated.scale = prefab.scale;
	for (const BotLinkPrefab &link : prefab.links) {
		articulated.links.push_back(link);
	}
	for (const BotJointPrefab &joint : prefab.joints) {
		articulated.joints.push_back(joint);
	}
	SuperdexPrefabLoader::get_articulated_layout(articulated, String(), r_actors);

	const PackedFloat64Array pose = p_pose.size() == prefab._numDofs ? p_pose : get_default_pose();
	mochi::DynamicArray<mochi::real> values;
	for (double value : pose) {
		values.push_back((mochi::real)value);
	}
	mochi::Error error;
	mochi::DynamicArray<mochi::TransformRT> link_transforms;
	ComputeLinkTransformsFromPose(prefab, values, link_transforms, LinkTransformSpace::RootFromParent, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to pose a Superdex robot: %s", error.GetDescription()));
	const Transform3D root = r_actors[1].transform;
	for (size_t i = 0; i < link_transforms.size(); i++) {
		Transform3D transform = to_godot(link_transforms[i]);
		transform.origin *= prefab.scale;
		r_actors[i + 1].transform = root * transform;
	}

	if (prefab.skin.has_value()) {
		mochi::DynamicArray<mochi::DynamicString> names;
		PackedStringArray link_paths;
		LocalVector<Transform3D> rest_transforms;
		for (size_t i = 0; i < prefab.links.size(); i++) {
			names.push_back(prefab.links[i].name);
			link_paths.push_back(r_actors[i + 1].path);
			rest_transforms.push_back(to_godot(prefab.links[i]._rootFromLink));
		}
		LocalVector<int> bones;
		for (int link : ComputeSkinBoneLinkIndices(prefab, mochi::MakeConstSpan(names))) {
			bones.push_back(link);
		}
		SuperdexPrefabLoader::set_skin(*prefab.skin, String(), link_paths, rest_transforms, bones, r_actors[0]);
	}

	HashSet<String> paths;
	for (const mochi::prefab::NestedSoftActorPrefab &soft : prefab.nestedSoftActors) {
		SuperdexActorLayout actor;
		actor.type = SuperdexActorGroup::ACTOR_SOFT;
		const String path = r_actors[0].path + "/" + (soft.name.empty() ? String("soft") : to_godot_string(soft.name));
		actor.path = path;
		for (int i = 2; paths.has(actor.path); i++) {
			actor.path = path + "_" + itos(i);
		}
		paths.insert(actor.path);
		// The vertices are relative to the first link, for a pose of zero.
		const int link = MAX(0, soft.link.empty() ? 0 : FindLinkIndexByName(prefab, std::string_view(soft.link)));
		actor.transform = r_actors[link + 1].transform * get_rest_transform(prefab, link).affine_inverse();
		actor.scale = prefab.scale;
		actor.shape = to_godot_string(soft.shapeFile);
		const mochi::prefab::ModelPlacement placement = mochi::prefab::GetShapePlacement(soft, 1);
		actor.shape_transform = to_godot(placement.transform).scaled_local(to_godot(placement.scale));
		actor.render_model = to_godot_string(soft.renderModelFile);
		const mochi::prefab::ModelPlacement render_placement = mochi::prefab::GetRenderModelPlacement(soft, 1);
		actor.render_transform = to_godot(render_placement.transform).scaled_local(to_godot(render_placement.scale));
		r_actors.push_back(actor);
	}
	return true;
}

// Robots are stored as one, so this is only needed for shapes.
BotFileType SuperdexBotLoader::GetBotFileType(std::string_view p_path, mochi::Error &r_error) const {
	return BotFileType::BotPrefab;
}

BotPrefab SuperdexBotLoader::LoadBotPrefab(std::string_view p_path, mochi::Error &r_error) const {
	return prefab;
}

ModBotPrefab SuperdexBotLoader::LoadModBotPrefab(std::string_view p_path, mochi::Error &r_error) const {
	MOCHI_ERROR_SET(r_error, "The robot isn't made of others.");
	return ModBotPrefab();
}

mochi::ShapeHandle SuperdexBotLoader::LoadShape(std::string_view p_path, const mochi::Real3 &p_scale, const mochi::TransformRT &p_transform, mochi::Context *p_context, mochi::Error &r_error) const {
	const String path = to_godot_string(p_path);
	const mochi::Quaternion rotation = p_transform.GetRotation();
	const mochi::Real3 translation = p_transform.GetTranslation();
	const String key = path + "|" + String::hex_encode_buffer((const uint8_t *)&p_scale, sizeof(p_scale)) + String::hex_encode_buffer((const uint8_t *)&rotation, sizeof(rotation)) + String::hex_encode_buffer((const uint8_t *)&translation, sizeof(translation));

	MutexLock lock(mutex);
	const mochi::ShapeHandle *existing = shapes.getptr(key);
	if (existing != nullptr) {
		return *existing;
	}
	if (!models.has(path)) {
		MOCHI_ERROR_SET(r_error, "A model is missing. Try importing the robot again.");
		return mochi::ShapeHandle();
	}
	const PackedByteArray data = models[path];
	const mochi::ShapeHandle shape = p_context->LoadShapeFromBytes(mochi::Span<const char>((const char *)data.ptr(), data.size()), p_scale, p_transform, r_error);
	if (r_error.IsOK()) {
		const_cast<SuperdexBotLoader *>(this)->register_shapes();
		shapes.insert(key, shape);
	}
	return shape;
}

mochi::ModelData SuperdexBotLoader::LoadModelData(std::string_view p_path, mochi::Error &r_error) const {
	const PackedByteArray data = models.get(to_godot_string(p_path), PackedByteArray());
	return mochi::model_utils::LoadFromBytes(mochi::Span<const char>((const char *)data.ptr(), data.size()), r_error);
}
