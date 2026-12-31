/**************************************************************************/
/*  superdex_prefab_loader.cpp                                            */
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

#include "superdex_prefab_loader.h"

#include "../superdex_context.h"
#include "superdex_conversions.h"

#include "core/error/error_macros.h"
#include "core/templates/hash_set.h"

using mochi::prefab::ModelPlacement;
using mochi::prefab::ScenePrefab;

static String to_godot_string(const mochi::DynamicString &p_string) {
	return String::utf8(p_string.c_str());
}

static Transform3D to_transform(const mochi::Quaternion &p_rotation, const mochi::Real3 &p_translation) {
	return to_godot(mochi::TransformRT(mochi::Normalize(p_rotation), p_translation));
}

static Transform3D to_transform(const ModelPlacement &p_placement) {
	return to_godot(p_placement.transform).scaled_local(to_godot(p_placement.scale));
}

String SuperdexPrefabLoader::resolve_path(const String &p_path, const String &p_prefab_path) {
	return p_path.begins_with("./") ? p_prefab_path.get_base_dir().path_join(p_path).simplify_path() : p_path.simplify_path();
}

bool SuperdexPrefabLoader::load(const String &p_path, ScenePrefab &r_prefab, int p_depth) const {
	ERR_FAIL_COND_V_MSG(p_depth > 32, false, vformat("The Superdex prefab '%s' is nested too deeply. It probably contains itself.", main_path));
	ERR_FAIL_COND_V_MSG(!prefabs.has(p_path), false, vformat("'%s' is missing from the Superdex prefab '%s'. Try importing it again.", p_path, main_path));

	mochi::Error error;
	r_prefab = mochi::prefab::ShallowLoadFromJsonString(String(prefabs[p_path]).utf8().get_data(), error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to read the Superdex prefab '%s': %s", p_path, error.GetDescription()));

	for (mochi::prefab::PrefabReference &reference : r_prefab.prefabs) {
		std::shared_ptr<ScenePrefab> nested = std::make_shared<ScenePrefab>();
		if (!load(resolve_path(to_godot_string(reference.path), p_path), *nested, p_depth + 1)) {
			return false;
		}
		reference.prefab = nested;
	}
	return true;
}

/* Actors */

struct ActorCollector {
	LocalVector<SuperdexPrefabLoader::ActorInfo> &actors;
	HashSet<String> paths;

	String make_path(const String &p_prefix, const mochi::DynamicString &p_name, const char *p_type) {
		const String name = p_name.empty() ? String(p_type) : to_godot_string(p_name);
		const String path = p_prefix.is_empty() ? name : p_prefix + "/" + name;
		String unique_path = path;
		for (int i = 2; paths.has(unique_path); i++) {
			unique_path = path + "_" + itos(i);
		}
		paths.insert(unique_path);
		return unique_path;
	}

	template <typename T>
	void add(const T &p_actor, SuperdexActorGroup::ActorType p_type, const char *p_type_name, const String &p_prefix, const String &p_file, const Transform3D &p_transform, real_t p_scale) {
		SuperdexPrefabLoader::ActorInfo info;
		info.type = p_type;
		info.path = make_path(p_prefix, p_actor.name, p_type_name);
		Transform3D local = to_transform(p_actor.rotation, p_actor.translation);
		local.origin *= p_scale;
		info.transform = p_transform * local;
		info.scale = p_scale;
		info.shape = p_actor.shapeFile.empty() ? String() : SuperdexPrefabLoader::resolve_path(to_godot_string(p_actor.shapeFile), p_file);
		info.shape_transform = to_transform(mochi::prefab::GetShapePlacement(p_actor, 1));
		info.render_model = p_actor.renderModelFile.empty() ? String() : SuperdexPrefabLoader::resolve_path(to_godot_string(p_actor.renderModelFile), p_file);
		info.render_transform = to_transform(mochi::prefab::GetRenderModelPlacement(p_actor, 1));
		actors.push_back(info);
	}

	void add_articulated(const mochi::prefab::ArticulatedActorPrefab &p_actor, const String &p_prefix, const String &p_file, const Transform3D &p_transform, real_t p_scale) {
		SuperdexPrefabLoader::ActorInfo info;
		info.type = SuperdexActorGroup::ACTOR_ARTICULATED;
		info.path = make_path(p_prefix, p_actor.name, "articulated");
		Transform3D local = to_transform(p_actor.rotation, p_actor.translation);
		local.origin *= p_scale;
		info.transform = p_transform * local;
		info.scale = p_scale * p_actor.scale;
		actors.push_back(info);

		// The pose at rest. Superdex applies the initial joint positions when it creates the actor.
		const uint32_t articulated_index = actors.size() - 1;
		LocalVector<Transform3D> link_transforms;
		LocalVector<Transform3D> unscaled_transforms;
		LocalVector<int> bones;
		PackedStringArray link_paths;
		for (size_t i = 0; i < p_actor.links.size(); i++) {
			const mochi::prefab::ArticulatedLinkPrefab &link = p_actor.links[i];
			Transform3D from_joint = to_godot(p_actor.joints[i].parentLinkFromJoint);
			Transform3D from_link = to_godot(link.parentJointFromLink);
			const bool has_parent = link.parentLink >= 0 && link.parentLink < (int)i;
			unscaled_transforms.push_back((has_parent ? unscaled_transforms[link.parentLink] : Transform3D()) * from_joint * from_link);
			from_joint.origin *= info.scale;
			from_link.origin *= info.scale;
			link_transforms.push_back((has_parent ? link_transforms[link.parentLink] : info.transform) * from_joint * from_link);

			SuperdexPrefabLoader::ActorInfo link_info;
			link_info.type = SuperdexActorGroup::ACTOR_LINK;
			link_info.path = make_path(info.path, link.name, "link");
			link_info.transform = link_transforms[i];
			link_info.scale = info.scale;
			if (!link.shapeFile.empty()) {
				link_info.shape = SuperdexPrefabLoader::resolve_path(to_godot_string(link.shapeFile), p_file);
			}
			link_info.shape_transform = to_transform(mochi::prefab::GetShapePlacement(link, 1));
			if (!link.renderModelFile.empty() && link.isRendered) {
				link_info.render_model = SuperdexPrefabLoader::resolve_path(to_godot_string(link.renderModelFile), p_file);
			}
			link_info.render_transform = to_transform(mochi::prefab::GetRenderModelPlacement(link, 1));
			if (!link.isRendered) {
				link_info.shape = String();
			}
			actors.push_back(link_info);
			link_paths.push_back(link_info.path);
			bones.push_back(i);
		}
		if (p_actor.skin.has_value()) {
			SuperdexPrefabLoader::set_skin(*p_actor.skin, p_file, link_paths, unscaled_transforms, bones, actors[articulated_index]);
		}
	}

	void collect(const ScenePrefab &p_prefab, const String &p_prefix, const String &p_file, const Transform3D &p_transform, real_t p_scale) {
		// The same order as in Superdex's `AddToScene`.
		for (const mochi::prefab::PrefabReference &reference : p_prefab.prefabs) {
			Transform3D local = to_transform(reference.rotation, reference.translation);
			local.origin *= p_scale;
			String prefix = p_prefix;
			if (!reference.name.empty()) {
				prefix = prefix.is_empty() ? to_godot_string(reference.name) : prefix + "/" + to_godot_string(reference.name);
			}
			collect(*reference.prefab, prefix, SuperdexPrefabLoader::resolve_path(to_godot_string(reference.path), p_file), p_transform * local, p_scale * reference.scale);
		}
		for (const mochi::prefab::ArticulatedActorPrefab &actor : p_prefab.actors.articulated) {
			add_articulated(actor, p_prefix, p_file, p_transform, p_scale);
		}
		for (const mochi::prefab::RigidActorPrefab &actor : p_prefab.actors.rigid) {
			add(actor, SuperdexActorGroup::ACTOR_RIGID, "rigid", p_prefix, p_file, p_transform, p_scale);
		}
		for (const mochi::prefab::SoftActorPrefab &actor : p_prefab.actors.soft) {
			add(actor, SuperdexActorGroup::ACTOR_SOFT, "soft", p_prefix, p_file, p_transform, p_scale);
		}
		for (const mochi::prefab::RodActorPrefab &actor : p_prefab.actors.rod) {
			add(actor, SuperdexActorGroup::ACTOR_ROD, "rod", p_prefix, p_file, p_transform, p_scale);
		}
		for (const mochi::prefab::ShellActorPrefab &actor : p_prefab.actors.shell) {
			add(actor, SuperdexActorGroup::ACTOR_SHELL, "shell", p_prefix, p_file, p_transform, p_scale);
		}
		for (const mochi::prefab::SoftSkinnedActorPrefab &actor : p_prefab.actors.softSkinned) {
			const uint32_t skeleton = actors.size();
			add_articulated(actor.skeletonParams, p_prefix, p_file, p_transform, p_scale);
			const SuperdexPrefabLoader::ActorInfo info = actors[skeleton];
			for (const mochi::prefab::NestedSoftActorPrefab &soft : actor.softParams) {
				add(soft, SuperdexActorGroup::ACTOR_SOFT, "soft", info.path, p_file, info.transform, info.scale);
			}
		}
	}
};

bool SuperdexPrefabLoader::get_actors(LocalVector<ActorInfo> &r_actors) const {
	ScenePrefab prefab;
	if (!load(main_path, prefab)) {
		return false;
	}
	ActorCollector collector{ r_actors, HashSet<String>() };
	collector.collect(prefab, String(), main_path, Transform3D(), 1.0);
	return true;
}

void SuperdexPrefabLoader::get_articulated_layout(const mochi::prefab::ArticulatedActorPrefab &p_actor, const String &p_file, LocalVector<ActorInfo> &r_actors) {
	ActorCollector collector{ r_actors, HashSet<String>() };
	collector.add_articulated(p_actor, String(), p_file, Transform3D(), 1.0);
}

void SuperdexPrefabLoader::set_skin(const mochi::prefab::ArticulatedSkinPrefab &p_skin, const String &p_file, const PackedStringArray &p_link_paths, const LocalVector<Transform3D> &p_link_transforms, const LocalVector<int> &p_bones, ActorInfo &r_actor) {
	if (p_skin.renderModelFile.empty() || p_bones.is_empty() || p_link_transforms.is_empty()) {
		return;
	}
	const auto get_link = [&](int p_bone) {
		// Links can be missing. What belongs to them follows the first one.
		return p_bones[p_bone] >= 0 && p_bones[p_bone] < (int)p_link_transforms.size() ? p_bones[p_bone] : MAX(0, p_bones[0]);
	};
	r_actor.skin_model = resolve_path(to_godot_string(p_skin.renderModelFile), p_file);
	const Transform3D transform = p_link_transforms[get_link(0)] * to_transform(p_skin.renderModelRotation, p_skin.renderModelTranslation) * Transform3D(Basis::from_scale(to_godot(p_skin.renderModelScale)));
	for (uint32_t i = 0; i < p_bones.size(); i++) {
		r_actor.skin_links.push_back(p_link_paths[get_link(i)]);
		r_actor.skin_transforms.push_back(p_link_transforms[get_link(i)].affine_inverse() * transform);
	}
}

void SuperdexPrefabLoader::get_references(const ScenePrefab &p_prefab, const String &p_path, HashSet<String> &r_prefabs, HashSet<String> &r_models, HashSet<String> &r_render_models) {
	const auto add = [&](HashSet<String> &r_set, const auto &p_file) {
		if (!p_file.empty()) {
			r_set.insert(resolve_path(String::utf8(p_file.c_str()), p_path));
		}
	};
	const auto add_actor = [&](const auto &p_actor) {
		add(r_models, p_actor.shapeFile);
		add(r_render_models, p_actor.renderModelFile);
	};
	const auto add_articulated = [&](const mochi::prefab::ArticulatedActorPrefab &p_actor) {
		for (const mochi::prefab::ArticulatedLinkPrefab &link : p_actor.links) {
			add_actor(link);
		}
		if (p_actor.skin.has_value()) {
			add_actor(*p_actor.skin);
		}
	};

	for (const mochi::prefab::PrefabReference &reference : p_prefab.prefabs) {
		add(r_prefabs, reference.path);
	}
	for (const mochi::prefab::ArticulatedActorPrefab &actor : p_prefab.actors.articulated) {
		add_articulated(actor);
	}
	for (const mochi::prefab::RigidActorPrefab &actor : p_prefab.actors.rigid) {
		add_actor(actor);
	}
	for (const mochi::prefab::SoftActorPrefab &actor : p_prefab.actors.soft) {
		add_actor(actor);
		add(r_models, actor.flowFile);
	}
	for (const mochi::prefab::RodActorPrefab &actor : p_prefab.actors.rod) {
		add_actor(actor);
	}
	for (const mochi::prefab::ShellActorPrefab &actor : p_prefab.actors.shell) {
		add_actor(actor);
	}
	for (const mochi::prefab::SoftSkinnedActorPrefab &actor : p_prefab.actors.softSkinned) {
		add_articulated(actor.skeletonParams);
		for (const mochi::prefab::NestedSoftActorPrefab &soft : actor.softParams) {
			add_actor(soft);
			add(r_models, soft.flowFile);
		}
	}
}

/* Simulation */

mochi::ShapeHandle SuperdexPrefabLoader::_get_shape(const String &p_path, const String &p_prefab_path, const ModelPlacement &p_placement, mochi::Error &r_error) {
	const String path = resolve_path(p_path, p_prefab_path);
	const mochi::Quaternion rotation = p_placement.transform.GetRotation();
	const mochi::Real3 translation = p_placement.transform.GetTranslation();
	const String key = path + "|" + String::hex_encode_buffer((const uint8_t *)&p_placement.scale, sizeof(p_placement.scale)) + String::hex_encode_buffer((const uint8_t *)&rotation, sizeof(rotation)) + String::hex_encode_buffer((const uint8_t *)&translation, sizeof(translation));

	const mochi::ShapeHandle *existing = shapes.getptr(key);
	if (existing != nullptr) {
		return *existing;
	}
	ERR_FAIL_COND_V_MSG(!models.has(path), mochi::ShapeHandle(), vformat("'%s' is missing from the Superdex prefab '%s'. Try importing it again.", path, main_path));
	const PackedByteArray data = models[path];
	const mochi::ShapeHandle shape = SuperdexContext::get()->LoadShapeFromBytes(mochi::Span<const char>((const char *)data.ptr(), data.size()), p_placement.scale, p_placement.transform, r_error);
	ERR_FAIL_COND_V_MSG(!r_error.IsOK(), mochi::ShapeHandle(), vformat("Failed to load '%s' for the Superdex prefab '%s': %s", path, main_path, r_error.GetDescription()));
	shapes.insert(key, shape);
	return shape;
}

bool SuperdexPrefabLoader::_load_shapes(ScenePrefab &r_prefab, const String &p_path, mochi::real p_scale) {
	// This follows Superdex's `LoadShapes`, which only works with files.
	mochi::Error error;
	bool success = true;
	const auto load_shape = [&](const auto &p_file, const ModelPlacement &p_placement, mochi::ShapeHandle &r_shape) {
		if (success && !p_file.empty()) {
			r_shape = _get_shape(String::utf8(p_file.c_str()), p_path, p_placement, error);
			success = r_shape.IsValid() && error.IsOK();
		}
	};
	const auto load_articulated = [&](mochi::prefab::ArticulatedActorPrefab &r_actor) {
		const mochi::real scale = r_actor.scale * p_scale;
		for (mochi::prefab::ArticulatedLinkPrefab &link : r_actor.links) {
			load_shape(link.shapeFile, mochi::prefab::GetShapePlacement(link, scale), link.shape);
		}
		if (r_actor.skin.has_value()) {
			load_shape(r_actor.skin->shapeFile, ModelPlacement{ mochi::Real3{ scale, scale, scale }, mochi::TransformRT() }, r_actor.skin->shape);
		}
	};
	const auto load_soft = [&](mochi::prefab::SoftActorPrefab &r_actor, mochi::real p_actor_scale) {
		load_shape(r_actor.shapeFile, mochi::prefab::GetShapePlacement(r_actor, p_actor_scale), r_actor.shape);
		load_shape(r_actor.flowFile, ModelPlacement{ mochi::Real3{ p_actor_scale, p_actor_scale, p_actor_scale }, mochi::TransformRT() }, r_actor.flow);
	};

	for (mochi::prefab::ArticulatedActorPrefab &actor : r_prefab.actors.articulated) {
		load_articulated(actor);
	}
	for (mochi::prefab::RigidActorPrefab &actor : r_prefab.actors.rigid) {
		load_shape(actor.shapeFile, mochi::prefab::GetShapePlacement(actor, p_scale), actor.shape);
	}
	for (mochi::prefab::SoftActorPrefab &actor : r_prefab.actors.soft) {
		load_soft(actor, p_scale);
	}
	for (mochi::prefab::RodActorPrefab &actor : r_prefab.actors.rod) {
		load_shape(actor.shapeFile, mochi::prefab::GetShapePlacement(actor, p_scale), actor.shape);
	}
	for (mochi::prefab::ShellActorPrefab &actor : r_prefab.actors.shell) {
		load_shape(actor.shapeFile, mochi::prefab::GetShapePlacement(actor, p_scale), actor.shape);
	}
	for (mochi::prefab::SoftSkinnedActorPrefab &actor : r_prefab.actors.softSkinned) {
		load_articulated(actor.skeletonParams);
		for (mochi::prefab::NestedSoftActorPrefab &soft : actor.softParams) {
			load_soft(soft, actor.skeletonParams.scale * p_scale);
		}
	}
	for (mochi::prefab::PrefabReference &reference : r_prefab.prefabs) {
		if (success) {
			success = _load_shapes(*reference.prefab, resolve_path(to_godot_string(reference.path), p_path), reference.scale * p_scale);
		}
	}
	return success;
}

bool SuperdexPrefabLoader::add_to_scene(mochi::Scene *p_scene, const String &p_name, const Transform3D &p_transform, real_t p_scale, bool p_apply_scene_settings, SuperdexActorGroup::BuildResult &r_result) {
	std::shared_ptr<ScenePrefab> prefab = std::make_shared<ScenePrefab>();
	if (!load(main_path, *prefab)) {
		return false;
	}
	{
		MutexLock lock(mutex);
		register_shapes();
		if (!_load_shapes(*prefab, main_path, (mochi::real)p_scale)) {
			return false;
		}
	}

	// Superdex can only scale nested prefabs that were loaded before.
	ScenePrefab wrapper;
	mochi::prefab::PrefabReference reference;
	reference.scale = (mochi::real)p_scale;
	reference.prefab = prefab;
	wrapper.prefabs.push_back(reference);
	if (p_apply_scene_settings && prefab->scene.has_value()) {
		wrapper.scene = prefab->scene;
		if (wrapper.scene->gravity.has_value()) {
			wrapper.scene->gravity = to_superdex(p_transform.basis.xform(to_godot(*wrapper.scene->gravity)));
		}
	}

	mochi::Error error;
	mochi::prefab::PrefabParams params;
	params.name = p_name.utf8().get_data();
	params.applySceneSettings = p_apply_scene_settings;
	const mochi::TransformRT transform = to_superdex(p_transform);
	params.rotation = transform.GetRotation();
	params.translation = transform.GetTranslation();
	const mochi::prefab::AddToSceneResult result = mochi::prefab::AddToScene(wrapper, p_scene, params, error);
	// If this fails in the middle, some actors were still created and have to be destroyed later.
	for (mochi::Actor *actor : result.actors) {
		r_result.actors.push_back(actor);
	}
	for (mochi::Constraint *constraint : result.constraints) {
		r_result.constraints.push_back(constraint);
	}
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to create the Superdex prefab '%s': %s", main_path, error.GetDescription()));
	return true;
}

void SuperdexPrefabLoader::release_shapes() {
	shapes.clear();
}

SuperdexPrefabLoader::~SuperdexPrefabLoader() {
	unregister_shapes();
}
