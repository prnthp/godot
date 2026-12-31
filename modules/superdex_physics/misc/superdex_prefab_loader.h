/**************************************************************************/
/*  superdex_prefab_loader.h                                              */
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

// Only include this from .cpp files, see `superdex_context.h`.

#include "../objects/superdex_actor_layout.h"
#include "superdex_shape_owner.h"

#include <mochi_physics/mochi_physics.h>
#include <mochi_physics/utils/mochi_prefab.h>

// Creates the actors of a prefab with Superdex's own prefab code, so that they behave exactly like in
// SuperDex Studio. The difference is that all files come from memory.
class SuperdexPrefabLoader : public RefCounted, public SuperdexShapeOwner {
	GDSOFTCLASS(SuperdexPrefabLoader, RefCounted);

	// Prefabs as text and models as bytes, by their path relative to the root folder.
	Dictionary prefabs;
	Dictionary models;
	String main_path;

	Mutex mutex;
	HashMap<String, mochi::ShapeHandle> shapes;

	mochi::ShapeHandle _get_shape(const String &p_path, const String &p_prefab_path, const mochi::prefab::ModelPlacement &p_placement, mochi::Error &r_error);
	bool _load_shapes(mochi::prefab::ScenePrefab &r_prefab, const String &p_path, mochi::real p_scale);

protected:
	virtual void release_shapes() override;

public:
	using ActorInfo = SuperdexActorLayout;

	SuperdexPrefabLoader() = default;
	SuperdexPrefabLoader(const Dictionary &p_prefabs, const Dictionary &p_models, const String &p_main_path) :
			prefabs(p_prefabs), models(p_models), main_path(p_main_path) {}
	virtual ~SuperdexPrefabLoader() override;

	// Paths in prefabs are relative to the prefab if they start with "./", and to the root folder otherwise.
	static String resolve_path(const String &p_path, const String &p_prefab_path);

	bool load(const String &p_path, mochi::prefab::ScenePrefab &r_prefab, int p_depth = 0) const;
	// In the same order as the actors of a `SuperdexActorGroup`.
	bool get_actors(LocalVector<ActorInfo> &r_actors) const;
	// An articulated actor and its links, at rest.
	static void get_articulated_layout(const mochi::prefab::ArticulatedActorPrefab &p_actor, const String &p_file, LocalVector<ActorInfo> &r_actors);
	// Adds the skin to an articulated actor. The transforms are those of all links at rest, without scale, and each bone
	// belongs to the link with that index. Superdex places skins relative to the link of the first bone.
	static void set_skin(const mochi::prefab::ArticulatedSkinPrefab &p_skin, const String &p_file, const PackedStringArray &p_link_paths, const LocalVector<Transform3D> &p_link_transforms, const LocalVector<int> &p_bones, ActorInfo &r_actor);
	// All files that a single prefab refers to.
	static void get_references(const mochi::prefab::ScenePrefab &p_prefab, const String &p_path, HashSet<String> &r_prefabs, HashSet<String> &r_models, HashSet<String> &r_render_models);

	// The transform must not be scaled. Its axes are SuperDex Studio's, like in the prefab.
	bool add_to_scene(mochi::Scene *p_scene, const String &p_name, const Transform3D &p_transform, real_t p_scale, bool p_apply_scene_settings, SuperdexActorGroup::BuildResult &r_result);
};
