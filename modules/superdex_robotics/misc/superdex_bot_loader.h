/**************************************************************************/
/*  superdex_bot_loader.h                                                 */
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

// Only include this from .cpp files, like the headers of the physics module that include Superdex.

#include "superdex_robotics.h"

#include "modules/superdex_physics/misc/superdex_shape_owner.h"
#include "modules/superdex_physics/objects/superdex_actor_layout.h"

// Has all files of a robot in memory.
class SuperdexBotLoader : public RefCounted, public SuperdexShapeOwner, public superdex::robotics::IBotLoader {
	GDSOFTCLASS(SuperdexBotLoader, RefCounted);

	superdex::robotics::BotPrefab prefab;
	Dictionary models;
	bool valid = false;

	mutable Mutex mutex;
	mutable HashMap<String, mochi::ShapeHandle> shapes;

protected:
	virtual void release_shapes() override;

public:
	struct ImportedBot {
		String json;
		Dictionary models;
		String root_path;
		PackedStringArray source_files;
	};

	// Reads a file from SuperDex Studio and everything that it refers to.
	static Error import_file(const String &p_path, ImportedBot &r_bot);

	SuperdexBotLoader() = default;
	SuperdexBotLoader(const String &p_json, const Dictionary &p_models);
	virtual ~SuperdexBotLoader() override;

	bool is_valid() const { return valid; }
	const superdex::robotics::BotPrefab &get_prefab() const { return prefab; }
	String get_name() const;
	PackedStringArray get_link_names() const;
	PackedStringArray get_joint_names() const;
	PackedFloat64Array get_default_pose() const;
	// In the units of the simulation. An empty pose stands for the default one.
	PackedFloat64Array get_scaled_pose(const PackedFloat64Array &p_pose, real_t p_scale) const;

	// Of a link, relative to the first one, for a pose of zero.
	static Transform3D get_rest_transform(const superdex::robotics::BotPrefab &p_prefab, int p_link);
	// The first part of the path of every actor.
	String get_layout_name() const { return prefab.name.empty() ? String("bot") : get_name(); }
	// In the same order as the actors of a `SuperdexActorGroup`. The pose can be empty for the default one.
	bool get_layout(const PackedFloat64Array &p_pose, LocalVector<SuperdexActorLayout> &r_actors) const;

	virtual superdex::robotics::BotFileType GetBotFileType(std::string_view p_path, mochi::Error &r_error) const override;
	virtual superdex::robotics::BotPrefab LoadBotPrefab(std::string_view p_path, mochi::Error &r_error) const override;
	virtual superdex::robotics::ModBotPrefab LoadModBotPrefab(std::string_view p_path, mochi::Error &r_error) const override;
	virtual mochi::ShapeHandle LoadShape(std::string_view p_path, const mochi::Real3 &p_scale, const mochi::TransformRT &p_transform, mochi::Context *p_context, mochi::Error &r_error) const override;
	virtual mochi::ModelData LoadModelData(std::string_view p_path, mochi::Error &r_error) const override;
};
