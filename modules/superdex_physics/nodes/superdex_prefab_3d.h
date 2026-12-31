/**************************************************************************/
/*  superdex_prefab_3d.h                                                  */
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

#include "../resources/superdex_prefab.h"
#include "superdex_actor_group_3d.h"

class SuperdexPrefab3D : public SuperdexActorGroup3D {
	GDCLASS(SuperdexPrefab3D, SuperdexActorGroup3D);

	Ref<SuperdexPrefab> prefab;
	bool apply_scene_settings = false;

protected:
	static void _bind_methods();

	virtual bool has_source() const override { return prefab.is_valid() && !prefab->is_empty(); }
	virtual bool get_layout(LocalVector<SuperdexActorLayout> &r_actors) const override;
	virtual PackedByteArray get_model_data(const String &p_path) const override { return prefab->get_model_data(p_path); }
	virtual String get_root_path() const override { return prefab->get_root_path(); }
	virtual SuperdexActorGroup::Builder make_builder(const Transform3D &p_transform, real_t p_scale) const override;

public:
	void set_prefab(const Ref<SuperdexPrefab> &p_prefab);
	Ref<SuperdexPrefab> get_prefab() const { return prefab; }
	void set_apply_scene_settings(bool p_enabled) { apply_scene_settings = p_enabled; }
	bool is_applying_scene_settings() const { return apply_scene_settings; }

	virtual PackedStringArray get_configuration_warnings() const override;
};
