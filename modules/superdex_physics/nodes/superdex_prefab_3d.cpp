/**************************************************************************/
/*  superdex_prefab_3d.cpp                                                */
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

#include "superdex_prefab_3d.h"

#include "../misc/superdex_prefab_loader.h"

#include "core/object/class_db.h"

void SuperdexPrefab3D::set_prefab(const Ref<SuperdexPrefab> &p_prefab) {
	if (prefab != p_prefab) {
		prefab = p_prefab;
		recreate();
	}
}

bool SuperdexPrefab3D::get_layout(LocalVector<SuperdexActorLayout> &r_actors) const {
	return prefab->get_loader()->get_actors(r_actors);
}

SuperdexActorGroup::Builder SuperdexPrefab3D::make_builder(const Transform3D &p_transform, real_t p_scale) const {
	return [loader = prefab->get_loader(), name = String(get_name()), p_transform, p_scale, settings = apply_scene_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		return loader->add_to_scene(p_scene, name, p_transform, p_scale, settings, r_result);
	};
}

PackedStringArray SuperdexPrefab3D::get_configuration_warnings() const {
	PackedStringArray warnings = SuperdexActorGroup3D::get_configuration_warnings();
	if (prefab.is_null() || prefab->is_empty()) {
		warnings.push_back(RTR("A prefab is needed. Import a prefab from SuperDex Studio and add it to the scene."));
	}
	return warnings;
}

void SuperdexPrefab3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_prefab", "prefab"), &SuperdexPrefab3D::set_prefab);
	ClassDB::bind_method(D_METHOD("get_prefab"), &SuperdexPrefab3D::get_prefab);
	ClassDB::bind_method(D_METHOD("set_apply_scene_settings", "enabled"), &SuperdexPrefab3D::set_apply_scene_settings);
	ClassDB::bind_method(D_METHOD("is_applying_scene_settings"), &SuperdexPrefab3D::is_applying_scene_settings);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "prefab", PROPERTY_HINT_RESOURCE_TYPE, SuperdexPrefab::get_class_static()), "set_prefab", "get_prefab");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "apply_scene_settings"), "set_apply_scene_settings", "is_applying_scene_settings");
}
