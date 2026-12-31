/**************************************************************************/
/*  superdex_skin_3d.cpp                                                  */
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

#include "superdex_skin_3d.h"

#include "superdex_actor_group_3d.h"

#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "servers/rendering/rendering_server.h"

static Ref<Mesh> find_skinned_mesh(const Node *p_node) {
	const MeshInstance3D *instance = Object::cast_to<MeshInstance3D>(p_node);
	if (instance != nullptr && instance->get_mesh().is_valid()) {
		const Ref<Mesh> mesh = instance->get_mesh();
		for (int i = 0; i < mesh->get_surface_count(); i++) {
			if (mesh->surface_get_format(i) & Mesh::ARRAY_FORMAT_BONES) {
				return mesh;
			}
		}
	}
	for (int i = 0; i < p_node->get_child_count(); i++) {
		const Ref<Mesh> mesh = find_skinned_mesh(p_node->get_child(i));
		if (mesh.is_valid()) {
			return mesh;
		}
	}
	return Ref<Mesh>();
}

// Returns false if the mesh uses bones that don't exist.
bool SuperdexSkin3D::_find_bounds() {
	LocalVector<bool> used;
	used.resize_initialized(bones.size());
	for (int i = 0; i < mesh->get_surface_count(); i++) {
		const Array arrays = mesh->surface_get_arrays(i);
		const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
		const PackedInt32Array vertex_bones = arrays[Mesh::ARRAY_BONES];
		const PackedFloat32Array weights = arrays[Mesh::ARRAY_WEIGHTS];
		if (vertices.is_empty() || vertex_bones.is_empty() || weights.size() != vertex_bones.size()) {
			continue;
		}
		const int bones_per_vertex = vertex_bones.size() / vertices.size();
		for (int j = 0; j < vertex_bones.size(); j++) {
			if (weights[j] <= 0.0) {
				continue;
			}
			const int bone = vertex_bones[j];
			if (bone < 0 || bone >= (int)bones.size()) {
				return false;
			}
			const Vector3 vertex = vertices[j / bones_per_vertex];
			if (used[bone]) {
				bones[bone].bounds.expand_to(vertex);
			} else {
				bones[bone].bounds = AABB(vertex, Vector3());
				used[bone] = true;
			}
		}
	}
	for (uint32_t i = 0; i < bones.size(); i++) {
		if (!used[i]) {
			bones[i].bounds.size = Vector3(-1, -1, -1);
		}
	}
	return true;
}

void SuperdexSkin3D::_create() {
	const SuperdexActor3D *actor = Object::cast_to<SuperdexActor3D>(get_parent());
	const SuperdexActorGroup3D *group = nullptr;
	for (const Node *node = get_parent(); node != nullptr && group == nullptr; node = node->get_parent()) {
		group = Object::cast_to<SuperdexActorGroup3D>(node);
	}
	SuperdexActorLayout layout;
	if (actor == nullptr || group == nullptr || !group->get_skin(actor->get_actor_path(), layout)) {
		return;
	}

	if (model.is_valid()) {
		Node *instance = model->instantiate();
		if (instance != nullptr) {
			mesh = find_skinned_mesh(instance);
			memdelete(instance);
		}
	}
	if (mesh.is_null()) {
		WARN_PRINT(vformat("The skin of '%s' can't be shown, because its model is missing or has no bone weights.", layout.path));
		return;
	}

	// glTF files have Y as the up axis.
	const Transform3D studio_from_mesh = SuperdexActorGroup3D::get_studio_to_godot().affine_inverse();
	for (int i = 0; i < layout.skin_links.size(); i++) {
		Bone bone;
		bone.link_path = layout.skin_links[i];
		bone.link_from_mesh = layout.skin_transforms[i] * studio_from_mesh;
		bones.push_back(bone);
	}
	if (!_find_bounds()) {
		WARN_PRINT(vformat("The skin of '%s' can't be shown, because its model has more bones than the %d expected ones.", layout.path, layout.skin_links.size()));
		_destroy();
		return;
	}

	skeleton = RS::get_singleton()->skeleton_create();
	RS::get_singleton()->skeleton_allocate_data(skeleton, bones.size());
	set_base(mesh->get_rid());
	RS::get_singleton()->instance_attach_skeleton(get_instance(), skeleton);
	update_needed = true;
	set_process_internal(true);
}

void SuperdexSkin3D::_destroy() {
	set_process_internal(false);
	bones.clear();
	if (mesh.is_valid()) {
		set_base(RID());
		mesh.unref();
	}
	if (skeleton.is_valid()) {
		RS::get_singleton()->instance_attach_skeleton(get_instance(), RID());
		RS::get_singleton()->free_rid(skeleton);
		skeleton = RID();
	}
}

void SuperdexSkin3D::_update() {
	const SuperdexActorGroup3D *group = nullptr;
	const Transform3D from_world = get_global_transform_interpolated().affine_inverse();
	bool changed = false;
	for (uint32_t i = 0; i < bones.size(); i++) {
		Bone &bone = bones[i];
		SuperdexActor3D *link = ObjectDB::get_instance<SuperdexActor3D>(bone.link);
		if (link == nullptr) {
			for (const Node *node = get_parent(); node != nullptr && group == nullptr; node = node->get_parent()) {
				group = Object::cast_to<SuperdexActorGroup3D>(node);
			}
			link = group != nullptr ? group->get_actor(bone.link_path) : nullptr;
			bone.link = link != nullptr ? link->get_instance_id() : ObjectID();
		}
		if (link == nullptr || !link->is_inside_tree()) {
			continue;
		}
		const Transform3D transform = from_world * link->get_global_transform_interpolated() * bone.link_from_mesh;
		if (update_needed || transform != bone.transform) {
			bone.transform = transform;
			RS::get_singleton()->skeleton_bone_set_transform(skeleton, i, transform);
			changed = true;
		}
	}
	update_needed = false;
	if (changed) {
		update_gizmos();
	}
}

void SuperdexSkin3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE: {
			_create();
		} break;
		case NOTIFICATION_READY:
		case NOTIFICATION_INTERNAL_PROCESS: {
			if (mesh.is_valid() && is_visible_in_tree()) {
				_update();
			}
		} break;
		case NOTIFICATION_EXIT_TREE: {
			_destroy();
		} break;
	}
}

void SuperdexSkin3D::set_model(const Ref<PackedScene> &p_model) {
	if (model == p_model) {
		return;
	}
	model = p_model;
	if (is_inside_tree()) {
		_destroy();
		_create();
	}
	update_configuration_warnings();
}

AABB SuperdexSkin3D::get_aabb() const {
	AABB bounds;
	bool first = true;
	for (const Bone &bone : bones) {
		if (bone.bounds.size.x < 0) {
			continue;
		}
		const AABB bone_bounds = bone.transform.xform(bone.bounds);
		if (first) {
			bounds = bone_bounds;
			first = false;
		} else {
			bounds.merge_with(bone_bounds);
		}
	}
	return bounds;
}

PackedStringArray SuperdexSkin3D::get_configuration_warnings() const {
	PackedStringArray warnings = GeometryInstance3D::get_configuration_warnings();
	if (is_inside_tree() && mesh.is_null()) {
		warnings.push_back(RTR("This node shows nothing. It needs a model with bone weights, and its parent has to be an articulated actor of a Superdex prefab or robot that has a skin."));
	}
	return warnings;
}

void SuperdexSkin3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_model", "model"), &SuperdexSkin3D::set_model);
	ClassDB::bind_method(D_METHOD("get_model"), &SuperdexSkin3D::get_model);
	ClassDB::bind_method(D_METHOD("get_mesh"), &SuperdexSkin3D::get_mesh);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "model", PROPERTY_HINT_RESOURCE_TYPE, PackedScene::get_class_static()), "set_model", "get_model");
}

SuperdexSkin3D::~SuperdexSkin3D() {
	if (skeleton.is_valid()) {
		RS::get_singleton()->free_rid(skeleton);
	}
}
