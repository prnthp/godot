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

#include "../misc/superdex_model_utils.h"
#include "../misc/superdex_prefab_loader.h"
#include "../superdex_physics_server_3d.h"
#include "superdex_articulation_3d.h"
#include "superdex_deformable_3d.h"

#include "core/config/engine.h"
#include "core/io/resource_loader.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/resources/3d/world_3d.h"
#include "scene/resources/packed_scene.h"
#include "scene/resources/surface_tool.h"

// SuperDex Studio uses Z as the up axis.
static Transform3D get_studio_to_godot() {
	return Transform3D(Basis(Vector3(1, 0, 0), Vector3(0, 0, -1), Vector3(0, 1, 0)));
}

void SuperdexPrefab3D::set_prefab(const Ref<SuperdexPrefab> &p_prefab) {
	if (prefab == p_prefab) {
		return;
	}
	prefab = p_prefab;
	if (created) {
		_destroy();
		_create();
	}
	update_configuration_warnings();
}

void SuperdexPrefab3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	if (group.is_valid()) {
		group->set_collision_layer(p_layer);
	}
}

/* Nodes */

static Ref<Mesh> create_collision_mesh(const PackedByteArray &p_model, bool p_is_deformable) {
	mochi::ModelData model;
	if (p_model.is_empty() || !SuperdexModelUtils::load(p_model, model)) {
		return Ref<Mesh>();
	}
	// Only deformable actors have both.
	const SuperdexTriMesh surface = p_is_deformable && model.visualMesh.has_value() ? SuperdexModelUtils::get_visual_surface(model) : SuperdexModelUtils::get_surface(model);
	if (surface.indices.is_empty()) {
		return Ref<Mesh>();
	}
	Ref<SurfaceTool> tool;
	tool.instantiate();
	tool->begin(Mesh::PRIMITIVE_TRIANGLES);
	tool->set_smooth_group(UINT32_MAX);
	for (uint32_t i = 0; i + 2 < surface.indices.size(); i += 3) {
		for (int j : { 0, 2, 1 }) {
			tool->add_vertex(surface.vertices[surface.indices[i + j]]);
		}
	}
	tool->generate_normals();
	return tool->commit();
}

void SuperdexPrefab3D::create_actor_nodes(Node *p_owner) {
	ERR_FAIL_COND(prefab.is_null());
	LocalVector<SuperdexPrefabLoader::ActorInfo> actors;
	if (prefab->is_empty() || !prefab->get_loader()->get_actors(actors)) {
		return;
	}

	const auto add_node = [&](Node *p_parent, Node3D *p_node, const String &p_name) {
		p_node->set_name(p_name.validate_node_name());
		p_parent->add_child(p_node, true);
		if (p_owner != nullptr) {
			p_node->set_owner(p_owner);
		}
	};
	HashMap<String, Node3D *> nodes;
	HashMap<String, Transform3D> transforms;
	nodes[""] = this;
	transforms[""] = Transform3D();
	const auto get_parent_path = [&](const String &p_path) {
		// The names of nested prefabs become nodes that only group the others.
		String existing;
		for (const String &part : p_path.get_base_dir().split("/", false)) {
			const String path = existing.is_empty() ? part : existing + "/" + part;
			if (!nodes.has(path)) {
				Node3D *node = memnew(Node3D);
				add_node(nodes[existing], node, part);
				nodes[path] = node;
				transforms[path] = transforms[existing];
			}
			existing = path;
		}
		return existing;
	};

	HashMap<String, Ref<Mesh>> collision_meshes;
	for (const SuperdexPrefabLoader::ActorInfo &actor : actors) {
		SuperdexActor3D *node = nullptr;
		if (actor.type == SuperdexActorGroup::ACTOR_ARTICULATED) {
			node = memnew(SuperdexArticulation3D);
		} else if (actor.type == SuperdexActorGroup::ACTOR_SOFT || actor.type == SuperdexActorGroup::ACTOR_SHELL || actor.type == SuperdexActorGroup::ACTOR_ROD) {
			node = memnew(SuperdexDeformable3D);
		} else {
			node = memnew(SuperdexActor3D);
		}
		const String parent_path = get_parent_path(actor.path);
		add_node(nodes[parent_path], node, actor.path.get_file());
		node->set_actor_path(actor.path);
		const Transform3D transform = (get_studio_to_godot() * actor.transform).scaled_local(Vector3(1, 1, 1) * actor.scale);
		node->set_transform(transforms[parent_path].affine_inverse() * transform);
		nodes[actor.path] = node;
		transforms[actor.path] = transform;

		const String root = prefab->get_root_path();
		const String render_model_path = root.is_empty() || actor.render_model.is_empty() ? String() : root.path_join(actor.render_model);
		if (!render_model_path.is_empty() && ResourceLoader::exists(render_model_path)) {
			const Ref<PackedScene> scene = ResourceLoader::load(render_model_path);
			Node3D *model = scene.is_valid() ? Object::cast_to<Node3D>(scene->instantiate(p_owner != nullptr ? PackedScene::GEN_EDIT_STATE_INSTANCE : PackedScene::GEN_EDIT_STATE_DISABLED)) : nullptr;
			if (model != nullptr) {
				// glTF files have Y as the up axis.
				add_node(node, model, "Model");
				model->set_transform(actor.render_transform * get_studio_to_godot().affine_inverse() * model->get_transform());
				continue;
			}
		}
		if (!actor.shape.is_empty()) {
			if (!collision_meshes.has(actor.shape)) {
				collision_meshes[actor.shape] = create_collision_mesh(prefab->get_model_data(actor.shape), Object::cast_to<SuperdexDeformable3D>(node) != nullptr);
			}
			if (collision_meshes[actor.shape].is_valid()) {
				MeshInstance3D *model = memnew(MeshInstance3D);
				model->set_mesh(collision_meshes[actor.shape]);
				add_node(node, model, "Model");
				model->set_transform(actor.shape_transform);
			}
		}
	}
}

void SuperdexPrefab3D::_find_actor_nodes(Node *p_node, HashMap<String, SuperdexActor3D *> &r_nodes) const {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		Node *child = p_node->get_child(i);
		if (Object::cast_to<SuperdexPrefab3D>(child) != nullptr) {
			continue;
		}
		SuperdexActor3D *actor = Object::cast_to<SuperdexActor3D>(child);
		if (actor != nullptr) {
			r_nodes[actor->get_actor_path()] = actor;
		}
		_find_actor_nodes(child, r_nodes);
	}
}

SuperdexActor3D *SuperdexPrefab3D::get_actor(const String &p_path) const {
	HashMap<String, SuperdexActor3D *> nodes;
	_find_actor_nodes(const_cast<SuperdexPrefab3D *>(this), nodes);
	SuperdexActor3D **node = nodes.getptr(p_path);
	return node != nullptr ? *node : nullptr;
}

/* Simulation */

SuperdexActorGroup::Builder SuperdexPrefab3D::_get_builder() const {
	Transform3D transform = get_global_transform();
	const Vector3 scale = transform.basis.get_scale().abs();
	if (!Math::is_equal_approx(scale.x, scale.y) || !Math::is_equal_approx(scale.y, scale.z)) {
		WARN_PRINT(vformat("'%s' has a different scale along each axis, which Superdex prefabs don't support. The first one is used for all.", get_name()));
	}
	transform = transform.orthonormalized() * get_studio_to_godot();
	return [loader = prefab->get_loader(), name = String(get_name()), transform, scale = scale.x, settings = apply_scene_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		return loader->add_to_scene(p_scene, name, transform, scale, settings, r_result);
	};
}

void SuperdexPrefab3D::_create() {
	created = true;
	if (Engine::get_singleton()->is_editor_hint() || prefab.is_null() || prefab->is_empty()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() == nullptr) {
		WARN_PRINT_ONCE("Superdex prefabs only move if Superdex is selected as the 3D physics engine in the project settings.");
		return;
	}

	HashMap<String, SuperdexActor3D *> nodes;
	_find_actor_nodes(this, nodes);
	if (nodes.is_empty()) {
		create_actor_nodes();
		_find_actor_nodes(this, nodes);
	}

	LocalVector<SuperdexPrefabLoader::ActorInfo> actors;
	if (!prefab->get_loader()->get_actors(actors)) {
		return;
	}
	group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(_get_builder())));
	group->set_updated_callback(callable_mp(this, &SuperdexPrefab3D::_update_actors));
	const real_t scale = Math::abs(get_global_basis().get_scale().x);
	for (uint32_t i = 0; i < actors.size(); i++) {
		SuperdexActor3D **node = nodes.getptr(actors[i].path);
		if (node != nullptr) {
			(*node)->bind_actor(group, i, actors[i].scale * scale);
			actor_nodes.push_back((*node)->get_instance_id());
		} else {
			actor_nodes.push_back(ObjectID());
		}
	}

	LocalVector<ObjectID> colliders;
	for (const ObjectID &id : actor_nodes) {
		colliders.push_back(id.is_valid() ? id : get_instance_id());
	}
	group->set_colliders(colliders);
	group->set_collision_layer(collision_layer);

	space = get_world_3d()->get_space();
	SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
	ERR_FAIL_NULL(superdex_space);
	superdex_space->add_object(group);
}

void SuperdexPrefab3D::_destroy() {
	created = false;
	if (group.is_null()) {
		return;
	}
	group->set_updated_callback(Callable());
	if (SuperdexPhysicsServer3D::get_singleton() != nullptr) {
		SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
		if (superdex_space != nullptr) {
			superdex_space->remove_object(group);
		}
	}
	for (const ObjectID &id : actor_nodes) {
		SuperdexActor3D *node = ObjectDB::get_instance<SuperdexActor3D>(id);
		if (node != nullptr) {
			node->unbind_actor();
		}
	}
	actor_nodes.clear();
	group.unref();
}

void SuperdexPrefab3D::_update_actors() {
	if (!is_inside_tree() || !is_active()) {
		return;
	}
	const LocalVector<SuperdexActorGroup::ActorState> states = group->get_states();
	ERR_FAIL_COND_MSG(states.size() != actor_nodes.size(), vformat("Superdex created %d actors for '%s', but %d were expected.", states.size(), get_name(), actor_nodes.size()));
	for (uint32_t i = 0; i < states.size(); i++) {
		SuperdexActor3D *node = ObjectDB::get_instance<SuperdexActor3D>(actor_nodes[i]);
		if (node != nullptr && node->is_inside_tree()) {
			node->update_state(states[i]);
		}
	}
}

bool SuperdexPrefab3D::is_active() const {
	return group.is_valid() && group->is_ready();
}

void SuperdexPrefab3D::reset() {
	ERR_FAIL_COND_MSG(group.is_null(), "Superdex prefabs can only be reset in the scene tree while the game runs.");
	group->rebuild_actors(_get_builder());
}

void SuperdexPrefab3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
		case NOTIFICATION_ENTER_WORLD: {
			// The child nodes have to be there already.
			if (is_ready() && is_inside_world() && !created) {
				_create();
			}
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			_destroy();
		} break;
	}
}

PackedStringArray SuperdexPrefab3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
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
	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &SuperdexPrefab3D::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &SuperdexPrefab3D::get_collision_layer);
	ClassDB::bind_method(D_METHOD("create_actor_nodes", "owner"), &SuperdexPrefab3D::create_actor_nodes, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("get_actor", "path"), &SuperdexPrefab3D::get_actor);
	ClassDB::bind_method(D_METHOD("is_active"), &SuperdexPrefab3D::is_active);
	ClassDB::bind_method(D_METHOD("reset"), &SuperdexPrefab3D::reset);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "prefab", PROPERTY_HINT_RESOURCE_TYPE, SuperdexPrefab::get_class_static()), "set_prefab", "get_prefab");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "apply_scene_settings"), "set_apply_scene_settings", "is_applying_scene_settings");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_layer", "get_collision_layer");
}
