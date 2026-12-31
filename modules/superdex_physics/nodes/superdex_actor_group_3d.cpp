/**************************************************************************/
/*  superdex_actor_group_3d.cpp                                           */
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

#include "superdex_actor_group_3d.h"

#include "../resources/superdex_model.h"
#include "../superdex_physics_server_3d.h"
#include "superdex_articulation_3d.h"
#include "superdex_debugger_3d.h"
#include "superdex_deformable_3d.h"
#include "superdex_skin_3d.h"

#include "core/config/engine.h"
#include "core/io/resource_loader.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/resources/3d/world_3d.h"
#include "scene/resources/packed_scene.h"

void SuperdexActorGroup3D::recreate() {
	if (created) {
		_destroy();
		_create();
	}
	update_configuration_warnings();
}

void SuperdexActorGroup3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	if (group.is_valid()) {
		group->set_collision_layer(p_layer);
	}
}

void SuperdexActorGroup3D::set_contact_monitor(bool p_enabled) {
	contact_monitor = p_enabled;
	_update_contact_listeners();
}

void SuperdexActorGroup3D::_update_contact_listeners() {
	// Turning it off emits signals.
	const ObjectID listener = contact_monitor ? get_instance_id() : ObjectID();
	const LocalVector<ObjectID> nodes = LocalVector<ObjectID>(actor_nodes);
	for (const ObjectID &id : nodes) {
		SuperdexActor3D *node = ObjectDB::get_instance<SuperdexActor3D>(id);
		// The links of articulations already tell what they touch.
		if (node != nullptr && Object::cast_to<SuperdexArticulation3D>(node) == nullptr) {
			node->set_contact_listener(listener);
		}
	}
}

/* Nodes */

void SuperdexActorGroup3D::create_actor_nodes(Node *p_owner) {
	LocalVector<SuperdexActorLayout> actors;
	if (!has_source() || !get_layout(actors)) {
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

	const auto load_model = [&](const String &p_path) {
		const String root = get_root_path();
		const String path = root.is_empty() || p_path.is_empty() ? String() : root.path_join(p_path).simplify_path();
		return !path.is_empty() && ResourceLoader::exists(path) ? Ref<PackedScene>(ResourceLoader::load(path)) : Ref<PackedScene>();
	};

	HashMap<String, Ref<Mesh>> collision_meshes;
	for (const SuperdexActorLayout &actor : actors) {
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
		if (!actor.skin_model.is_empty()) {
			SuperdexSkin3D *skin = memnew(SuperdexSkin3D);
			skin->set_model(load_model(actor.skin_model));
			add_node(node, skin, "Skin");
		}

		const Ref<PackedScene> scene = load_model(actor.render_model);
		if (scene.is_valid()) {
			Node3D *model = Object::cast_to<Node3D>(scene->instantiate(p_owner != nullptr ? PackedScene::GEN_EDIT_STATE_INSTANCE : PackedScene::GEN_EDIT_STATE_DISABLED));
			if (model != nullptr) {
				// glTF files have Y as the up axis.
				add_node(node, model, "Model");
				model->set_transform(actor.render_transform * get_studio_to_godot().affine_inverse() * model->get_transform());
				continue;
			}
		}
		if (!actor.shape.is_empty()) {
			if (!collision_meshes.has(actor.shape)) {
				Ref<SuperdexModel> model;
				model.instantiate();
				model->set_data(get_model_data(actor.shape));
				// Rigid actors have separate files for what they look like.
				collision_meshes[actor.shape] = model->create_mesh(Ref<Material>(), Object::cast_to<SuperdexDeformable3D>(node) != nullptr);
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

void SuperdexActorGroup3D::_find_actor_nodes(Node *p_node, HashMap<String, SuperdexActor3D *> &r_nodes) const {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		Node *child = p_node->get_child(i);
		if (Object::cast_to<SuperdexActorGroup3D>(child) != nullptr) {
			continue;
		}
		SuperdexActor3D *actor = Object::cast_to<SuperdexActor3D>(child);
		// Without a path it isn't part of a prefab.
		if (actor != nullptr && !actor->get_actor_path().is_empty()) {
			r_nodes[actor->get_actor_path()] = actor;
		}
		_find_actor_nodes(child, r_nodes);
	}
}

SuperdexActor3D *SuperdexActorGroup3D::get_actor(const String &p_path) const {
	HashMap<String, SuperdexActor3D *> nodes;
	_find_actor_nodes(const_cast<SuperdexActorGroup3D *>(this), nodes);
	SuperdexActor3D **node = nodes.getptr(p_path);
	return node != nullptr ? *node : nullptr;
}

bool SuperdexActorGroup3D::get_skin(const String &p_path, SuperdexActorLayout &r_actor) const {
	LocalVector<SuperdexActorLayout> actors;
	if (!has_source() || !get_layout(actors)) {
		return false;
	}
	for (const SuperdexActorLayout &actor : actors) {
		if (actor.path == p_path && !actor.skin_model.is_empty()) {
			r_actor = actor;
			return true;
		}
	}
	return false;
}

/* Simulation */

SuperdexActorGroup::Builder SuperdexActorGroup3D::_get_builder() const {
	Transform3D transform = get_global_transform();
	const Vector3 scale = transform.basis.get_scale().abs();
	if (!Math::is_equal_approx(scale.x, scale.y) || !Math::is_equal_approx(scale.y, scale.z)) {
		WARN_PRINT(vformat("'%s' has a different scale along each axis, which Superdex doesn't support here. The first one is used for all.", get_name()));
	}
	transform = transform.orthonormalized() * get_studio_to_godot();
	return make_builder(transform, scale.x);
}

void SuperdexActorGroup3D::_create() {
	created = true;
	if (Engine::get_singleton()->is_editor_hint() || !has_source()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() == nullptr) {
		WARN_PRINT_ONCE("Superdex prefabs and robots only move if Superdex is selected as the 3D physics engine in the project settings.");
		return;
	}

	HashMap<String, SuperdexActor3D *> nodes;
	_find_actor_nodes(this, nodes);
	if (nodes.is_empty()) {
		create_actor_nodes();
		_find_actor_nodes(this, nodes);
	}

	LocalVector<SuperdexActorLayout> actors;
	if (!get_layout(actors)) {
		return;
	}
	group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(_get_builder())));
	group->set_updated_callback(callable_mp(this, &SuperdexActorGroup3D::_update_actors));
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
	_update_contact_listeners();

	group_created();

	space = get_world_3d()->get_space();
	SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
	ERR_FAIL_NULL(superdex_space);
	superdex_space->add_object(group);
	SuperdexDebugger3D::show_collisions(this);
}

void SuperdexActorGroup3D::_destroy() {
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
	const LocalVector<ObjectID> nodes = LocalVector<ObjectID>(actor_nodes);
	actor_nodes.clear();
	group.unref();
	for (const ObjectID &id : nodes) {
		SuperdexActor3D *node = ObjectDB::get_instance<SuperdexActor3D>(id);
		if (node != nullptr) {
			node->unbind_actor();
		}
	}
	group_destroyed();
}

void SuperdexActorGroup3D::_update_actors() {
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
	group_updated();

	// The signals can remove any of the nodes, including this one.
	const LocalVector<ObjectID> nodes = LocalVector<ObjectID>(actor_nodes);
	for (const ObjectID &id : nodes) {
		SuperdexActor3D *node = ObjectDB::get_instance<SuperdexActor3D>(id);
		if (node != nullptr && node->is_inside_tree()) {
			node->update_contacts();
		}
	}
}

bool SuperdexActorGroup3D::is_active() const {
	return group.is_valid() && group->is_ready();
}

void SuperdexActorGroup3D::reset() {
	ERR_FAIL_COND_MSG(group.is_null(), "Superdex prefabs and robots can only be reset in the scene tree while the game runs.");
	group->rebuild_actors(_get_builder());
}

void SuperdexActorGroup3D::_notification(int p_what) {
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

void SuperdexActorGroup3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &SuperdexActorGroup3D::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &SuperdexActorGroup3D::get_collision_layer);
	ClassDB::bind_method(D_METHOD("set_contact_monitor", "enabled"), &SuperdexActorGroup3D::set_contact_monitor);
	ClassDB::bind_method(D_METHOD("is_contact_monitor_enabled"), &SuperdexActorGroup3D::is_contact_monitor_enabled);
	ClassDB::bind_method(D_METHOD("create_actor_nodes", "owner"), &SuperdexActorGroup3D::create_actor_nodes, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("get_actor", "path"), &SuperdexActorGroup3D::get_actor);
	ClassDB::bind_method(D_METHOD("is_active"), &SuperdexActorGroup3D::is_active);
	ClassDB::bind_method(D_METHOD("reset"), &SuperdexActorGroup3D::reset);

	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_layer", "get_collision_layer");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "contact_monitor"), "set_contact_monitor", "is_contact_monitor_enabled");

	ADD_SIGNAL(MethodInfo("actor_body_entered", PropertyInfo(Variant::OBJECT, "actor", PROPERTY_HINT_RESOURCE_TYPE, SuperdexActor3D::get_class_static()), PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, Node::get_class_static())));
	ADD_SIGNAL(MethodInfo("actor_body_exited", PropertyInfo(Variant::OBJECT, "actor", PROPERTY_HINT_RESOURCE_TYPE, SuperdexActor3D::get_class_static()), PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, Node::get_class_static())));
}
