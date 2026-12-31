/**************************************************************************/
/*  superdex_actor_3d.cpp                                                 */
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

#include "superdex_actor_3d.h"

#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/scene_string_names.h"

void SuperdexActor3D::bind_actor(const Ref<SuperdexActorGroup> &p_group, int p_index, real_t p_scale) {
	group = p_group;
	index = p_index;
	actor_scale = p_scale;
	_contact_monitor_changed();
}

void SuperdexActor3D::unbind_actor() {
	group.unref();
	index = -1;
	state = SuperdexActorGroup::ActorState();
	_clear_contacts();
}

void SuperdexActor3D::update_state(const SuperdexActorGroup::ActorState &p_state) {
	state = p_state;
	const Transform3D transform = p_state.transform.scaled_local(Vector3(1, 1, 1) * actor_scale);
	if (get_global_transform() != transform) {
		set_global_transform(transform);
	}
}

bool SuperdexActor3D::is_active() const {
	return group.is_valid() && group->is_ready();
}

SuperdexActor3D::Type SuperdexActor3D::get_type() const {
	return is_active() ? (Type)(group->get_info(index).type + 1) : TYPE_NONE;
}

real_t SuperdexActor3D::get_mass() const {
	return is_active() ? group->get_info(index).mass : 0.0;
}

void SuperdexActor3D::teleport(const Transform3D &p_transform) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	group->set_transform(index, p_transform.orthonormalized());
}

void SuperdexActor3D::set_linear_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	state.linear_velocity = p_velocity;
	group->set_velocity(index, p_velocity, state.angular_velocity);
}

void SuperdexActor3D::set_angular_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_COND_MSG(group.is_null(), "The actor doesn't exist yet. Wait until it's active.");
	state.angular_velocity = p_velocity;
	group->set_velocity(index, state.linear_velocity, p_velocity);
}

#define APPLY(m_method, ...) \
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active."); \
	ERR_FAIL_COND_MSG(get_type() != TYPE_RIGID && get_type() != TYPE_LINK, "This only works on rigid actors and links. Use joint forces for articulations, and central forces or points for deformable actors."); \
	group->m_method(index, __VA_ARGS__);

#define APPLY_CENTRAL(m_method, ...) \
	ERR_FAIL_COND_MSG(!is_active(), "The actor doesn't exist yet. Wait until it's active."); \
	ERR_FAIL_COND_MSG(get_type() == TYPE_ARTICULATED, "Forces and impulses don't work on articulations as a whole. Use one of their links, or joint forces."); \
	group->m_method(index, __VA_ARGS__);

void SuperdexActor3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	APPLY(apply_force, p_force, p_position);
}

void SuperdexActor3D::apply_central_force(const Vector3 &p_force) {
	APPLY_CENTRAL(apply_central_force, p_force);
}

void SuperdexActor3D::apply_torque(const Vector3 &p_torque) {
	APPLY(apply_torque, p_torque);
}

void SuperdexActor3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	APPLY(apply_impulse, p_impulse, p_position);
}

void SuperdexActor3D::apply_central_impulse(const Vector3 &p_impulse) {
	APPLY_CENTRAL(apply_central_impulse, p_impulse);
}

void SuperdexActor3D::apply_torque_impulse(const Vector3 &p_impulse) {
	APPLY(apply_torque_impulse, p_impulse);
}

/* Contacts */

void SuperdexActor3D::_contact_monitor_changed() {
	const bool enabled = contact_monitor || contact_listener.is_valid();
	if (group.is_valid()) {
		group->set_contact_monitor(index, enabled);
	}
	if (!enabled) {
		state.contacts.clear();
		_clear_contacts();
	}
}

void SuperdexActor3D::set_contact_monitor(bool p_enabled) {
	if (contact_monitor == p_enabled) {
		return;
	}
	const HashSet<ObjectID> previous(touching);
	contact_monitor = p_enabled;
	_contact_monitor_changed();
	const ObjectID id = get_instance_id();
	for (const ObjectID &body : previous) {
		_emit_contact(id, true, ObjectID(), body, p_enabled);
	}
}

void SuperdexActor3D::set_contact_listener(ObjectID p_node) {
	if (contact_listener == p_node) {
		return;
	}
	const HashSet<ObjectID> previous(touching);
	const ObjectID previous_listener = contact_listener;
	contact_listener = p_node;
	_contact_monitor_changed();
	const ObjectID id = get_instance_id();
	for (const ObjectID &body : previous) {
		_emit_contact(id, false, previous_listener, body, false);
		_emit_contact(id, false, p_node, body, true);
	}
}

void SuperdexActor3D::_watch_body(ObjectID p_body, bool p_enabled) {
	Node *node = ObjectDB::get_instance<Node>(p_body);
	if (node == nullptr) {
		return;
	}
	const Callable callable = callable_mp(this, &SuperdexActor3D::_body_exiting_tree).bind(p_body);
	if (p_enabled) {
		node->connect(SceneStringName(tree_exiting), callable);
	} else {
		node->disconnect(SceneStringName(tree_exiting), callable);
	}
}

void SuperdexActor3D::_body_exiting_tree(ObjectID p_body) {
	if (touching.erase(p_body)) {
		_watch_body(p_body, false);
		_emit_contact(get_instance_id(), contact_monitor, contact_listener, p_body, false);
	}
}

void SuperdexActor3D::_emit_contact(ObjectID p_actor, bool p_tell_actor, ObjectID p_listener, ObjectID p_body, bool p_entered) {
	SuperdexActor3D *actor = ObjectDB::get_instance<SuperdexActor3D>(p_actor);
	Node *body = ObjectDB::get_instance<Node>(p_body);
	if (actor == nullptr || body == nullptr) {
		return;
	}
	if (p_tell_actor) {
		actor->emit_signal(p_entered ? SceneStringName(body_entered) : SceneStringName(body_exited), body);
	}
	Object *listener = ObjectDB::get_instance(p_listener);
	// The first signal might have removed them.
	actor = ObjectDB::get_instance<SuperdexActor3D>(p_actor);
	body = ObjectDB::get_instance<Node>(p_body);
	if (listener != nullptr && actor != nullptr && body != nullptr) {
		listener->emit_signal(p_entered ? SNAME("actor_body_entered") : SNAME("actor_body_exited"), actor, body);
	}
}

void SuperdexActor3D::_clear_contacts() {
	const HashSet<ObjectID> previous(touching);
	touching.clear();
	for (const ObjectID &id : previous) {
		_watch_body(id, false);
	}
	const ObjectID id = get_instance_id();
	const ObjectID listener = contact_listener;
	const bool tell_actor = contact_monitor;
	for (const ObjectID &body : previous) {
		_emit_contact(id, tell_actor, listener, body, false);
	}
}

void SuperdexActor3D::update_contacts() {
	HashSet<ObjectID> current;
	for (const SuperdexActorGroup::Contact &contact : state.contacts) {
		const Node *node = ObjectDB::get_instance<Node>(contact.collider.id);
		// The results of a step can be older than changes to the scene tree.
		if (node != nullptr && node->is_inside_tree()) {
			current.insert(contact.collider.id);
		}
	}
	LocalVector<Pair<ObjectID, bool>> changes;
	for (const ObjectID &id : touching) {
		if (!current.has(id)) {
			changes.push_back({ id, false });
		}
	}
	for (const ObjectID &id : current) {
		if (!touching.has(id)) {
			changes.push_back({ id, true });
		}
	}
	touching = current;
	for (const Pair<ObjectID, bool> &change : changes) {
		_watch_body(change.first, change.second);
	}
	const ObjectID id = get_instance_id();
	const ObjectID listener = contact_listener;
	const bool tell_actor = contact_monitor;
	for (const Pair<ObjectID, bool> &change : changes) {
		_emit_contact(id, tell_actor, listener, change.first, change.second);
	}
}

TypedArray<Node3D> SuperdexActor3D::get_colliding_bodies() const {
	ERR_FAIL_COND_V_MSG(!contact_monitor && contact_listener.is_null(), TypedArray<Node3D>(), "Enable the contact monitor to find out what the actor touches.");
	TypedArray<Node3D> bodies;
	for (const ObjectID &id : touching) {
		Node3D *node = ObjectDB::get_instance<Node3D>(id);
		if (node != nullptr) {
			bodies.push_back(node);
		}
	}
	return bodies;
}

Vector3 SuperdexActor3D::get_contact_force(Node *p_body) const {
	ERR_FAIL_COND_V_MSG(!contact_monitor && contact_listener.is_null(), Vector3(), "Enable the contact monitor to find out what the actor touches.");
	Vector3 force;
	for (const SuperdexActorGroup::Contact &contact : state.contacts) {
		if (p_body == nullptr || contact.collider.id == p_body->get_instance_id()) {
			force += contact.force;
		}
	}
	return force;
}

TypedArray<Dictionary> SuperdexActor3D::get_contact_points(Node *p_body) const {
	ERR_FAIL_COND_V_MSG(!contact_monitor && contact_listener.is_null(), TypedArray<Dictionary>(), "Enable the contact monitor to find out what the actor touches.");
	TypedArray<Dictionary> points;
	for (const SuperdexActorGroup::Contact &contact : state.contacts) {
		if (p_body != nullptr && contact.collider.id != p_body->get_instance_id()) {
			continue;
		}
		Object *collider = ObjectDB::get_instance(contact.collider.id);
		for (const SuperdexActorGroup::ContactPoint &point : contact.points) {
			Dictionary values;
			values["position"] = point.position;
			values["normal"] = point.normal;
			values["force"] = point.force;
			values["velocity"] = point.velocity;
			values["collider"] = collider;
			values["collider_id"] = contact.collider.id;
			values["rid"] = contact.collider.rid;
			values["shape"] = contact.collider.shape;
			points.push_back(values);
		}
	}
	return points;
}

void SuperdexActor3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_actor_path", "path"), &SuperdexActor3D::set_actor_path);
	ClassDB::bind_method(D_METHOD("get_actor_path"), &SuperdexActor3D::get_actor_path);
	ClassDB::bind_method(D_METHOD("is_active"), &SuperdexActor3D::is_active);
	ClassDB::bind_method(D_METHOD("get_type"), &SuperdexActor3D::get_type);
	ClassDB::bind_method(D_METHOD("get_mass"), &SuperdexActor3D::get_mass);
	ClassDB::bind_method(D_METHOD("teleport", "transform"), &SuperdexActor3D::teleport);
	ClassDB::bind_method(D_METHOD("set_linear_velocity", "velocity"), &SuperdexActor3D::set_linear_velocity);
	ClassDB::bind_method(D_METHOD("get_linear_velocity"), &SuperdexActor3D::get_linear_velocity);
	ClassDB::bind_method(D_METHOD("set_angular_velocity", "velocity"), &SuperdexActor3D::set_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_angular_velocity"), &SuperdexActor3D::get_angular_velocity);
	ClassDB::bind_method(D_METHOD("apply_force", "force", "position"), &SuperdexActor3D::apply_force, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_central_force", "force"), &SuperdexActor3D::apply_central_force);
	ClassDB::bind_method(D_METHOD("apply_torque", "torque"), &SuperdexActor3D::apply_torque);
	ClassDB::bind_method(D_METHOD("apply_impulse", "impulse", "position"), &SuperdexActor3D::apply_impulse, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_central_impulse", "impulse"), &SuperdexActor3D::apply_central_impulse);
	ClassDB::bind_method(D_METHOD("apply_torque_impulse", "impulse"), &SuperdexActor3D::apply_torque_impulse);

	ClassDB::bind_method(D_METHOD("set_contact_monitor", "enabled"), &SuperdexActor3D::set_contact_monitor);
	ClassDB::bind_method(D_METHOD("is_contact_monitor_enabled"), &SuperdexActor3D::is_contact_monitor_enabled);
	ClassDB::bind_method(D_METHOD("get_colliding_bodies"), &SuperdexActor3D::get_colliding_bodies);
	ClassDB::bind_method(D_METHOD("get_contact_force", "body"), &SuperdexActor3D::get_contact_force, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("get_contact_points", "body"), &SuperdexActor3D::get_contact_points, DEFVAL(Variant()));

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "actor_path"), "set_actor_path", "get_actor_path");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "contact_monitor"), "set_contact_monitor", "is_contact_monitor_enabled");

	ADD_SIGNAL(MethodInfo("body_entered", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, Node::get_class_static())));
	ADD_SIGNAL(MethodInfo("body_exited", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_RESOURCE_TYPE, Node::get_class_static())));

	BIND_ENUM_CONSTANT(TYPE_NONE);
	BIND_ENUM_CONSTANT(TYPE_RIGID);
	BIND_ENUM_CONSTANT(TYPE_SOFT);
	BIND_ENUM_CONSTANT(TYPE_ARTICULATED);
	BIND_ENUM_CONSTANT(TYPE_SHELL);
	BIND_ENUM_CONSTANT(TYPE_ROD);
	BIND_ENUM_CONSTANT(TYPE_LINK);
}
