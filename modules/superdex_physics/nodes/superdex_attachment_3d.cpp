/**************************************************************************/
/*  superdex_attachment_3d.cpp                                            */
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

#include "superdex_attachment_3d.h"

#include "../superdex_physics_server_3d.h"
#include "superdex_articulation_3d.h"
#include "superdex_deformable_3d.h"

#include "core/config/engine.h"
#include "core/object/class_db.h"
#include "scene/3d/physics/physics_body_3d.h"
#include "scene/resources/3d/world_3d.h"

/* Simulation */

void SuperdexAttachment3D::_create() {
	if (Engine::get_singleton()->is_editor_hint() || attachment.is_valid()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() == nullptr) {
		WARN_PRINT_ONCE("Superdex attachments only work if Superdex is selected as the 3D physics engine in the project settings.");
		return;
	}
	space = get_world_3d()->get_space();
	SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
	ERR_FAIL_NULL(superdex_space);
	attachment.instantiate();
	_select_again();
	superdex_space->add_object(attachment);
	set_physics_process_internal(true);
}

void SuperdexAttachment3D::_destroy() {
	set_physics_process_internal(false);
	if (attachment.is_null()) {
		return;
	}
	if (SuperdexPhysicsServer3D::get_singleton() != nullptr) {
		SuperdexSpace3D *superdex_space = SuperdexPhysicsServer3D::get_singleton()->get_space(space);
		if (superdex_space != nullptr) {
			superdex_space->remove_object(attachment);
		}
	}
	attachment.unref();
	settings.deformable.unref();
	settings.group.unref();
	settings.body = RID();
}

void SuperdexAttachment3D::_select_again() {
	settings.selection++;
}

void SuperdexAttachment3D::_update_settings() {
	settings.deformable.unref();
	settings.group.unref();
	settings.body = RID();
	settings.transform = get_global_transform().orthonormalized();

	const SuperdexDeformable3D *deformable_node = Object::cast_to<SuperdexDeformable3D>(get_node_or_null(deformable));
	const Node3D *target_node = Object::cast_to<Node3D>(get_node_or_null(target));
	const ObjectID new_deformable_id = deformable_node != nullptr ? deformable_node->get_instance_id() : ObjectID();
	const ObjectID new_target_id = target_node != nullptr ? target_node->get_instance_id() : ObjectID();
	if (new_deformable_id != deformable_id || new_target_id != target_id) {
		deformable_id = new_deformable_id;
		target_id = new_target_id;
		_select_again();
	}

	bool has_target = target.is_empty();
	if (const SuperdexActor3D *actor = Object::cast_to<SuperdexActor3D>(target_node)) {
		has_target = actor->get_group().is_valid() && actor->get_world_3d() == get_world_3d();
		settings.group = actor->get_group();
		settings.group_index = actor->get_actor_index();
	} else if (const PhysicsBody3D *body = Object::cast_to<PhysicsBody3D>(target_node)) {
		has_target = body->is_inside_tree() && body->get_world_3d() == get_world_3d();
		settings.body = body->get_rid();
	}
	if (enabled && has_target && deformable_node != nullptr && deformable_node->is_inside_tree() && deformable_node->get_world_3d() == get_world_3d()) {
		settings.deformable = deformable_node->get_group();
		settings.deformable_index = deformable_node->get_actor_index();
	}
	attachment->set_settings(settings);
}

void SuperdexAttachment3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_WORLD: {
			_create();
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			_destroy();
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			// Right before the next step starts.
			if (attachment.is_valid()) {
				_update_settings();
			}
		} break;
	}
}

/* Settings */

void SuperdexAttachment3D::set_enabled(bool p_enabled) {
	if (enabled != p_enabled) {
		enabled = p_enabled;
		_select_again();
	}
}

void SuperdexAttachment3D::set_deformable(const NodePath &p_path) {
	if (deformable != p_path) {
		deformable = p_path;
		_select_again();
		update_configuration_warnings();
	}
}

void SuperdexAttachment3D::set_target(const NodePath &p_path) {
	if (target != p_path) {
		target = p_path;
		_select_again();
		update_configuration_warnings();
	}
}

void SuperdexAttachment3D::set_points(const PackedInt32Array &p_points) {
	if (settings.points != p_points) {
		settings.points = p_points;
		_select_again();
	}
}

void SuperdexAttachment3D::set_radius(real_t p_radius) {
	ERR_FAIL_COND(!Math::is_finite(p_radius) || p_radius < 0.0);
	if (settings.radius != p_radius) {
		settings.radius = p_radius;
		_select_again();
	}
}

void SuperdexAttachment3D::set_stiffness(real_t p_stiffness) {
	ERR_FAIL_COND(!Math::is_finite(p_stiffness) || p_stiffness <= 0.0);
	settings.stiffness = p_stiffness;
}

void SuperdexAttachment3D::set_damping(real_t p_damping) {
	ERR_FAIL_COND(!Math::is_finite(p_damping) || p_damping < 0.0);
	settings.damping = p_damping;
}

void SuperdexAttachment3D::set_max_force(real_t p_force) {
	ERR_FAIL_COND(!Math::is_finite(p_force) || p_force < 0.0);
	settings.max_force = p_force;
}

void SuperdexAttachment3D::set_keep_direction(bool p_enabled) {
	settings.keep_direction = p_enabled;
}

void SuperdexAttachment3D::set_exclude_nodes_from_collision(bool p_enabled) {
	settings.exclude_collision = p_enabled;
}

/* State */

bool SuperdexAttachment3D::is_attached() const {
	return !get_attached_points().is_empty();
}

PackedInt32Array SuperdexAttachment3D::get_attached_points() const {
	if (!enabled || attachment.is_null()) {
		return PackedInt32Array();
	}
	const SuperdexAttachment::State state = attachment->get_state();
	// The latest results can be from before it changed.
	return state.selection == settings.selection ? state.points : PackedInt32Array();
}

Vector3 SuperdexAttachment3D::get_force() const {
	if (!enabled || attachment.is_null()) {
		return Vector3();
	}
	const SuperdexAttachment::State state = attachment->get_state();
	return state.selection == settings.selection ? state.force : Vector3();
}

PackedStringArray SuperdexAttachment3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (!is_inside_tree()) {
		return warnings;
	}
	if (Object::cast_to<SuperdexDeformable3D>(get_node_or_null(deformable)) == nullptr) {
		warnings.push_back(RTR("There's nothing to attach. Set Deformable to a SuperdexShell3D, SuperdexRod3D, SuperdexSoft3D or SuperdexDeformable3D."));
	}
	const Node *target_node = get_node_or_null(target);
	if (Object::cast_to<SuperdexArticulation3D>(target_node) != nullptr) {
		warnings.push_back(RTR("Articulations have no place of their own to attach something to. Set Target to one of their links."));
	} else if (!target.is_empty() && Object::cast_to<PhysicsBody3D>(target_node) == nullptr && Object::cast_to<SuperdexActor3D>(target_node) == nullptr) {
		warnings.push_back(RTR("Target has to be a physics body or a SuperdexActor3D. Leave it empty to attach the points to this node."));
	}
	if (target_node != nullptr && target_node == get_node_or_null(deformable)) {
		warnings.push_back(RTR("A deformable actor can't be attached to itself."));
	}
	return warnings;
}

void SuperdexAttachment3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &SuperdexAttachment3D::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &SuperdexAttachment3D::is_enabled);
	ClassDB::bind_method(D_METHOD("set_deformable", "path"), &SuperdexAttachment3D::set_deformable);
	ClassDB::bind_method(D_METHOD("get_deformable"), &SuperdexAttachment3D::get_deformable);
	ClassDB::bind_method(D_METHOD("set_target", "path"), &SuperdexAttachment3D::set_target);
	ClassDB::bind_method(D_METHOD("get_target"), &SuperdexAttachment3D::get_target);
	ClassDB::bind_method(D_METHOD("set_points", "points"), &SuperdexAttachment3D::set_points);
	ClassDB::bind_method(D_METHOD("get_points"), &SuperdexAttachment3D::get_points);
	ClassDB::bind_method(D_METHOD("set_radius", "radius"), &SuperdexAttachment3D::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &SuperdexAttachment3D::get_radius);
	ClassDB::bind_method(D_METHOD("set_stiffness", "stiffness"), &SuperdexAttachment3D::set_stiffness);
	ClassDB::bind_method(D_METHOD("get_stiffness"), &SuperdexAttachment3D::get_stiffness);
	ClassDB::bind_method(D_METHOD("set_damping", "damping"), &SuperdexAttachment3D::set_damping);
	ClassDB::bind_method(D_METHOD("get_damping"), &SuperdexAttachment3D::get_damping);
	ClassDB::bind_method(D_METHOD("set_max_force", "force"), &SuperdexAttachment3D::set_max_force);
	ClassDB::bind_method(D_METHOD("get_max_force"), &SuperdexAttachment3D::get_max_force);
	ClassDB::bind_method(D_METHOD("set_keep_direction", "enabled"), &SuperdexAttachment3D::set_keep_direction);
	ClassDB::bind_method(D_METHOD("is_keeping_direction"), &SuperdexAttachment3D::is_keeping_direction);
	ClassDB::bind_method(D_METHOD("set_exclude_nodes_from_collision", "enabled"), &SuperdexAttachment3D::set_exclude_nodes_from_collision);
	ClassDB::bind_method(D_METHOD("get_exclude_nodes_from_collision"), &SuperdexAttachment3D::get_exclude_nodes_from_collision);
	ClassDB::bind_method(D_METHOD("is_attached"), &SuperdexAttachment3D::is_attached);
	ClassDB::bind_method(D_METHOD("get_attached_points"), &SuperdexAttachment3D::get_attached_points);
	ClassDB::bind_method(D_METHOD("get_force"), &SuperdexAttachment3D::get_force);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "deformable", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "SuperdexDeformable3D"), "set_deformable", "get_deformable");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "target", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysicsBody3D,SuperdexActor3D"), "set_target", "get_target");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "exclude_nodes_from_collision"), "set_exclude_nodes_from_collision", "get_exclude_nodes_from_collision");
	ADD_GROUP("Points", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0,1,0.001,or_greater,suffix:m"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "points"), "set_points", "get_points");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "keep_direction"), "set_keep_direction", "is_keeping_direction");
	ADD_GROUP("Strength", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "stiffness", PROPERTY_HINT_RANGE, "1,1000000,1,exp,or_greater,suffix:N/m"), "set_stiffness", "get_stiffness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damping", PROPERTY_HINT_RANGE, "0,1000,0.01,exp,or_greater,suffix:N\u22c5s/m"), "set_damping", "get_damping");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_force", PROPERTY_HINT_RANGE, "0,1000,0.01,or_greater,suffix:N"), "set_max_force", "get_max_force");
}
