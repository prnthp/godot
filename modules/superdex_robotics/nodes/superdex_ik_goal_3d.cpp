/**************************************************************************/
/*  superdex_ik_goal_3d.cpp                                               */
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

#include "superdex_ik_goal_3d.h"

#include "superdex_bot_3d.h"
#include "superdex_bot_ik_3d.h"

#include "core/object/class_db.h"

void SuperdexIKGoal3D::set_link(const String &p_link) {
	link = p_link;
	update_configuration_warnings();
}

void SuperdexIKGoal3D::set_position_stiffness(double p_stiffness) {
	ERR_FAIL_COND(p_stiffness < 0.0);
	position_stiffness = p_stiffness;
}

void SuperdexIKGoal3D::set_rotation_stiffness(double p_stiffness) {
	ERR_FAIL_COND(p_stiffness < 0.0);
	rotation_stiffness = p_stiffness;
}

void SuperdexIKGoal3D::_validate_property(PropertyInfo &p_property) const {
	if (p_property.name == "link") {
		const SuperdexBotIK3D *ik = Object::cast_to<SuperdexBotIK3D>(get_parent());
		const SuperdexBot3D *bot = ik != nullptr ? ik->get_bot() : nullptr;
		if (bot != nullptr && bot->get_bot().is_valid()) {
			p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
			p_property.hint_string = String(",").join(bot->get_bot()->get_link_names());
		}
	}
}

PackedStringArray SuperdexIKGoal3D::get_configuration_warnings() const {
	PackedStringArray warnings = Marker3D::get_configuration_warnings();
	const SuperdexBotIK3D *ik = Object::cast_to<SuperdexBotIK3D>(get_parent());
	if (ik == nullptr) {
		warnings.push_back(RTR("SuperdexIKGoal3D only works as a child of a SuperdexBotIK3D node."));
		return warnings;
	}
	const SuperdexBot3D *bot = ik->get_bot();
	if (bot != nullptr && bot->get_bot().is_valid() && !bot->get_bot()->get_link_names().has(link)) {
		warnings.push_back(RTR("The robot has no link with this name. Set the \"Link\" property to one of its links."));
	}
	return warnings;
}

void SuperdexIKGoal3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &SuperdexIKGoal3D::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &SuperdexIKGoal3D::is_enabled);
	ClassDB::bind_method(D_METHOD("set_link", "link"), &SuperdexIKGoal3D::set_link);
	ClassDB::bind_method(D_METHOD("get_link"), &SuperdexIKGoal3D::get_link);
	ClassDB::bind_method(D_METHOD("set_offset", "offset"), &SuperdexIKGoal3D::set_offset);
	ClassDB::bind_method(D_METHOD("get_offset"), &SuperdexIKGoal3D::get_offset);
	ClassDB::bind_method(D_METHOD("set_position_stiffness", "stiffness"), &SuperdexIKGoal3D::set_position_stiffness);
	ClassDB::bind_method(D_METHOD("get_position_stiffness"), &SuperdexIKGoal3D::get_position_stiffness);
	ClassDB::bind_method(D_METHOD("set_rotation_stiffness", "stiffness"), &SuperdexIKGoal3D::set_rotation_stiffness);
	ClassDB::bind_method(D_METHOD("get_rotation_stiffness"), &SuperdexIKGoal3D::get_rotation_stiffness);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "is_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "link"), "set_link", "get_link");
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "offset", PROPERTY_HINT_NONE, "suffix:m"), "set_offset", "get_offset");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "position_stiffness", PROPERTY_HINT_RANGE, "0,1000,0.1,or_greater"), "set_position_stiffness", "get_position_stiffness");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rotation_stiffness", PROPERTY_HINT_RANGE, "0,100,0.01,or_greater"), "set_rotation_stiffness", "get_rotation_stiffness");
}
