/**************************************************************************/
/*  superdex_bot_controller.cpp                                           */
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

#include "superdex_bot_controller.h"

#include "core/io/file_access.h"
#include "core/io/json.h"
#include "core/object/class_db.h"

void SuperdexBotController::set_controller_name(const String &p_name) {
	controller_name = p_name;
	emit_changed();
}

void SuperdexBotController::set_type(const String &p_type) {
	type = p_type;
	emit_changed();
}

void SuperdexBotController::set_parameters(const Dictionary &p_parameters) {
	parameters = p_parameters;
	emit_changed();
}

void SuperdexBotController::set_init_arguments(const Dictionary &p_arguments) {
	init_arguments = p_arguments;
	emit_changed();
}

Error SuperdexBotController::load_file(const String &p_path) {
	Error error;
	const String text = FileAccess::get_file_as_string(p_path, &error);
	ERR_FAIL_COND_V_MSG(error != OK, error, vformat("Failed to open '%s'.", p_path));
	const Variant content = JSON::parse_string(text);
	ERR_FAIL_COND_V_MSG(content.get_type() != Variant::DICTIONARY, ERR_PARSE_ERROR, vformat("'%s' isn't valid JSON.", p_path));
	const Dictionary settings = content;
	String new_type;
	if (settings.has("poseControllerParams")) {
		new_type = "MOCHI_ARTICULATED_POSE";
	} else if (settings.has("Kp_p")) {
		new_type = "BASIC_OSC_PD";
	} else if (settings.has("Kp")) {
		new_type = "BASIC_JSC_PD";
	}
	ERR_FAIL_COND_V_MSG(new_type.is_empty(), ERR_FILE_UNRECOGNIZED, vformat("'%s' has settings for an unknown type of controller.", p_path));
	type = new_type;
	parameters = settings;
	emit_changed();
	return OK;
}

void SuperdexBotController::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_controller_name", "name"), &SuperdexBotController::set_controller_name);
	ClassDB::bind_method(D_METHOD("get_controller_name"), &SuperdexBotController::get_controller_name);
	ClassDB::bind_method(D_METHOD("set_type", "type"), &SuperdexBotController::set_type);
	ClassDB::bind_method(D_METHOD("get_type"), &SuperdexBotController::get_type);
	ClassDB::bind_method(D_METHOD("set_parameters", "parameters"), &SuperdexBotController::set_parameters);
	ClassDB::bind_method(D_METHOD("get_parameters"), &SuperdexBotController::get_parameters);
	ClassDB::bind_method(D_METHOD("set_init_arguments", "arguments"), &SuperdexBotController::set_init_arguments);
	ClassDB::bind_method(D_METHOD("get_init_arguments"), &SuperdexBotController::get_init_arguments);
	ClassDB::bind_method(D_METHOD("load_file", "path"), &SuperdexBotController::load_file);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "controller_name"), "set_controller_name", "get_controller_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "type", PROPERTY_HINT_ENUM_SUGGESTION, "BASIC_JSC_PD,BASIC_OSC_PD,MOCHI_ARTICULATED_POSE"), "set_type", "get_type");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "parameters"), "set_parameters", "get_parameters");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "init_arguments"), "set_init_arguments", "get_init_arguments");
}
