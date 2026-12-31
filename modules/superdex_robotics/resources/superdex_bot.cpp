/**************************************************************************/
/*  superdex_bot.cpp                                                      */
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

#include "superdex_bot.h"

#include "../misc/superdex_bot_loader.h"

#include "core/object/class_db.h"

Error SuperdexBot::load_file(const String &p_path) {
	SuperdexBotLoader::ImportedBot bot;
	const Error error = SuperdexBotLoader::import_file(p_path, bot);
	if (error != OK) {
		return error;
	}
	json = bot.json;
	models = bot.models;
	root_path = bot.root_path;
	source_files = bot.source_files;
	loader.unref();
	emit_changed();
	return OK;
}

Ref<SuperdexBotLoader> SuperdexBot::get_loader() {
	if (loader.is_null()) {
		loader = Ref<SuperdexBotLoader>(memnew(SuperdexBotLoader(json, models.duplicate())));
	}
	return Ref<SuperdexBotLoader>(static_cast<SuperdexBotLoader *>(loader.ptr()));
}

String SuperdexBot::get_bot_name() {
	return is_empty() ? String() : get_loader()->get_name();
}

PackedStringArray SuperdexBot::get_link_names() {
	return is_empty() ? PackedStringArray() : get_loader()->get_link_names();
}

PackedStringArray SuperdexBot::get_joint_names() {
	return is_empty() ? PackedStringArray() : get_loader()->get_joint_names();
}

PackedFloat64Array SuperdexBot::get_default_pose() {
	return is_empty() ? PackedFloat64Array() : get_loader()->get_default_pose();
}

void SuperdexBot::set_json(const String &p_json) {
	json = p_json;
	loader.unref();
	emit_changed();
}

void SuperdexBot::set_models(const Dictionary &p_models) {
	models = p_models;
	loader.unref();
	emit_changed();
}

void SuperdexBot::_bind_methods() {
	ClassDB::bind_method(D_METHOD("load_file", "path"), &SuperdexBot::load_file);
	ClassDB::bind_method(D_METHOD("is_empty"), &SuperdexBot::is_empty);
	ClassDB::bind_method(D_METHOD("get_bot_name"), &SuperdexBot::get_bot_name);
	ClassDB::bind_method(D_METHOD("get_link_names"), &SuperdexBot::get_link_names);
	ClassDB::bind_method(D_METHOD("get_joint_names"), &SuperdexBot::get_joint_names);
	ClassDB::bind_method(D_METHOD("get_default_pose"), &SuperdexBot::get_default_pose);

	ClassDB::bind_method(D_METHOD("_set_json", "json"), &SuperdexBot::set_json);
	ClassDB::bind_method(D_METHOD("_get_json"), &SuperdexBot::get_json);
	ClassDB::bind_method(D_METHOD("_set_models", "models"), &SuperdexBot::set_models);
	ClassDB::bind_method(D_METHOD("_get_models"), &SuperdexBot::get_models);
	ClassDB::bind_method(D_METHOD("_set_root_path", "path"), &SuperdexBot::set_root_path);
	ClassDB::bind_method(D_METHOD("_get_root_path"), &SuperdexBot::get_root_path);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "root_path", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_root_path", "_get_root_path");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "json", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_json", "_get_json");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "models", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "_set_models", "_get_models");
}
