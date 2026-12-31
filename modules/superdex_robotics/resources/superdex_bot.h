/**************************************************************************/
/*  superdex_bot.h                                                        */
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

#include "core/io/resource.h"

class SuperdexBotLoader;

// A robot from SuperDex Studio. Robots that are made of others are stored as one.
class SuperdexBot : public Resource {
	GDCLASS(SuperdexBot, Resource);
	OBJ_SAVE_TYPE(SuperdexBot);
	RES_BASE_EXTENSION("sdbot");

	String json;
	// The contents of `.mochi.h5` files, by their path relative to the root folder.
	Dictionary models;
	// The root folder if it's in the project, to find models that are only for rendering.
	String root_path;
	PackedStringArray source_files;
	Ref<RefCounted> loader;

protected:
	static void _bind_methods();

	void set_json(const String &p_json);
	String get_json() const { return json; }
	void set_models(const Dictionary &p_models);
	Dictionary get_models() const { return models; }
	void set_root_path(const String &p_path) { root_path = p_path; }

public:
	String get_root_path() const { return root_path; }
	PackedByteArray get_model_data(const String &p_path) const { return models.get(p_path, PackedByteArray()); }
	// Everything that was read, including the file itself. Only known right after loading it.
	PackedStringArray get_source_files() const { return source_files; }

	// Also reads everything that it refers to. The file has to be on disk, so this doesn't work with files
	// in the resource pack of an exported project.
	Error load_file(const String &p_path);
	bool is_empty() const { return json.is_empty(); }

	Ref<SuperdexBotLoader> get_loader();
	String get_bot_name();
	PackedStringArray get_link_names();
	// With one entry for each degree of freedom. Those of the base aren't part of it.
	PackedStringArray get_joint_names();
	PackedFloat64Array get_default_pose();
};
