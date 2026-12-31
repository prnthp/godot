/**************************************************************************/
/*  superdex_prefab.h                                                     */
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

class SuperdexPrefabLoader;

class SuperdexPrefab : public Resource {
	GDCLASS(SuperdexPrefab, Resource);
	OBJ_SAVE_TYPE(SuperdexPrefab);
	RES_BASE_EXTENSION("sdprefab");

	// By their path relative to the root folder.
	Dictionary prefabs; // JSON.
	Dictionary models; // The contents of `.mochi.h5` files.
	String main_path;
	// The root folder if it's in the project, to find models that are only for rendering.
	String root_path;
	Ref<RefCounted> loader;

protected:
	static void _bind_methods();

	void set_prefabs(const Dictionary &p_prefabs);
	Dictionary get_prefabs() const { return prefabs; }
	void set_models(const Dictionary &p_models);
	Dictionary get_models() const { return models; }
	void set_main_path(const String &p_path);
	String get_main_path() const { return main_path; }
	void set_root_path(const String &p_path) { root_path = p_path; }

public:
	String get_root_path() const { return root_path; }
	PackedByteArray get_model_data(const String &p_path) const { return models.get(p_path, PackedByteArray()); }
	// All files that were read, including the prefab itself.
	PackedStringArray get_source_files() const;

	// Also reads everything that it refers to. Paths in prefabs can be relative to the root folder, which
	// is the closest one with a `.superdex_root` file if it's empty.
	Error load_file(const String &p_path, const String &p_root = String());
	bool is_empty() const { return prefabs.is_empty(); }

	Ref<SuperdexPrefabLoader> get_loader();
	PackedStringArray get_actor_paths();

	static String find_root(const String &p_path);
};
