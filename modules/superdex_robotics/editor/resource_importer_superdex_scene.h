/**************************************************************************/
/*  resource_importer_superdex_scene.h                                    */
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

#include "core/io/resource_importer.h"

class Node3D;

// Imports scenes from SuperDex Studio, which consist of robots and a prefab for their surroundings.
class ResourceImporterSuperdexScene : public ResourceImporter {
	GDCLASS(ResourceImporterSuperdexScene, ResourceImporter);

public:
	// Returns null if it fails, and adds the files that were used.
	static Node3D *load_scene(const String &p_path, bool p_all_bots, bool p_apply_settings, PackedStringArray &r_files);

	virtual String get_importer_name() const override { return "superdex_scene"; }
	virtual String get_visible_name() const override { return "Superdex Scene"; }
	virtual void get_recognized_extensions(List<String> *p_extensions) const override { p_extensions->push_back("superdex_scene"); }
	virtual String get_save_extension() const override { return "scn"; }
	virtual String get_resource_type() const override { return "PackedScene"; }
	// Has to increase when the nodes change, so that files are imported again.
	virtual int get_format_version() const override { return 1; }
	// Models have to be imported first.
	virtual int get_import_order() const override { return IMPORT_ORDER_SCENE + 1; }

	virtual void get_import_options(const String &p_path, List<ImportOption> *r_options, int p_preset = 0) const override;
	virtual bool get_option_visibility(const String &p_path, const String &p_option, const HashMap<StringName, Variant> &p_options) const override { return true; }
	virtual Error import(ResourceUID::ID p_source_id, const String &p_source_file, const String &p_save_path, const HashMap<StringName, Variant> &p_options, List<String> *r_platform_variants, List<String> *r_gen_files = nullptr, Variant *r_metadata = nullptr) override;
	virtual bool are_import_settings_valid(const String &p_path, const Dictionary &p_meta) const override;
};
