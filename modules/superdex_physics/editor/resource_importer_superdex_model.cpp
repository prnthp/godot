/**************************************************************************/
/*  resource_importer_superdex_model.cpp                                  */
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

#include "resource_importer_superdex_model.h"

#include "../resources/superdex_model.h"

#include "core/io/resource_saver.h"

void ResourceImporterSuperdexModel::get_import_options(const String &p_path, List<ImportOption> *r_options, int p_preset) const {
	r_options->push_back(ImportOption(PropertyInfo(Variant::BOOL, "convert_to_y_up"), true));
	r_options->push_back(ImportOption(PropertyInfo(Variant::INT, "sdf/bake", PROPERTY_HINT_ENUM, "Never,If Missing,Always", PROPERTY_USAGE_DEFAULT | PROPERTY_USAGE_UPDATE_ALL_IF_MODIFIED), 1));
	r_options->push_back(ImportOption(PropertyInfo(Variant::FLOAT, "sdf/cell_size", PROPERTY_HINT_RANGE, "0,1,0.0001,or_greater,suffix:m"), 0.0));
	r_options->push_back(ImportOption(PropertyInfo(Variant::FLOAT, "sdf/relative_cell_size", PROPERTY_HINT_RANGE, "0.05,2,0.01,or_greater"), SuperdexModel::DEFAULT_RELATIVE_CELL_SIZE));
}

bool ResourceImporterSuperdexModel::get_option_visibility(const String &p_path, const String &p_option, const HashMap<StringName, Variant> &p_options) const {
	return !p_option.ends_with("cell_size") || (int)p_options["sdf/bake"] != 0;
}

Error ResourceImporterSuperdexModel::import(ResourceUID::ID p_source_id, const String &p_source_file, const String &p_save_path, const HashMap<StringName, Variant> &p_options, List<String> *r_platform_variants, List<String> *r_gen_files, Variant *r_metadata) {
	Ref<SuperdexModel> model;
	model.instantiate();
	Error error = model->load_file(p_source_file, p_options["convert_to_y_up"]);
	if (error != OK) {
		return error;
	}

	// Only surfaces can have an SDF. Volumes and lines are for soft bodies and rods.
	const int bake = p_options["sdf/bake"];
	if (model->get_element_type() == SuperdexModel::ELEMENT_TRIANGLES && (bake == 2 || (bake == 1 && !model->has_sdf()))) {
		model->set_relative_cell_size(p_options["sdf/relative_cell_size"]);
		error = model->bake_sdf(p_options["sdf/cell_size"]);
		ERR_FAIL_COND_V_MSG(error != OK, error, vformat("Failed to bake an SDF for '%s'.", p_source_file));
	}
	return ResourceSaver::save(model, p_save_path + ".res", ResourceSaver::FLAG_COMPRESS);
}
