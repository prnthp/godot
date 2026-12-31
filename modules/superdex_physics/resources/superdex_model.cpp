/**************************************************************************/
/*  superdex_model.cpp                                                    */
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

#include "superdex_model.h"

#include "../misc/superdex_conversions.h"
#include "../misc/superdex_model_utils.h"
#include "../shapes/superdex_shape_3d.h"

#include "core/io/file_access.h"
#include "core/object/class_db.h"
#include "scene/resources/3d/shape_3d.h"
#include "scene/resources/surface_tool.h"
#include "servers/physics_3d/physics_server_3d.h"

#include <mochi_physics/utils/mochi_model_utils.h>

static PackedVector3Array get_faces(const SuperdexTriMesh &p_mesh) {
	PackedVector3Array faces;
	faces.resize(p_mesh.indices.size());
	Vector3 *faces_ptr = faces.ptrw();
	for (uint32_t i = 0; i + 2 < p_mesh.indices.size(); i += 3) {
		// Godot's triangles are clockwise.
		faces_ptr[i] = p_mesh.vertices[p_mesh.indices[i]];
		faces_ptr[i + 1] = p_mesh.vertices[p_mesh.indices[i + 2]];
		faces_ptr[i + 2] = p_mesh.vertices[p_mesh.indices[i + 1]];
	}
	return faces;
}

void SuperdexModel::set_data(const PackedByteArray &p_data) {
	data = p_data;
	emit_changed();
	notify_property_list_changed();
}

Vector3 SuperdexModel::get_default_sdf_resolution_delta(SDFResolutionMode p_mode) {
	switch (p_mode) {
		case SDF_RESOLUTION_LARGEST_AXIS:
		case SDF_RESOLUTION_SMALLEST_AXIS:
		case SDF_RESOLUTION_MEAN_AXIS:
			return Vector3(0.02, 0.02, 0.02);
		case SDF_RESOLUTION_EXPLICIT:
			return Vector3(0.01, 0.01, 0.01);
		default:
			return Vector3(0.5, 0.5, 0.5);
	}
}

void SuperdexModel::set_sdf_resolution_mode(SDFResolutionMode p_mode) {
	ERR_FAIL_INDEX(p_mode, SDF_RESOLUTION_MAX);
	sdf_resolution_mode = p_mode;
	notify_property_list_changed();
}

void SuperdexModel::set_sdf_resolution_delta(const Vector3 &p_delta) {
	ERR_FAIL_COND_MSG(!p_delta.is_finite() || p_delta[p_delta.min_axis_index()] <= 0.0, "The resolution delta of an SDF must be positive along each axis.");
	sdf_resolution_delta = p_delta;
}

void SuperdexModel::set_sdf_boundary_padding(real_t p_padding) {
	ERR_FAIL_COND_MSG(!Math::is_finite(p_padding) || p_padding < 0.0, "The boundary padding of an SDF can't be negative.");
	sdf_boundary_padding = p_padding;
}

void SuperdexModel::set_sdf_min_grid_resolution(const Vector3i &p_resolution) {
	ERR_FAIL_COND_MSG(p_resolution[p_resolution.min_axis_index()] < 1, "The grid of an SDF needs at least one cell along each axis.");
	sdf_min_grid_resolution = p_resolution;
}

void SuperdexModel::_use_cell_size(real_t p_cell_size) {
	if (p_cell_size > 0.0) {
		set_sdf_resolution_delta(Vector3(p_cell_size, p_cell_size, p_cell_size));
		set_sdf_resolution_mode(SDF_RESOLUTION_EXPLICIT);
	}
}

static bool bake_model(const SuperdexModel *p_settings, real_t p_cell_size, mochi::ModelData &r_model) {
	ERR_FAIL_COND_V_MSG(!Math::is_finite(p_cell_size) || p_cell_size < 0.0, false, "The cell size of an SDF can't be negative.");
	mochi::GridSdfParams params;
	params.resolutionMode = (mochi::GridSdfResolutionMode)p_settings->get_sdf_resolution_mode();
	params.resolutionDelta = to_superdex(p_settings->get_sdf_resolution_delta());
	if (p_cell_size > 0.0) {
		params.resolutionMode = mochi::GridSdfResolutionMode::Explicit;
		params.resolutionDelta = to_superdex(Vector3(p_cell_size, p_cell_size, p_cell_size));
	}
	params.boundaryPaddingDist = (mochi::real)p_settings->get_sdf_boundary_padding();
	const Vector3i min_resolution = p_settings->get_sdf_min_grid_resolution();
	params.minGridResolution = { min_resolution.x, min_resolution.y, min_resolution.z };
	return SuperdexModelUtils::bake_sdf(r_model, params);
}

Error SuperdexModel::create_from_faces(const PackedVector3Array &p_faces, real_t p_cell_size) {
	const SuperdexTriMesh mesh = SuperdexMeshBuilder::build_from_faces(p_faces);
	ERR_FAIL_COND_V_MSG(mesh.indices.is_empty(), ERR_INVALID_DATA, "Can't create a Superdex model without triangles.");
	mochi::ModelData model = SuperdexModelUtils::from_mesh(mesh);
	if (!bake_model(this, p_cell_size, model)) {
		return FAILED;
	}
	const PackedByteArray new_data = SuperdexModelUtils::save(model);
	ERR_FAIL_COND_V(new_data.is_empty(), FAILED);
	_use_cell_size(p_cell_size);
	set_data(new_data);
	return OK;
}

Error SuperdexModel::create_from_mesh(const Ref<Mesh> &p_mesh, real_t p_cell_size) {
	ERR_FAIL_COND_V(p_mesh.is_null(), ERR_INVALID_PARAMETER);
	PackedVector3Array faces;
	for (const Face3 &face : p_mesh->get_faces()) {
		for (const Vector3 &vertex : face.vertex) {
			faces.push_back(vertex);
		}
	}
	return create_from_faces(faces, p_cell_size);
}

PackedVector3Array SuperdexModel::get_shape_faces(const Ref<Shape3D> &p_shape, const Vector3 &p_scale) {
	ERR_FAIL_COND_V(p_shape.is_null(), PackedVector3Array());
	const PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	SuperdexShape3D shape(server->shape_get_type(p_shape->get_rid()));
	shape.set_data(server->shape_get_data(p_shape->get_rid()));
	const Ref<SuperdexGeometry> geometry = shape.get_geometry(p_scale);
	return geometry.is_valid() ? get_faces(geometry->get_mesh()) : PackedVector3Array();
}

bool SuperdexModel::needs_baking(const Ref<Shape3D> &p_shape, const Vector3 &p_scale) {
	ERR_FAIL_COND_V(p_shape.is_null(), false);
	const PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	SuperdexShape3D shape(server->shape_get_type(p_shape->get_rid()));
	shape.set_data(server->shape_get_data(p_shape->get_rid()));
	const Ref<SuperdexGeometry> geometry = shape.get_geometry(p_scale);
	return geometry.is_valid() && geometry->needs_baking();
}

Error SuperdexModel::create_from_shape(const Ref<Shape3D> &p_shape, real_t p_cell_size) {
	ERR_FAIL_COND_V(p_shape.is_null(), ERR_INVALID_PARAMETER);
	return create_from_faces(get_shape_faces(p_shape), p_cell_size);
}

Error SuperdexModel::load_file(const String &p_path, bool p_convert_to_y_up) {
	Error error;
	PackedByteArray new_data = FileAccess::get_file_as_bytes(p_path, &error);
	ERR_FAIL_COND_V_MSG(error != OK, error, vformat("Failed to open '%s'.", p_path));
	mochi::ModelData model;
	ERR_FAIL_COND_V_MSG(!SuperdexModelUtils::load(new_data, model), ERR_FILE_UNRECOGNIZED, vformat("'%s' is not a model from SuperDex Studio.", p_path));

	if (p_convert_to_y_up) {
		// A quarter turn doesn't need the SDF to be baked again.
		mochi::Error bake_error;
		mochi::model_utils::BakeTransform(model, mochi::Real3{ 1, 1, 1 }, to_superdex(Transform3D(Basis(Vector3(1, 0, 0), -Math::PI / 2))), bake_error);
		ERR_FAIL_COND_V_MSG(!bake_error.IsOK(), FAILED, vformat("Failed to rotate '%s': %s", p_path, bake_error.GetDescription()));
		new_data = SuperdexModelUtils::save(model);
		ERR_FAIL_COND_V(new_data.is_empty(), FAILED);
	}
	set_data(new_data);
	return OK;
}

Error SuperdexModel::save_file(const String &p_path) const {
	ERR_FAIL_COND_V(data.is_empty(), ERR_UNCONFIGURED);
	Error error;
	Ref<FileAccess> file = FileAccess::open(p_path, FileAccess::WRITE, &error);
	ERR_FAIL_COND_V_MSG(error != OK, error, vformat("Failed to write '%s'.", p_path));
	return file->store_buffer(data) ? OK : ERR_FILE_CANT_WRITE;
}

Error SuperdexModel::bake_sdf(real_t p_cell_size) {
	mochi::ModelData model;
	ERR_FAIL_COND_V(data.is_empty(), ERR_UNCONFIGURED);
	if (!SuperdexModelUtils::load(data, model) || !bake_model(this, p_cell_size, model)) {
		return FAILED;
	}
	_use_cell_size(p_cell_size);
	set_data(SuperdexModelUtils::save(model));
	return OK;
}

void SuperdexModel::_bake_pressed() {
	if (source_mesh.is_valid()) {
		create_from_mesh(source_mesh);
	} else {
		bake_sdf();
	}
}

real_t SuperdexModel::get_sdf_cell_size() const {
	mochi::ModelData model;
	return !data.is_empty() && SuperdexModelUtils::load(data, model) ? SuperdexModelUtils::get_sdf_cell_size(model) : 0.0;
}

Vector3i SuperdexModel::get_sdf_grid_resolution() const {
	mochi::ModelData model;
	if (data.is_empty() || !SuperdexModelUtils::load(data, model) || !model.sdf.has_value()) {
		return Vector3i();
	}
	const auto &dims = model.sdf->dims;
	return Vector3i(dims[0] - 1, dims[1] - 1, dims[2] - 1);
}

AABB SuperdexModel::get_sdf_aabb() const {
	mochi::ModelData model;
	return !data.is_empty() && SuperdexModelUtils::load(data, model) ? SuperdexModelUtils::get_sdf_aabb(model) : AABB();
}

SuperdexModel::ElementType SuperdexModel::get_element_type() const {
	mochi::ModelData model;
	return !data.is_empty() && SuperdexModelUtils::load(data, model) && model.mesh.has_value() ? (ElementType)model.mesh->nodesPerElement : ELEMENT_NONE;
}

AABB SuperdexModel::get_aabb() const {
	AABB aabb;
	mochi::ModelData model;
	if (data.is_empty() || !SuperdexModelUtils::load(data, model) || !model.mesh.has_value()) {
		return aabb;
	}
	const auto &coordinates = model.mesh->coordinates;
	for (size_t i = 0; i + 2 < coordinates.size(); i += 3) {
		const Vector3 point(coordinates[i], coordinates[i + 1], coordinates[i + 2]);
		if (i == 0) {
			aabb.position = point;
		} else {
			aabb.expand_to(point);
		}
	}
	return aabb;
}

Ref<ArrayMesh> SuperdexModel::create_mesh(const Ref<Material> &p_material, bool p_visual) const {
	mochi::ModelData model;
	if (data.is_empty() || !SuperdexModelUtils::load(data, model)) {
		return Ref<ArrayMesh>();
	}
	const SuperdexTriMesh surface = p_visual && model.visualMesh.has_value() ? SuperdexModelUtils::get_visual_surface(model) : SuperdexModelUtils::get_surface(model);
	if (surface.indices.is_empty()) {
		return Ref<ArrayMesh>();
	}
	Ref<SurfaceTool> tool;
	tool.instantiate();
	tool->begin(Mesh::PRIMITIVE_TRIANGLES);
	tool->set_smooth_group(UINT32_MAX);
	for (uint32_t i = 0; i + 2 < surface.indices.size(); i += 3) {
		for (int j : { 0, 2, 1 }) {
			tool->add_vertex(surface.vertices[surface.indices[i + j]]);
		}
	}
	tool->generate_normals();
	tool->set_material(p_material);
	return tool->commit();
}

PackedVector3Array SuperdexModel::get_surface_faces() const {
	mochi::ModelData model;
	if (data.is_empty() || !SuperdexModelUtils::load(data, model)) {
		return PackedVector3Array();
	}
	return get_faces(SuperdexModelUtils::get_surface(model));
}

PackedVector3Array SuperdexModel::get_sdf_surface_faces() const {
	mochi::ModelData model;
	if (data.is_empty() || !SuperdexModelUtils::load(data, model)) {
		return PackedVector3Array();
	}
	return get_faces(SuperdexModelUtils::get_sdf_surface(model));
}

void SuperdexModel::_validate_property(PropertyInfo &p_property) const {
	if (p_property.name == "source_mesh" && !data.is_empty() && source_mesh.is_null() && get_path().get_extension().to_lower() == "h5") {
		// Imported.
		p_property.usage = PROPERTY_USAGE_NONE;
	} else if (p_property.name == "sdf_resolution_delta" && sdf_resolution_mode == SDF_RESOLUTION_EXPLICIT) {
		p_property.hint_string += ",suffix:m";
	}
}

bool SuperdexModel::_property_can_revert(const StringName &p_name) const {
	return p_name == SNAME("sdf_resolution_delta");
}

bool SuperdexModel::_property_get_revert(const StringName &p_name, Variant &r_property) const {
	if (p_name == SNAME("sdf_resolution_delta")) {
		r_property = get_default_sdf_resolution_delta(sdf_resolution_mode);
		return true;
	}
	return false;
}

#ifndef DISABLE_DEPRECATED
bool SuperdexModel::_set(const StringName &p_name, const Variant &p_value) {
	// Models used to have only these two settings. The first one was used unless it was 0.
	if (p_name == SNAME("cell_size")) {
		_use_cell_size(p_value);
		return true;
	}
	if (p_name == SNAME("relative_cell_size")) {
		if (sdf_resolution_mode != SDF_RESOLUTION_EXPLICIT) {
			set_sdf_resolution_delta(Vector3(1, 1, 1) * (real_t)p_value);
		}
		return true;
	}
	return false;
}
#endif

void SuperdexModel::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_data", "data"), &SuperdexModel::set_data);
	ClassDB::bind_method(D_METHOD("get_data"), &SuperdexModel::get_data);
	ClassDB::bind_method(D_METHOD("set_source_mesh", "mesh"), &SuperdexModel::set_source_mesh);
	ClassDB::bind_method(D_METHOD("get_source_mesh"), &SuperdexModel::get_source_mesh);

	ClassDB::bind_method(D_METHOD("set_sdf_resolution_mode", "mode"), &SuperdexModel::set_sdf_resolution_mode);
	ClassDB::bind_method(D_METHOD("get_sdf_resolution_mode"), &SuperdexModel::get_sdf_resolution_mode);
	ClassDB::bind_method(D_METHOD("set_sdf_resolution_delta", "delta"), &SuperdexModel::set_sdf_resolution_delta);
	ClassDB::bind_method(D_METHOD("get_sdf_resolution_delta"), &SuperdexModel::get_sdf_resolution_delta);
	ClassDB::bind_method(D_METHOD("set_sdf_boundary_padding", "padding"), &SuperdexModel::set_sdf_boundary_padding);
	ClassDB::bind_method(D_METHOD("get_sdf_boundary_padding"), &SuperdexModel::get_sdf_boundary_padding);
	ClassDB::bind_method(D_METHOD("set_sdf_min_grid_resolution", "resolution"), &SuperdexModel::set_sdf_min_grid_resolution);
	ClassDB::bind_method(D_METHOD("get_sdf_min_grid_resolution"), &SuperdexModel::get_sdf_min_grid_resolution);

	ClassDB::bind_method(D_METHOD("create_from_faces", "faces", "cell_size"), &SuperdexModel::create_from_faces, DEFVAL(0.0));
	ClassDB::bind_method(D_METHOD("create_from_mesh", "mesh", "cell_size"), &SuperdexModel::create_from_mesh, DEFVAL(0.0));
	ClassDB::bind_method(D_METHOD("create_from_shape", "shape", "cell_size"), &SuperdexModel::create_from_shape, DEFVAL(0.0));
	ClassDB::bind_method(D_METHOD("load_file", "path", "convert_to_y_up"), &SuperdexModel::load_file, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("save_file", "path"), &SuperdexModel::save_file);
	ClassDB::bind_method(D_METHOD("bake_sdf", "cell_size"), &SuperdexModel::bake_sdf, DEFVAL(0.0));

	ClassDB::bind_method(D_METHOD("has_sdf"), &SuperdexModel::has_sdf);
	ClassDB::bind_method(D_METHOD("get_sdf_cell_size"), &SuperdexModel::get_sdf_cell_size);
	ClassDB::bind_method(D_METHOD("get_sdf_grid_resolution"), &SuperdexModel::get_sdf_grid_resolution);
	ClassDB::bind_method(D_METHOD("get_sdf_aabb"), &SuperdexModel::get_sdf_aabb);
	ClassDB::bind_method(D_METHOD("get_element_type"), &SuperdexModel::get_element_type);
	ClassDB::bind_method(D_METHOD("get_aabb"), &SuperdexModel::get_aabb);
	ClassDB::bind_method(D_METHOD("create_mesh", "material", "visual"), &SuperdexModel::create_mesh, DEFVAL(Ref<Material>()), DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_surface_faces"), &SuperdexModel::get_surface_faces);
	ClassDB::bind_method(D_METHOD("get_sdf_surface_faces"), &SuperdexModel::get_sdf_surface_faces);
	ClassDB::bind_method(D_METHOD("_get_bake_button"), &SuperdexModel::_get_bake_button);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "source_mesh", PROPERTY_HINT_RESOURCE_TYPE, Mesh::get_class_static(), PROPERTY_USAGE_EDITOR), "set_source_mesh", "get_source_mesh");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "sdf_resolution_mode", PROPERTY_HINT_ENUM, SDF_RESOLUTION_MODE_HINT), "set_sdf_resolution_mode", "get_sdf_resolution_mode");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "sdf_resolution_delta", PROPERTY_HINT_RANGE, SDF_RESOLUTION_DELTA_HINT), "set_sdf_resolution_delta", "get_sdf_resolution_delta");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sdf_boundary_padding", PROPERTY_HINT_RANGE, SDF_BOUNDARY_PADDING_HINT), "set_sdf_boundary_padding", "get_sdf_boundary_padding");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3I, "sdf_min_grid_resolution", PROPERTY_HINT_RANGE, SDF_MIN_GRID_RESOLUTION_HINT), "set_sdf_min_grid_resolution", "get_sdf_min_grid_resolution");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "bake", PROPERTY_HINT_TOOL_BUTTON, "Bake SDF,Bake", PROPERTY_USAGE_EDITOR), "", "_get_bake_button");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_BYTE_ARRAY, "data", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NO_EDITOR | PROPERTY_USAGE_INTERNAL), "set_data", "get_data");

	BIND_ENUM_CONSTANT(ELEMENT_NONE);
	BIND_ENUM_CONSTANT(ELEMENT_LINES);
	BIND_ENUM_CONSTANT(ELEMENT_TRIANGLES);
	BIND_ENUM_CONSTANT(ELEMENT_TETRAHEDRA);

	BIND_ENUM_CONSTANT(SDF_RESOLUTION_LARGEST_AXIS);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_SMALLEST_AXIS);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_MEAN_AXIS);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_LARGEST_EDGE);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_SMALLEST_EDGE);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_MEAN_EDGE);
	BIND_ENUM_CONSTANT(SDF_RESOLUTION_EXPLICIT);
}
