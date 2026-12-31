/**************************************************************************/
/*  superdex_model.h                                                      */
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
#include "core/object/callable_mp.h"
#include "scene/resources/mesh.h"

class Shape3D;

class SuperdexModel : public Resource {
	GDCLASS(SuperdexModel, Resource);
	OBJ_SAVE_TYPE(SuperdexModel);
	RES_BASE_EXTENSION("sdmodel");

public:
	enum ElementType {
		ELEMENT_NONE,
		ELEMENT_LINES = 2,
		ELEMENT_TRIANGLES,
		ELEMENT_TETRAHEDRA,
	};

	// What the resolution delta gets multiplied with. The same as in Superdex.
	enum SDFResolutionMode {
		SDF_RESOLUTION_LARGEST_AXIS,
		SDF_RESOLUTION_SMALLEST_AXIS,
		SDF_RESOLUTION_MEAN_AXIS,
		SDF_RESOLUTION_LARGEST_EDGE,
		SDF_RESOLUTION_SMALLEST_EDGE,
		SDF_RESOLUTION_MEAN_EDGE,
		SDF_RESOLUTION_EXPLICIT,
		SDF_RESOLUTION_MAX,
	};
	static constexpr const char *SDF_RESOLUTION_MODE_HINT = "Largest Axis,Smallest Axis,Mean Axis,Largest Edge,Smallest Edge,Mean Edge,Explicit";
	static constexpr const char *SDF_RESOLUTION_DELTA_HINT = "0.0001,2,0.0001,or_greater";
	static constexpr const char *SDF_BOUNDARY_PADDING_HINT = "0,0.1,0.0001,or_greater,suffix:m";
	static constexpr const char *SDF_MIN_GRID_RESOLUTION_HINT = "1,64,1,or_greater";

	static constexpr real_t DEFAULT_SDF_BOUNDARY_PADDING = 0.005;
	static constexpr int DEFAULT_SDF_MIN_GRID_RESOLUTION = 6;
	// A reasonable one, because the same number means something very different in each mode.
	static Vector3 get_default_sdf_resolution_delta(SDFResolutionMode p_mode);

private:
	// The contents of a `.mochi.h5` file, so that nothing gets lost.
	PackedByteArray data;
	Ref<Mesh> source_mesh;
	SDFResolutionMode sdf_resolution_mode = SDF_RESOLUTION_MEAN_EDGE;
	Vector3 sdf_resolution_delta = get_default_sdf_resolution_delta(SDF_RESOLUTION_MEAN_EDGE);
	real_t sdf_boundary_padding = DEFAULT_SDF_BOUNDARY_PADDING;
	Vector3i sdf_min_grid_resolution = Vector3i(1, 1, 1) * DEFAULT_SDF_MIN_GRID_RESOLUTION;

	void _use_cell_size(real_t p_cell_size);
	void _bake_pressed();
	Callable _get_bake_button() { return callable_mp(this, &SuperdexModel::_bake_pressed); }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
	bool _property_can_revert(const StringName &p_name) const;
	bool _property_get_revert(const StringName &p_name, Variant &r_property) const;
#ifndef DISABLE_DEPRECATED
	bool _set(const StringName &p_name, const Variant &p_value);
#endif

public:
	void set_data(const PackedByteArray &p_data);
	PackedByteArray get_data() const { return data; }

	void set_source_mesh(const Ref<Mesh> &p_mesh) { source_mesh = p_mesh; }
	Ref<Mesh> get_source_mesh() const { return source_mesh; }

	void set_sdf_resolution_mode(SDFResolutionMode p_mode);
	SDFResolutionMode get_sdf_resolution_mode() const { return sdf_resolution_mode; }
	void set_sdf_resolution_delta(const Vector3 &p_delta);
	Vector3 get_sdf_resolution_delta() const { return sdf_resolution_delta; }
	void set_sdf_boundary_padding(real_t p_padding);
	real_t get_sdf_boundary_padding() const { return sdf_boundary_padding; }
	void set_sdf_min_grid_resolution(const Vector3i &p_resolution);
	Vector3i get_sdf_min_grid_resolution() const { return sdf_min_grid_resolution; }

	// A cell size other than 0 is a shortcut for the explicit resolution mode, which is kept.
	// Triangles have Godot's winding.
	Error create_from_faces(const PackedVector3Array &p_faces, real_t p_cell_size = 0.0);
	Error create_from_mesh(const Ref<Mesh> &p_mesh, real_t p_cell_size = 0.0);
	Error create_from_shape(const Ref<Shape3D> &p_shape, real_t p_cell_size = 0.0);
	// The surface that the simulation uses for a shape.
	static PackedVector3Array get_shape_faces(const Ref<Shape3D> &p_shape, const Vector3 &p_scale = Vector3(1, 1, 1));
	// True if an SDF would be baked while the game runs.
	static bool needs_baking(const Ref<Shape3D> &p_shape, const Vector3 &p_scale = Vector3(1, 1, 1));
	// Reads a file from SuperDex Studio, which uses Z as the up axis.
	Error load_file(const String &p_path, bool p_convert_to_y_up = true);
	Error save_file(const String &p_path) const;
	Error bake_sdf(real_t p_cell_size = 0.0);

	bool has_sdf() const { return get_sdf_cell_size() > 0.0; }
	// Along the axis where it's the largest.
	real_t get_sdf_cell_size() const;
	Vector3i get_sdf_grid_resolution() const;
	// With the padding.
	AABB get_sdf_aabb() const;
	ElementType get_element_type() const;
	AABB get_aabb() const;
	PackedVector3Array get_surface_faces() const;
	// What it looks like, with smooth normals. Some models have a separate mesh for that.
	Ref<ArrayMesh> create_mesh(const Ref<Material> &p_material = Ref<Material>(), bool p_visual = true) const;
	PackedVector3Array get_sdf_surface_faces() const;
};

VARIANT_ENUM_CAST(SuperdexModel::ElementType);
VARIANT_ENUM_CAST(SuperdexModel::SDFResolutionMode);
