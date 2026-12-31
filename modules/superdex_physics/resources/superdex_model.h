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

	// Of the average length of the triangles' edges.
	static constexpr real_t DEFAULT_RELATIVE_CELL_SIZE = 0.5;

private:
	// The contents of a `.mochi.h5` file, so that nothing gets lost.
	PackedByteArray data;
	Ref<Mesh> source_mesh;
	real_t cell_size = 0.0;
	real_t relative_cell_size = DEFAULT_RELATIVE_CELL_SIZE;

	void _bake_pressed();
	Callable _get_bake_button() { return callable_mp(this, &SuperdexModel::_bake_pressed); }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;

public:
	void set_data(const PackedByteArray &p_data);
	PackedByteArray get_data() const { return data; }

	void set_source_mesh(const Ref<Mesh> &p_mesh) { source_mesh = p_mesh; }
	Ref<Mesh> get_source_mesh() const { return source_mesh; }
	void set_cell_size(real_t p_size) { cell_size = p_size; }
	real_t get_cell_size() const { return cell_size; }
	void set_relative_cell_size(real_t p_size);
	real_t get_relative_cell_size() const { return relative_cell_size; }

	// These use the relative cell size if the other one is 0, and remember what they used.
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
	real_t get_sdf_cell_size() const;
	ElementType get_element_type() const;
	AABB get_aabb() const;
	PackedVector3Array get_surface_faces() const;
	// What it looks like, with smooth normals. Some models have a separate mesh for that.
	Ref<ArrayMesh> create_mesh(const Ref<Material> &p_material = Ref<Material>(), bool p_visual = true) const;
	PackedVector3Array get_sdf_surface_faces() const;
};

VARIANT_ENUM_CAST(SuperdexModel::ElementType);
