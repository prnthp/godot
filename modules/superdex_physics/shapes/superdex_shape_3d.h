/**************************************************************************/
/*  superdex_shape_3d.h                                                   */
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

#include "superdex_geometry.h"

#include "core/templates/hash_map.h"
#include "core/templates/rid.h"
#include "servers/physics_3d/physics_server_3d_enums.h"

class SuperdexBody3D;

class SuperdexShape3D {
	RID rid;
	PS3DE::ShapeType type;
	Variant data;
	real_t margin = 0.04;
	real_t solver_bias = 0.0;

	// Bodies often share a shape at the same scale.
	HashMap<Vector3, Ref<SuperdexGeometry>> geometries;
	// How often each body uses this.
	HashMap<SuperdexBody3D *, int> owners;

	Ref<SuperdexGeometry> _create_geometry(const Vector3 &p_scale) const;

public:
	explicit SuperdexShape3D(PS3DE::ShapeType p_type) :
			type(p_type) {}

	void set_rid(RID p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }

	PS3DE::ShapeType get_type() const { return type; }

	void set_data(const Variant &p_data);
	Variant get_data() const { return data; }

	// The surface of a model.
	PackedVector3Array get_model_faces();

	void set_margin(real_t p_margin) { margin = p_margin; }
	real_t get_margin() const { return margin; }
	void set_solver_bias(real_t p_bias) { solver_bias = p_bias; }
	real_t get_solver_bias() const { return solver_bias; }

	// Null if the shape has no usable data (yet).
	Ref<SuperdexGeometry> get_geometry(const Vector3 &p_scale);

	void add_owner(SuperdexBody3D *p_body);
	void remove_owner(SuperdexBody3D *p_body);
	// Removes the shape from everything that uses it.
	void remove_from_owners();
};
