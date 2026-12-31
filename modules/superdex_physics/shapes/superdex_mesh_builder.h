/**************************************************************************/
/*  superdex_mesh_builder.h                                               */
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

#include "core/math/basis.h"
#include "core/templates/local_vector.h"
#include "core/variant/variant.h"

// A triangle mesh with shared vertices and outward-facing, counter-clockwise triangles, as Superdex
// expects. Godot's own meshes are clockwise.
//
// Superdex detects contacts at sample points on the triangles, so even flat faces need several of them.
struct SuperdexTriMesh {
	LocalVector<Vector3> vertices;
	LocalVector<int32_t> indices;

	void flip_winding();
	void scale(const Vector3 &p_scale);
	AABB get_aabb() const;
	real_t get_mean_edge_length() const;
	bool is_closed() const;

	// Gives the open parts of the mesh a back side, because a signed distance needs an inside.
	void thicken_open_parts();

	// Splits every triangle in four until there are at least this many.
	void subdivide(uint32_t p_min_triangles);
};

struct SuperdexMassProperties {
	real_t mass = 0.0;
	Vector3 center_of_mass;
	// About the center of mass.
	Basis inertia = Basis(Vector3(), Vector3(), Vector3());

	// These treat the mesh as solid with a density of 1, and fall back to its bounding box if it isn't.
	static SuperdexMassProperties from_mesh(const SuperdexTriMesh &p_mesh);

	void set_mass(real_t p_mass);
	void transform(const Transform3D &p_transform);
	void add(const SuperdexMassProperties &p_other);
};

namespace SuperdexMeshBuilder {

SuperdexTriMesh build_box(const Vector3 &p_half_extents);
SuperdexTriMesh build_sphere(real_t p_radius);
SuperdexTriMesh build_capsule(real_t p_radius, real_t p_height);
SuperdexTriMesh build_cylinder(real_t p_radius, real_t p_height);
SuperdexTriMesh build_convex_hull(const Vector<Vector3> &p_points);
// Takes Godot's triangle soup and winding. Open parts are thickened behind their front side.
SuperdexTriMesh build_from_faces(const Vector<Vector3> &p_faces);
// Closed with walls and a floor, because a signed distance needs an inside.
SuperdexTriMesh build_height_map(const Vector<real_t> &p_heights, int p_width, int p_depth);

} // namespace SuperdexMeshBuilder
