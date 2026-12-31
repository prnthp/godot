/**************************************************************************/
/*  superdex_shape_3d.cpp                                                 */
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

#include "superdex_shape_3d.h"

#include "../objects/superdex_body_3d.h"

void SuperdexShape3D::set_data(const Variant &p_data) {
	data = p_data;
	geometries.clear();
	for (const KeyValue<SuperdexBody3D *, int> &E : owners) {
		E.key->shapes_changed();
	}
}

Ref<SuperdexGeometry> SuperdexShape3D::_create_geometry(const Vector3 &p_scale) const {
	SuperdexTriMesh mesh;
	SuperdexGeometry::Collider collider = SuperdexGeometry::COLLIDER_SDF;

	switch (type) {
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			if (data.get_type() != Variant::PLANE) {
				return Ref<SuperdexGeometry>();
			}
			return SuperdexGeometry::create_plane(data);
		}
		case PS3DE::SHAPE_SPHERE: {
			mesh = SuperdexMeshBuilder::build_sphere(data);
			const Vector3 abs_scale = p_scale.abs();
			if (Math::is_equal_approx(abs_scale.x, abs_scale.y) && Math::is_equal_approx(abs_scale.y, abs_scale.z)) {
				collider = SuperdexGeometry::COLLIDER_SPHERE;
			}
		} break;
		case PS3DE::SHAPE_BOX: {
			mesh = SuperdexMeshBuilder::build_box(data);
			collider = SuperdexGeometry::COLLIDER_BOX;
		} break;
		case PS3DE::SHAPE_CAPSULE: {
			const Dictionary dictionary = data;
			mesh = SuperdexMeshBuilder::build_capsule(dictionary.get("radius", 0.0), dictionary.get("height", 0.0));
		} break;
		case PS3DE::SHAPE_CYLINDER: {
			const Dictionary dictionary = data;
			mesh = SuperdexMeshBuilder::build_cylinder(dictionary.get("radius", 0.0), dictionary.get("height", 0.0));
		} break;
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			mesh = SuperdexMeshBuilder::build_convex_hull(data);
		} break;
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			const Dictionary dictionary = data;
			mesh = SuperdexMeshBuilder::build_from_faces(dictionary.get("faces", PackedVector3Array()));
		} break;
		case PS3DE::SHAPE_HEIGHTMAP: {
			const Dictionary dictionary = data;
			mesh = SuperdexMeshBuilder::build_height_map(dictionary.get("heights", Vector<real_t>()), dictionary.get("width", 0), dictionary.get("depth", 0));
		} break;
		case PS3DE::SHAPE_CUSTOM: {
			return SuperdexGeometry::create_model(data, p_scale);
		}
		case PS3DE::SHAPE_SEPARATION_RAY: {
			WARN_PRINT_ONCE("Superdex physics doesn't support SeparationRayShape3D. It will be ignored.");
		} break;
		default: {
		} break;
	}

	mesh.scale(p_scale);
	return SuperdexGeometry::create_mesh(mesh, collider);
}

Ref<SuperdexGeometry> SuperdexShape3D::get_geometry(const Vector3 &p_scale) {
	const Vector3 scale = p_scale.snappedf(0.00001);
	if (data.get_type() == Variant::NIL || scale.x == 0.0 || scale.y == 0.0 || scale.z == 0.0) {
		return Ref<SuperdexGeometry>();
	}
	Ref<SuperdexGeometry> *existing = geometries.getptr(scale);
	if (existing != nullptr) {
		return *existing;
	}
	const Ref<SuperdexGeometry> geometry = _create_geometry(scale);
	geometries.insert(scale, geometry);
	return geometry;
}

void SuperdexShape3D::add_owner(SuperdexBody3D *p_body) {
	owners[p_body]++;
}

void SuperdexShape3D::remove_owner(SuperdexBody3D *p_body) {
	int *count = owners.getptr(p_body);
	ERR_FAIL_NULL(count);
	if (--(*count) == 0) {
		owners.erase(p_body);
	}
}

void SuperdexShape3D::remove_from_owners() {
	while (!owners.is_empty()) {
		owners.begin()->key->remove_shape(this);
	}
}

PackedVector3Array SuperdexShape3D::get_model_faces() {
	PackedVector3Array faces;
	const Ref<SuperdexGeometry> geometry = get_geometry(Vector3(1, 1, 1));
	if (geometry.is_valid()) {
		const SuperdexTriMesh &mesh = geometry->get_mesh();
		faces.resize(mesh.indices.size() / 3 * 3);
		Vector3 *faces_ptr = faces.ptrw();
		for (int i = 0; i < faces.size(); i += 3) {
			// Godot's winding is the other way around.
			faces_ptr[i] = mesh.vertices[mesh.indices[i]];
			faces_ptr[i + 1] = mesh.vertices[mesh.indices[i + 2]];
			faces_ptr[i + 2] = mesh.vertices[mesh.indices[i + 1]];
		}
	}
	return faces;
}
