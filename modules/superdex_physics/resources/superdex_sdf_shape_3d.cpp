/**************************************************************************/
/*  superdex_sdf_shape_3d.cpp                                             */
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

#include "superdex_sdf_shape_3d.h"

#include "../superdex_physics_server_3d.h"

#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/resources/3d/concave_polygon_shape_3d.h"
#include "scene/resources/mesh.h"
#include "servers/physics_3d/physics_server_3d.h"

const PackedVector3Array &SuperdexSDFShape3D::_get_faces() const {
	if (faces_dirty) {
		faces = model.is_valid() ? model->get_surface_faces() : PackedVector3Array();
		faces_dirty = false;
	}
	return faces;
}

void SuperdexSDFShape3D::_model_changed() {
	faces_dirty = true;
	_update_shape();
	emit_changed();
}

void SuperdexSDFShape3D::_update_shape() {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	if (server->shape_get_type(get_shape()) == PS3DE::SHAPE_CUSTOM) {
		server->shape_set_data(get_shape(), model.is_valid() ? model->get_data() : PackedByteArray());
	} else {
		// Another physics engine is in use.
		Dictionary data;
		data["faces"] = _get_faces();
		data["backface_collision"] = false;
		server->shape_set_data(get_shape(), data);
	}
	Shape3D::_update_shape();
}

void SuperdexSDFShape3D::set_model(const Ref<SuperdexModel> &p_model) {
	if (model == p_model) {
		return;
	}
	const Callable model_changed = callable_mp(this, &SuperdexSDFShape3D::_model_changed);
	if (model.is_valid()) {
		model->disconnect_changed(model_changed);
	}
	model = p_model;
	if (model.is_valid()) {
		model->connect_changed(model_changed);
	}
	_model_changed();
}

Vector<Vector3> SuperdexSDFShape3D::get_debug_mesh_lines() const {
	// The lines are the mesh that touches other bodies, the faces are what they collide with.
	Ref<ConcavePolygonShape3D> polygon;
	polygon.instantiate();
	polygon->set_faces(_get_faces());
	return polygon->get_debug_mesh_lines();
}

Ref<ArrayMesh> SuperdexSDFShape3D::get_debug_arraymesh_faces(const Color &p_modulate) const {
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	PackedVector3Array surface = model.is_valid() ? model->get_sdf_surface_faces() : PackedVector3Array();
	if (surface.is_empty()) {
		surface = _get_faces();
	}
	if (surface.is_empty()) {
		return mesh;
	}
	PackedColorArray colors;
	colors.resize(surface.size());
	colors.fill(p_modulate);
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[RSE::ARRAY_VERTEX] = surface;
	arrays[RSE::ARRAY_COLOR] = colors;
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	return mesh;
}

real_t SuperdexSDFShape3D::get_enclosing_radius() const {
	real_t radius_squared = 0.0;
	for (const Vector3 &vertex : _get_faces()) {
		radius_squared = MAX(radius_squared, vertex.length_squared());
	}
	return Math::sqrt(radius_squared);
}

void SuperdexSDFShape3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_model", "model"), &SuperdexSDFShape3D::set_model);
	ClassDB::bind_method(D_METHOD("get_model"), &SuperdexSDFShape3D::get_model);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "model", PROPERTY_HINT_RESOURCE_TYPE, SuperdexModel::get_class_static()), "set_model", "get_model");
}

SuperdexSDFShape3D::SuperdexSDFShape3D() :
		Shape3D(SuperdexPhysicsServer3D::get_singleton() != nullptr ? PhysicsServer3D::get_singleton()->custom_shape_create() : PhysicsServer3D::get_singleton()->concave_polygon_shape_create()) {
}
