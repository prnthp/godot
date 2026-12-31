/**************************************************************************/
/*  superdex_geometry.cpp                                                 */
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

#include "superdex_geometry.h"

#include "../misc/superdex_conversions.h"
#include "../misc/superdex_model_utils.h"
#include "../superdex_context.h"

#include "core/templates/hash_set.h"

#include <mochi_physics/utils/mochi_model_utils.h>

static Mutex geometries_mutex;
static HashSet<SuperdexGeometry *> geometries_with_handles;

Ref<SuperdexGeometry> SuperdexGeometry::create_plane(const Plane &p_plane) {
	Ref<SuperdexGeometry> geometry;
	geometry.instantiate();
	geometry->collider = COLLIDER_PLANE;
	geometry->plane = p_plane;
	return geometry;
}

Ref<SuperdexGeometry> SuperdexGeometry::create_mesh(const SuperdexTriMesh &p_mesh, Collider p_collider) {
	if (p_mesh.indices.is_empty()) {
		return Ref<SuperdexGeometry>();
	}
	Ref<SuperdexGeometry> geometry;
	geometry.instantiate();
	geometry->collider = p_collider;
	geometry->mesh = p_mesh;
	geometry->mass_properties = SuperdexMassProperties::from_mesh(p_mesh);
	return geometry;
}

Ref<SuperdexGeometry> SuperdexGeometry::create_model(const PackedByteArray &p_model_data, const Vector3 &p_scale) {
	mochi::ModelData model;
	if (p_model_data.is_empty() || !SuperdexModelUtils::load(p_model_data, model)) {
		return Ref<SuperdexGeometry>();
	}
	SuperdexTriMesh surface = SuperdexModelUtils::get_surface(model);
	surface.scale(p_scale);

	Ref<SuperdexGeometry> geometry = create_mesh(surface);
	if (geometry.is_valid()) {
		geometry->model_data = p_model_data;
		geometry->scale = p_scale;
	}
	return geometry;
}

mochi::ShapeHandle *SuperdexGeometry::_create_handle() const {
	mochi::Context *context = SuperdexContext::get();
	ERR_FAIL_NULL_V(context, nullptr);

	mochi::Error error;
	mochi::ShapeHandle new_handle;
	if (collider == COLLIDER_PLANE) {
		new_handle = context->CreatePlaneShape(to_superdex(plane.normal), (mochi::real)plane.d, error);
	} else {
		mochi::ModelData model;
		if (model_data.is_empty()) {
			model = SuperdexModelUtils::from_mesh(mesh);
		} else {
			ERR_FAIL_COND_V(!SuperdexModelUtils::load(model_data, model), nullptr);
			if (model.mesh->nodesPerElement != 3) {
				// Models of soft bodies can also be used for rigid ones.
				const mochi::ModelData surface = SuperdexModelUtils::from_mesh(SuperdexModelUtils::get_surface(model));
				model.mesh = surface.mesh;
			}
			if (!scale.is_equal_approx(Vector3(1, 1, 1))) {
				mochi::model_utils::BakeTransform(model, to_superdex(scale), mochi::TransformRT(), error);
			}
		}
		if (error.IsOK() && collider == COLLIDER_SDF && !model.sdf.has_value()) {
			ERR_FAIL_COND_V(!SuperdexModelUtils::bake_sdf_cached(model), nullptr);
		}
		new_handle = context->CreateModelShape(model, error);
	}
	ERR_FAIL_COND_V_MSG(!error.IsOK(), nullptr, vformat("Failed to create a Superdex shape: %s", error.GetDescription()));
	return memnew(mochi::ShapeHandle(new_handle));
}

const mochi::ShapeHandle *SuperdexGeometry::get_handle() {
	MutexLock lock(handle_mutex);
	if (handle == nullptr) {
		handle = _create_handle();
		if (handle != nullptr) {
			MutexLock geometries_lock(geometries_mutex);
			geometries_with_handles.insert(this);
		}
	}
	return handle;
}

void SuperdexGeometry::release_all_handles() {
	MutexLock lock(geometries_mutex);
	for (SuperdexGeometry *geometry : geometries_with_handles) {
		memdelete(geometry->handle);
		geometry->handle = nullptr;
	}
	geometries_with_handles.clear();
}

SuperdexGeometry::~SuperdexGeometry() {
	MutexLock lock(geometries_mutex);
	geometries_with_handles.erase(this);
	if (handle != nullptr) {
		memdelete(handle);
	}
}
