/**************************************************************************/
/*  superdex_geometry.h                                                   */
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

#include "../misc/superdex_shape_owner.h"
#include "superdex_mesh_builder.h"

#include "core/math/plane.h"
#include "core/object/ref_counted.h"

namespace mochi {
struct ShapeHandle;
} // namespace mochi

// A collision shape at a certain scale. It never changes, so the simulation can use it while the game
// replaces it with another one.
class SuperdexGeometry : public RefCounted, public SuperdexShapeOwner {
	GDSOFTCLASS(SuperdexGeometry, RefCounted);

public:
	// Superdex has exact distance functions for the simple ones. Everything else gets an SDF grid.
	enum Collider {
		COLLIDER_SDF,
		COLLIDER_BOX,
		COLLIDER_SPHERE,
		COLLIDER_PLANE,
	};

private:
	Collider collider = COLLIDER_SDF;
	SuperdexTriMesh mesh;
	Plane plane;
	PackedByteArray model_data;
	Vector3 scale = Vector3(1, 1, 1);
	SuperdexMassProperties mass_properties;

	Mutex handle_mutex;
	mochi::ShapeHandle *handle = nullptr;

	mochi::ShapeHandle *_create_handle() const;

protected:
	virtual void release_shapes() override;

public:
	static Ref<SuperdexGeometry> create_plane(const Plane &p_plane);
	static Ref<SuperdexGeometry> create_mesh(const SuperdexTriMesh &p_mesh, Collider p_collider = COLLIDER_SDF);
	// Keeps the baked SDF of a model file, unless it's scaled differently along each axis.
	static Ref<SuperdexGeometry> create_model(const PackedByteArray &p_model_data, const Vector3 &p_scale);

	~SuperdexGeometry();

	Collider get_collider() const { return collider; }
	bool is_plane() const { return collider == COLLIDER_PLANE; }
	const SuperdexTriMesh &get_mesh() const { return mesh; }
	// For a density of 1.
	const SuperdexMassProperties &get_mass_properties() const { return mass_properties; }

	// True if creating the handle bakes an SDF, unless there is one in the cache.
	bool needs_baking() const;
	// Creates it on first use, which can take seconds if an SDF has to be baked. Only call this from
	// the simulation. Null if that failed.
	const mochi::ShapeHandle *get_handle();
};
