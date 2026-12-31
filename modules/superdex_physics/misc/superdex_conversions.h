/**************************************************************************/
/*  superdex_conversions.h                                                */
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

// Only include this from .cpp files, see `superdex_context.h`.

#include "core/math/transform_3d.h"

#include <mochi_physics/mochi_physics.h>

_FORCE_INLINE_ mochi::Real3 to_superdex(const Vector3 &p_vector) {
	return mochi::Real3{ (mochi::real)p_vector.x, (mochi::real)p_vector.y, (mochi::real)p_vector.z };
}

// Ignores any scale.
_FORCE_INLINE_ mochi::TransformRT to_superdex(const Transform3D &p_transform) {
	const Quaternion rotation = p_transform.basis.get_rotation_quaternion();
	return mochi::TransformRT(mochi::Quaternion((mochi::real)rotation.x, (mochi::real)rotation.y, (mochi::real)rotation.z, (mochi::real)rotation.w), to_superdex(p_transform.origin));
}

// Superdex stores the upper triangle of an inertia tensor.
_FORCE_INLINE_ mochi::Real6 inertia_to_superdex(const Basis &p_inertia) {
	return mochi::Real6{ (mochi::real)p_inertia[0][0], (mochi::real)p_inertia[0][1], (mochi::real)p_inertia[0][2], (mochi::real)p_inertia[1][1], (mochi::real)p_inertia[1][2], (mochi::real)p_inertia[2][2] };
}

_FORCE_INLINE_ Vector3 to_godot(const mochi::Real3 &p_vector) {
	return Vector3(p_vector[0], p_vector[1], p_vector[2]);
}

_FORCE_INLINE_ Transform3D to_godot(const mochi::TransformRT &p_transform) {
	mochi::real rotation[4];
	static_assert(sizeof(rotation) == sizeof(mochi::Quaternion));
	memcpy(rotation, &p_transform.GetRotation(), sizeof(rotation));
	return Transform3D(Basis(Quaternion(rotation[0], rotation[1], rotation[2], rotation[3]).normalized()), to_godot(p_transform.GetTranslation()));
}
