/**************************************************************************/
/*  superdex_deformable_builder.h                                         */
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

#include "superdex_actor_group.h"

#include "scene/resources/mesh.h"

// What deformable actors are made of. All values are in SI units.
struct SuperdexDeformableSettings {
	String name;
	real_t friction = 1.0;
	// How quickly it slows down by itself, per second.
	real_t damping = 0.0;
	// How quickly it stops to vibrate, in seconds.
	real_t internal_damping = 0.0;
	bool has_gravity = true;
	// Contacts start this far away from the surface.
	real_t thickness = 0.01;
	bool self_collision = false;
};

struct SuperdexShellSettings : SuperdexDeformableSettings {
	// Per area.
	real_t density = 0.3;
	// The force per width that it takes to double its length.
	real_t stretch_stiffness = 1000.0;
	real_t poisson_ratio = 0.25;
	// The torque per width that it takes to bend it to a radius of one meter.
	real_t bend_stiffness = 0.0001;
};

struct SuperdexRodSettings : SuperdexDeformableSettings {
	real_t radius = 0.01;
	// Per length.
	real_t density = 0.1;
	// The force that it takes to double its length.
	real_t stretch_stiffness = 1000.0;
	// The torques that it takes to bend it to a radius of one meter, and to twist it by one radian per meter.
	real_t bend_stiffness = 0.001;
	real_t twist_stiffness = 0.001;
};

struct SuperdexSoftSettings : SuperdexDeformableSettings {
	// Per volume.
	real_t density = 1000.0;
	real_t youngs_modulus = 100'000.0;
	real_t poisson_ratio = 0.3;
};

// These return builders that create a single actor.
namespace SuperdexDeformableBuilder {

// A mesh without duplicate or unused vertices, with Superdex's winding.
struct Surface {
	PackedVector3Array vertices;
	PackedInt32Array indices;
	// For each vertex of the original mesh, or -1 if no triangle uses it.
	LocalVector<int32_t> sources;

	real_t get_area() const;
};
// Triangles have Godot's winding. If there are no indices, every three vertices are a triangle.
Surface weld(const PackedVector3Array &p_vertices, const PackedInt32Array &p_indices);

// If there are start positions, the shell gets created in that shape, but tries to get back to the surface.
SuperdexActorGroup::Builder build_shell(const Surface &p_surface, const PackedVector3Array &p_start, const Transform3D &p_transform, const SuperdexShellSettings &p_settings);
// The path must have at least two points.
SuperdexActorGroup::Builder build_rod(const PackedVector3Array &p_path, const Transform3D &p_transform, const SuperdexRodSettings &p_settings);
// What it looks like before it moves.
Ref<ArrayMesh> create_rod_mesh(const PackedVector3Array &p_path, real_t p_radius, const Ref<Material> &p_material);
// These take the contents of a `.mochi.h5` file. It must contain tetrahedra for soft actors.
SuperdexActorGroup::Builder build_soft(const PackedByteArray &p_model, const Transform3D &p_transform, real_t p_scale, const SuperdexSoftSettings &p_settings);
SuperdexActorGroup::Builder build_shell(const PackedByteArray &p_model, const Transform3D &p_transform, real_t p_scale, const SuperdexShellSettings &p_settings);

} // namespace SuperdexDeformableBuilder
