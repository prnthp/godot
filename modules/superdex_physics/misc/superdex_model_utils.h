/**************************************************************************/
/*  superdex_model_utils.h                                                      */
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

#include "../resources/superdex_model.h"
#include "../shapes/superdex_mesh_builder.h"

#include <mochi_physics/mochi_physics.h>

// SuperDex Studio's model files (`.mochi.h5`), which hold a mesh and usually its baked SDF.
// None of this needs a running physics server.
namespace SuperdexModelUtils {

bool load(const PackedByteArray &p_data, mochi::ModelData &r_model);
PackedByteArray save(const mochi::ModelData &p_model);

mochi::ModelData from_mesh(const SuperdexTriMesh &p_mesh);
// The outside of the collision mesh, which can be made of triangles or tetrahedra.
SuperdexTriMesh get_surface(const mochi::ModelData &p_model);
// What's shown instead of the collision mesh, if the model has it.
SuperdexTriMesh get_visual_surface(const mochi::ModelData &p_model);

// The surface that the SDF describes, which is what other bodies collide with.
SuperdexTriMesh get_sdf_surface(const mochi::ModelData &p_model);
// Zero if there's no SDF.
real_t get_sdf_cell_size(const mochi::ModelData &p_model);

// If the cell size is 0, the relative one is used, which is a multiple of the average edge length. It's never so small
// that there would be more cells than the maximum, because memory and baking time depend on that.
bool bake_sdf(mochi::ModelData &r_model, real_t p_cell_size = 0.0, real_t p_relative_cell_size = SuperdexModel::DEFAULT_RELATIVE_CELL_SIZE, int p_max_cells = 2'000'000);
// For shapes that are only known while the game runs. Slow results are kept on disk for the next time.
bool bake_sdf_cached(mochi::ModelData &r_model);
// How many SDFs were baked so far, to check that baked ones get used.
uint32_t get_bake_count();

} // namespace SuperdexModelUtils
