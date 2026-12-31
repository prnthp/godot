/**************************************************************************/
/*  test_superdex_physics.cpp                                             */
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

// Not including "test_superdex_physics.h", because that would register its test cases twice.
#include "../spaces/superdex_space_3d.h"
#include "../superdex_context.h"

#include "core/io/file_access.h"
#include "tests/test_macros.h"
#include "tests/test_utils.h"

#include <mochi_physics/mochi_physics.h>
#include <mochi_physics/utils/mochi_model_utils.h>

namespace TestSuperdexPhysics {

// A 1 m cube centered on the origin, with outward counter-clockwise triangles.
static mochi::ModelData make_cube() {
	mochi::ModelData model;
	model.mesh.emplace();
	model.mesh->nodesPerElement = 3;
	for (int i = 0; i < 8; i++) {
		model.mesh->coordinates.push_back((i & 1) ? 0.5f : -0.5f);
		model.mesh->coordinates.push_back((i & 2) ? 0.5f : -0.5f);
		model.mesh->coordinates.push_back((i & 4) ? 0.5f : -0.5f);
	}
	static const int indices[36] = {
		0,
		2,
		3,
		0,
		3,
		1,
		4,
		5,
		7,
		4,
		7,
		6, // -Z, +Z
		0,
		1,
		5,
		0,
		5,
		4,
		2,
		6,
		7,
		2,
		7,
		3, // -Y, +Y
		0,
		4,
		6,
		0,
		6,
		2,
		1,
		3,
		7,
		1,
		7,
		5, // -X, +X
	};
	for (int index : indices) {
		model.mesh->connectivity.push_back(index);
	}
	return model;
}

static mochi::Actor *add_cube(mochi::Scene *p_scene, const mochi::ShapeHandle &p_shape, float p_height, bool p_static, mochi::Error &r_error) {
	mochi::RigidActorParams params;
	params.name = p_static ? "ground" : "cube";
	params.layer = "default";
	params.shape = p_shape;
	params.colliderType = mochi::ColliderType::Sdf;
	params.isStatic = p_static;
	params.worldFromLocal = mochi::TransformRT(mochi::Real3{ 0.0f, p_height, 0.0f });
	if (!p_static) {
		params.mass = 1.0f;
	}
	return p_scene->CreateRigidActor(params, r_error);
}

void check_sdf_model_round_trip_and_contact(SuperdexSpace3D *p_space);

void check_sdf_model_round_trip_and_contact(SuperdexSpace3D *p_space) {
	mochi::Error error;
	mochi::ModelData model = make_cube();
	mochi::model_utils::BakeSdf(model, mochi::GridSdfParams(), error);
	REQUIRE_MESSAGE(error.IsOK(), error.GetDescription());

	const String path = TestUtils::get_temp_path("cube.mochi.h5");
	mochi::model_utils::SaveToFile(model, path.utf8().get_data(), mochi::FileFormat::H5, error);
	REQUIRE_MESSAGE(error.IsOK(), error.GetDescription());

	const PackedByteArray bytes = FileAccess::get_file_as_bytes(path);
	const mochi::Span<const char> data(reinterpret_cast<const char *>(bytes.ptr()), bytes.size());
	const mochi::ModelData loaded = mochi::model_utils::LoadFromBytes(data, error);
	REQUIRE_MESSAGE(error.IsOK(), error.GetDescription());
	CHECK(loaded.sdf.has_value());

	// Ground cube's top is at 0.5, so the falling cube should come to rest at 1.
	const mochi::ShapeHandle shape = SuperdexContext::get()->CreateModelShape(loaded, error);
	mochi::Scene *scene = p_space->get_scene();
	REQUIRE(scene != nullptr);
	add_cube(scene, shape, 0.0f, true, error);
	mochi::Actor *cube = add_cube(scene, shape, 1.5f, false, error);
	REQUIRE_MESSAGE(error.IsOK(), error.GetDescription());

	for (int i = 0; i < 120; i++) {
		p_space->step(1.0 / 60.0);
	}
	CHECK(cube->GetRootTransform().GetTranslation()[1] == doctest::Approx(1.0).epsilon(0.02));
}

} // namespace TestSuperdexPhysics
