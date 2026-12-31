/**************************************************************************/
/*  test_superdex_physics.h                                               */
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
#include "../misc/superdex_conversions.h"
#include "../misc/superdex_model_utils.h"
#include "../misc/superdex_prefab_loader.h"
#include "../resources/superdex_prefab.h"
#include "../superdex_context.h"

#include "tests/test_macros.h"

#include <mochi_physics/utils/mochi_prefab.h>

namespace TestSuperdexPhysics {

PackedByteArray make_box_model(const Vector3 &p_size);
uint32_t get_sdf_bake_count();
SuperdexActorGroup::Builder make_prefab_builder(const Ref<SuperdexPrefab> &p_prefab, const Transform3D &p_transform, real_t p_scale);
Vector<Transform3D> run_prefab_directly(const String &p_prefab, const String &p_root, const Transform3D &p_transform, int p_steps, double p_step);

PackedByteArray make_box_model(const Vector3 &p_size) {
	mochi::ModelData model = SuperdexModelUtils::from_mesh(SuperdexMeshBuilder::build_box(p_size * 0.5));
	REQUIRE(SuperdexModelUtils::bake_sdf(model));
	const PackedByteArray bytes = SuperdexModelUtils::save(model);

	mochi::ModelData loaded;
	REQUIRE(SuperdexModelUtils::load(bytes, loaded));
	CHECK(loaded.sdf.has_value());
	CHECK(loaded.mesh->connectivity.size() == model.mesh->connectivity.size());
	return bytes;
}

uint32_t get_sdf_bake_count() {
	return SuperdexModelUtils::get_bake_count();
}

SuperdexActorGroup::Builder make_prefab_builder(const Ref<SuperdexPrefab> &p_prefab, const Transform3D &p_transform, real_t p_scale) {
	return [loader = p_prefab->get_loader(), p_transform, p_scale](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		return loader->add_to_scene(p_scene, "Test", p_transform, p_scale, false, r_result);
	};
}

Vector<Transform3D> run_prefab_directly(const String &p_prefab, const String &p_root, const Transform3D &p_transform, int p_steps, double p_step) {
	mochi::Error error;
	mochi::Context *context = SuperdexContext::get();
	mochi::Scene *scene = context->CreateScene("Direct");
	scene->SetGravity(mochi::Real3{ 0, mochi::real(-9.8), 0 });
	mochi::prefab::PrefabParams params;
	params.applySceneSettings = false;
	const mochi::TransformRT transform = to_superdex(p_transform);
	params.rotation = transform.GetRotation();
	params.translation = transform.GetTranslation();
	const mochi::prefab::AddToSceneResult result = mochi::prefab::AddToScene(p_prefab.utf8().get_data(), p_root.utf8().get_data(), scene, params, error);
	REQUIRE(error.IsOK());
	for (int i = 0; i < p_steps; i++) {
		scene->Step(p_step);
	}

	Vector<Transform3D> transforms;
	for (mochi::Actor *actor : result.actors) {
		transforms.push_back(to_godot(actor->GetRootTransform()));
		if (actor->GetType() == mochi::ActorType::Articulated) {
			for (const mochi::ActorHandle &link : actor->GetNestedLinkActors(error)) {
				transforms.push_back(to_godot(scene->GetActor(link)->GetRootTransform()));
			}
		}
	}
	context->DestroyScene(scene);
	return transforms;
}

} // namespace TestSuperdexPhysics
