/**************************************************************************/
/*  superdex_deformable_builder.cpp                                       */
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

#include "superdex_deformable_builder.h"

#include "../misc/superdex_conversions.h"
#include "../misc/superdex_model_utils.h"
#include "../resources/superdex_model.h"
#include "../superdex_context.h"

#include "core/error/error_macros.h"
#include "core/templates/hash_map.h"

#include <mochi_physics/mochi_physics.h>
#include <mochi_physics/mochi_physics_experimental.h>

#include <vector>

#define CHECK_CREATED(m_error, m_name) \
	ERR_FAIL_COND_V_MSG(!m_error.IsOK(), false, vformat("Superdex failed to create '%s': %s", m_name, m_error.GetDescription()))

static std::vector<mochi::real> to_reals(const PackedVector3Array &p_vectors) {
	std::vector<mochi::real> reals;
	reals.reserve(p_vectors.size() * 3);
	for (const Vector3 &vector : p_vectors) {
		for (int i = 0; i < 3; i++) {
			reals.push_back((mochi::real)vector[i]);
		}
	}
	return reals;
}

static void apply_contact_settings(const SuperdexDeformableSettings &p_settings, mochi::ContactParams &r_contact) {
	r_contact.coulombFrictionCoefficient = (mochi::real)p_settings.friction;
	r_contact.collidingPenaltyThresholdPadding = (mochi::real)p_settings.thickness;
}

static void apply_shell_settings(const SuperdexShellSettings &p_settings, mochi::ShellActorParams &r_params) {
	const real_t poisson = p_settings.poisson_ratio;
	r_params.name = p_settings.name.utf8().get_data();
	r_params.material.membraneLambda = (mochi::real)(p_settings.stretch_stiffness * poisson / (1.0 - poisson * poisson));
	r_params.material.membraneMu = (mochi::real)(p_settings.stretch_stiffness / (2.0 * (1.0 + poisson)));
	r_params.material.bendingAlpha = (mochi::real)(p_settings.bend_stiffness * poisson);
	r_params.material.bendingBeta = (mochi::real)(p_settings.bend_stiffness * (1.0 - poisson));
	r_params.material.arealDensity = (mochi::real)p_settings.density;
	r_params.material.massDampingCoefficient = (mochi::real)p_settings.damping;
	r_params.material.stiffnessDampingCoefficient = (mochi::real)p_settings.internal_damping;
	r_params.hasGravity = p_settings.has_gravity;
	r_params.pointCloudCollider.radius = (mochi::real)MAX(p_settings.thickness, (real_t)0.001);
	r_params.pointCloudCollider.selfContact = p_settings.self_collision;
	apply_contact_settings(p_settings, r_params.contact);
}

real_t SuperdexDeformableBuilder::Surface::get_area() const {
	real_t area = 0.0;
	for (int i = 0; i + 2 < indices.size(); i += 3) {
		const Vector3 origin = vertices[indices[i]];
		area += (vertices[indices[i + 1]] - origin).cross(vertices[indices[i + 2]] - origin).length() * 0.5;
	}
	return area;
}

SuperdexDeformableBuilder::Surface SuperdexDeformableBuilder::weld(const PackedVector3Array &p_vertices, const PackedInt32Array &p_indices) {
	Surface surface;
	surface.sources.resize(p_vertices.size());
	for (int32_t &source : surface.sources) {
		source = -1;
	}
	HashMap<Vector3, int32_t> welded;
	const int count = p_indices.is_empty() ? p_vertices.size() : p_indices.size();
	for (int i = 0; i + 2 < count; i += 3) {
		int32_t nodes[3];
		int32_t vertices[3];
		for (int j = 0; j < 3; j++) {
			vertices[j] = p_indices.is_empty() ? i + j : p_indices[i + j];
			ERR_FAIL_INDEX_V(vertices[j], p_vertices.size(), Surface());
			const int32_t *existing = welded.getptr(p_vertices[vertices[j]]);
			// The next free one, but it isn't used yet because the triangle may not have an area.
			nodes[j] = existing != nullptr ? *existing : -1;
		}
		const Vector3 a = p_vertices[vertices[1]] - p_vertices[vertices[0]];
		const Vector3 b = p_vertices[vertices[2]] - p_vertices[vertices[0]];
		if (a.cross(b).length() <= a.length() * b.length() * (real_t)0.0001) {
			continue;
		}
		for (int j = 0; j < 3; j++) {
			if (nodes[j] < 0) {
				nodes[j] = surface.vertices.size();
				surface.vertices.push_back(p_vertices[vertices[j]]);
				welded.insert(p_vertices[vertices[j]], nodes[j]);
			}
		}
		surface.indices.push_back(nodes[0]);
		surface.indices.push_back(nodes[2]);
		surface.indices.push_back(nodes[1]);
	}
	for (int i = 0; i < p_vertices.size(); i++) {
		const int32_t *node = welded.getptr(p_vertices[i]);
		if (node != nullptr) {
			surface.sources[i] = *node;
		}
	}
	return surface;
}

SuperdexActorGroup::Builder SuperdexDeformableBuilder::build_shell(const Surface &p_surface, const PackedVector3Array &p_start, const Transform3D &p_transform, const SuperdexShellSettings &p_settings) {
	return [vertices = p_surface.vertices, indices = p_surface.indices, p_start, p_transform, p_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		mochi::Error error;
		const std::vector<mochi::real> coordinates = to_reals(vertices);
		mochi::ShellActorParams params;
		apply_shell_settings(p_settings, params);
		params.worldFromLocal = to_superdex(p_transform);
		params.shape = SuperdexContext::get()->CreateTriMeshShape(mochi::Span<const mochi::real>(coordinates.data(), coordinates.size()), mochi::Span<const int>(indices.ptr(), indices.size()), error);
		CHECK_CREATED(error, p_settings.name);
		mochi::Actor *actor = p_scene->CreateShellActor(params, error);
		if (actor != nullptr) {
			r_result.actors.push_back(actor);
		}
		CHECK_CREATED(error, p_settings.name);
		if (!p_start.is_empty()) {
			r_result.start_points.insert(r_result.actors.size() - 1, p_start);
		}
		return true;
	};
}

SuperdexActorGroup::Builder SuperdexDeformableBuilder::build_shell(const PackedByteArray &p_model, const Transform3D &p_transform, real_t p_scale, const SuperdexShellSettings &p_settings) {
	return [p_model, p_transform, p_scale, p_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		mochi::Error error;
		const mochi::real scale = (mochi::real)p_scale;
		mochi::ShellActorParams params;
		apply_shell_settings(p_settings, params);
		params.worldFromLocal = to_superdex(p_transform);
		params.shape = SuperdexContext::get()->LoadShapeFromBytes(mochi::Span<const char>((const char *)p_model.ptr(), p_model.size()), mochi::Real3{ scale, scale, scale }, mochi::TransformRT(), error);
		CHECK_CREATED(error, p_settings.name);
		mochi::Actor *actor = p_scene->CreateShellActor(params, error);
		if (actor != nullptr) {
			r_result.actors.push_back(actor);
		}
		CHECK_CREATED(error, p_settings.name);
		return true;
	};
}

static mochi::ModelData create_rod_model(const PackedVector3Array &p_path, real_t p_radius, mochi::Error &r_error) {
	std::vector<mochi::Real3> nodes;
	for (const Vector3 &point : p_path) {
		nodes.push_back(to_superdex(point));
	}
	constexpr int SIDES = 10;
	mochi::ModelData model = mochi::experimental::GenerateTubularRodModelData(mochi::Span<const mochi::Real3>(nodes.data(), nodes.size()), {}, (mochi::real)p_radius, SIDES, false, r_error);
	model.visualMesh = model.contactSkinMesh;
	return model;
}

Ref<ArrayMesh> SuperdexDeformableBuilder::create_rod_mesh(const PackedVector3Array &p_path, real_t p_radius, const Ref<Material> &p_material) {
	mochi::Error error;
	const mochi::ModelData data = create_rod_model(p_path, p_radius, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), Ref<ArrayMesh>(), vformat("Superdex failed to create the mesh of a rod: %s", error.GetDescription()));
	Ref<SuperdexModel> model;
	model.instantiate();
	model->set_data(SuperdexModelUtils::save(data));
	return model->create_mesh(p_material);
}

SuperdexActorGroup::Builder SuperdexDeformableBuilder::build_rod(const PackedVector3Array &p_path, const Transform3D &p_transform, const SuperdexRodSettings &p_settings) {
	return [p_path, p_transform, p_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		mochi::Error error;
		const mochi::ModelData model = create_rod_model(p_path, p_settings.radius, error);
		CHECK_CREATED(error, p_settings.name);

		mochi::RodActorParams params;
		params.name = p_settings.name.utf8().get_data();
		params.worldFromLocal = to_superdex(p_transform);
		params.shape = SuperdexContext::get()->CreateModelShape(model, error);
		CHECK_CREATED(error, p_settings.name);
		params.material.linearDensity = (mochi::real)p_settings.density;
		// That of a solid cylinder.
		params.material.linearRotationalInertia = (mochi::real)(p_settings.density * p_settings.radius * p_settings.radius * 0.5);
		params.material.axialStiffness = (mochi::real)p_settings.stretch_stiffness;
		params.material.torsionalStiffness = (mochi::real)p_settings.twist_stiffness;
		params.material.flexuralStiffness = { (mochi::real)p_settings.bend_stiffness, (mochi::real)p_settings.bend_stiffness };
		params.material.massDampingCoefficient = (mochi::real)p_settings.damping;
		params.material.stiffnessDampingCoefficient = (mochi::real)p_settings.internal_damping;
		params.hasGravity = p_settings.has_gravity;
		params.useContactSkin = true;
		apply_contact_settings(p_settings, params.contact);
		params.colliderType = mochi::ColliderType::PointCloud;
		params.pointCloudCollider.radius = (mochi::real)p_settings.thickness;
		params.pointCloudCollider.selfContact = p_settings.self_collision;
		mochi::Actor *actor = p_scene->CreateRodActor(params, error);
		if (actor != nullptr) {
			r_result.actors.push_back(actor);
		}
		CHECK_CREATED(error, p_settings.name);
		return true;
	};
}

SuperdexActorGroup::Builder SuperdexDeformableBuilder::build_soft(const PackedByteArray &p_model, const Transform3D &p_transform, real_t p_scale, const SuperdexSoftSettings &p_settings) {
	return [p_model, p_transform, p_scale, p_settings](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) {
		mochi::Error error;
		const mochi::real scale = (mochi::real)p_scale;
		mochi::SoftActorParams params;
		params.name = p_settings.name.utf8().get_data();
		params.worldFromLocal = to_superdex(p_transform);
		params.shape = SuperdexContext::get()->LoadShapeFromBytes(mochi::Span<const char>((const char *)p_model.ptr(), p_model.size()), mochi::Real3{ scale, scale, scale }, mochi::TransformRT(), error);
		CHECK_CREATED(error, p_settings.name);
		params.material.type = mochi::SoftMaterialType::NeoHookean;
		params.material.neoHookean.youngsModulus = (mochi::real)p_settings.youngs_modulus;
		params.material.neoHookean.poissonRatio = (mochi::real)p_settings.poisson_ratio;
		params.material.density = (mochi::real)p_settings.density;
		params.material.massDampingCoefficient = (mochi::real)p_settings.damping;
		params.material.stiffnessDampingCoefficient = (mochi::real)p_settings.internal_damping;
		params.hasGravity = p_settings.has_gravity;
		apply_contact_settings(p_settings, params.contact);
		mochi::Actor *actor = p_scene->CreateSoftActor(params, error);
		if (actor != nullptr) {
			r_result.actors.push_back(actor);
		}
		CHECK_CREATED(error, p_settings.name);
		return true;
	};
}
