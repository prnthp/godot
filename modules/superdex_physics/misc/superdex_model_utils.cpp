/**************************************************************************/
/*  superdex_model_utils.cpp                                              */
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

#include "superdex_model_utils.h"

#include "superdex_conversions.h"

#include "core/crypto/crypto_core.h"
#include "core/error/error_macros.h"
#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/os/os.h"
#include "core/os/thread.h"
#include "core/templates/hash_map.h"
#include "core/templates/safe_refcount.h"
#include "core/templates/sort_array.h"

#include <mochi_physics/utils/mochi_model_utils.h>

static SafeNumeric<uint32_t> bake_count;

bool SuperdexModelUtils::load(const PackedByteArray &p_data, mochi::ModelData &r_model) {
	mochi::Error error;
	r_model = mochi::model_utils::LoadFromBytes(mochi::Span<const char>(reinterpret_cast<const char *>(p_data.ptr()), p_data.size()), error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to read Superdex model: %s", error.GetDescription()));
	return true;
}

PackedByteArray SuperdexModelUtils::save(const mochi::ModelData &p_model) {
	// Superdex can only write this format to a file.
	Error file_error;
	// Models get imported on several threads, which could otherwise end up with the same name.
	const String name = "superdex_model_" + itos(Thread::get_caller_id());
	Ref<FileAccess> file = FileAccess::create_temp(FileAccess::WRITE_READ, name, "h5", false, &file_error);
	ERR_FAIL_COND_V_MSG(file_error != OK, PackedByteArray(), "Failed to create a temporary file for a Superdex model.");
	const String path = file->get_path_absolute();

	mochi::Error error;
	mochi::model_utils::SaveToFile(p_model, path.utf8().get_data(), mochi::FileFormat::H5, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), PackedByteArray(), vformat("Failed to write Superdex model: %s", error.GetDescription()));
	const PackedByteArray bytes = FileAccess::get_file_as_bytes(path);
	ERR_FAIL_COND_V_MSG(bytes.is_empty(), PackedByteArray(), "Failed to read the temporary file of a Superdex model.");
	return bytes;
}

mochi::ModelData SuperdexModelUtils::from_mesh(const SuperdexTriMesh &p_mesh) {
	mochi::ModelData model;
	model.mesh.emplace();
	model.mesh->nodesPerElement = 3;
	model.mesh->coordinates.reserve(p_mesh.vertices.size() * 3);
	for (const Vector3 &vertex : p_mesh.vertices) {
		for (int i = 0; i < 3; i++) {
			model.mesh->coordinates.push_back((mochi::real)vertex[i]);
		}
	}
	model.mesh->connectivity.reserve(p_mesh.indices.size());
	for (int32_t index : p_mesh.indices) {
		model.mesh->connectivity.push_back(index);
	}
	return model;
}

SuperdexTriMesh SuperdexModelUtils::get_visual_surface(const mochi::ModelData &p_model) {
	SuperdexTriMesh surface;
	if (!p_model.visualMesh.has_value() || p_model.visualMesh->nodesPerElement != 3) {
		return surface;
	}
	const mochi::MeshData &mesh = *p_model.visualMesh;
	for (size_t i = 0; i + 2 < mesh.coordinates.size(); i += 3) {
		surface.vertices.push_back(Vector3(mesh.coordinates[i], mesh.coordinates[i + 1], mesh.coordinates[i + 2]));
	}
	for (int index : mesh.connectivity) {
		surface.indices.push_back(index);
	}
	return surface;
}

SuperdexTriMesh SuperdexModelUtils::get_surface(const mochi::ModelData &p_model) {
	SuperdexTriMesh surface;
	if (!p_model.mesh.has_value()) {
		return surface;
	}
	const mochi::MeshData &mesh = *p_model.mesh;
	ERR_FAIL_COND_V_MSG(mesh.nodesPerElement != 3 && mesh.nodesPerElement != 4, surface, "Superdex model has no surface to collide with. It's probably a rod.");

	for (size_t i = 0; i + 2 < mesh.coordinates.size(); i += 3) {
		surface.vertices.push_back(Vector3(mesh.coordinates[i], mesh.coordinates[i + 1], mesh.coordinates[i + 2]));
	}
	if (mesh.nodesPerElement == 3) {
		for (int index : mesh.connectivity) {
			surface.indices.push_back(index);
		}
		return surface;
	}

	// Faces that belong to only one tetrahedron are on the outside.
	struct Face {
		int32_t nodes[3];
		int count = 0;
	};
	HashMap<Vector3i, Face> faces;
	for (size_t i = 0; i + 3 < mesh.connectivity.size(); i += 4) {
		for (int opposite = 0; opposite < 4; opposite++) {
			int32_t nodes[3];
			for (int j = 0, count = 0; j < 4; j++) {
				if (j != opposite) {
					nodes[count++] = mesh.connectivity[i + j];
				}
			}
			const Vector3 &a = surface.vertices[nodes[0]];
			const Vector3 normal = (surface.vertices[nodes[1]] - a).cross(surface.vertices[nodes[2]] - a);
			if (normal.dot(surface.vertices[mesh.connectivity[i + opposite]] - a) > 0.0) {
				SWAP(nodes[1], nodes[2]);
			}

			int32_t sorted[3] = { nodes[0], nodes[1], nodes[2] };
			SortArray<int32_t>().sort(sorted, 3);
			Face &face = faces[Vector3i(sorted[0], sorted[1], sorted[2])];
			memcpy(face.nodes, nodes, sizeof(nodes));
			face.count++;
		}
	}
	for (const KeyValue<Vector3i, Face> &E : faces) {
		if (E.value.count == 1) {
			for (int32_t node : E.value.nodes) {
				surface.indices.push_back(node);
			}
		}
	}
	return surface;
}

SuperdexTriMesh SuperdexModelUtils::get_sdf_surface(const mochi::ModelData &p_model) {
	// Surface nets: one vertex in every cell that the surface passes through.
	SuperdexTriMesh surface;
	if (!p_model.sdf.has_value()) {
		return surface;
	}
	const mochi::GridSdfData &sdf = *p_model.sdf;
	const Vector3i dims(sdf.dims[0], sdf.dims[1], sdf.dims[2]);
	ERR_FAIL_COND_V((size_t)dims.x * dims.y * dims.z != sdf.values.size() || dims.x < 2 || dims.y < 2 || dims.z < 2, surface);

	const Vector3 origin = to_godot(sdf.bounds.GetMin());
	const Vector3 cell = (to_godot(sdf.bounds.GetMax()) - origin) / Vector3(dims - Vector3i(1, 1, 1));
	const auto get_index = [&](const Vector3i &p_node) {
		return p_node.z + dims.z * (p_node.y + dims.y * p_node.x);
	};
	const auto get_value = [&](const Vector3i &p_node) {
		return (real_t)sdf.values[get_index(p_node)];
	};

	HashMap<int, int32_t> cell_vertices;
	const auto get_cell_vertex = [&](const Vector3i &p_cell) {
		const int32_t *existing = cell_vertices.getptr(get_index(p_cell));
		if (existing != nullptr) {
			return *existing;
		}
		Vector3 sum;
		int count = 0;
		for (int axis = 0; axis < 3; axis++) {
			for (int i = 0; i < 4; i++) {
				Vector3i from = p_cell;
				from[(axis + 1) % 3] += i & 1;
				from[(axis + 2) % 3] += i >> 1;
				Vector3i to = from;
				to[axis]++;
				const real_t a = get_value(from);
				const real_t b = get_value(to);
				if ((a < 0.0) != (b < 0.0)) {
					Vector3 position = from;
					position[axis] += a / (a - b);
					sum += position;
					count++;
				}
			}
		}
		const int32_t vertex = surface.vertices.size();
		surface.vertices.push_back(origin + sum / count * cell);
		cell_vertices.insert(get_index(p_cell), vertex);
		return vertex;
	};

	for (int z = 0; z < dims.z; z++) {
		for (int y = 0; y < dims.y; y++) {
			for (int x = 0; x < dims.x; x++) {
				const Vector3i node(x, y, z);
				const bool inside = get_value(node) < 0.0;
				for (int axis = 0; axis < 3; axis++) {
					const int u = (axis + 1) % 3;
					const int v = (axis + 2) % 3;
					Vector3i next = node;
					next[axis]++;
					if (next[axis] >= dims[axis] || node[u] == 0 || node[v] == 0 || node[u] == dims[u] - 1 || node[v] == dims[v] - 1 || inside == (get_value(next) < 0.0)) {
						continue;
					}
					// The four cells around this edge, counter-clockwise when seen from its end.
					int32_t corners[4];
					for (int i = 0; i < 4; i++) {
						Vector3i cell_position = node;
						cell_position[u] -= i == 0 || i == 3 ? 1 : 0;
						cell_position[v] -= i < 2 ? 1 : 0;
						corners[i] = get_cell_vertex(cell_position);
					}
					if (!inside) {
						SWAP(corners[1], corners[3]);
					}
					for (int i : { 0, 1, 2, 0, 2, 3 }) {
						surface.indices.push_back(corners[i]);
					}
				}
			}
		}
	}

	const Vector3 scale = sdf.scale.has_value() ? to_godot(*sdf.scale) : Vector3(1, 1, 1);
	const mochi::TransformRT transform(sdf.rotation.has_value() ? *sdf.rotation : mochi::Quaternion(), sdf.translation.has_value() ? *sdf.translation : mochi::Real3{ 0, 0, 0 });
	const Transform3D from_grid = to_godot(transform).scaled_local(scale);
	for (Vector3 &vertex : surface.vertices) {
		vertex = from_grid.xform(vertex);
	}
	return surface;
}

real_t SuperdexModelUtils::get_sdf_cell_size(const mochi::ModelData &p_model) {
	if (!p_model.sdf.has_value()) {
		return 0.0;
	}
	const mochi::GridSdfData &sdf = *p_model.sdf;
	const real_t scale = sdf.scale.has_value() ? Math::abs((*sdf.scale)[0]) : 1.0;
	return (sdf.bounds.GetMax()[0] - sdf.bounds.GetMin()[0]) / (sdf.dims[0] - 1) * scale;
}

bool SuperdexModelUtils::bake_sdf(mochi::ModelData &r_model, real_t p_cell_size, int p_max_cells) {
	// Coarse meshes have corners that an SDF would round off if the cells were as large as the triangles.
	constexpr real_t MIN_CELLS_ACROSS = 48;

	const SuperdexTriMesh surface = get_surface(r_model);
	ERR_FAIL_COND_V_MSG(surface.indices.is_empty(), false, "Can't bake an SDF without a mesh.");

	mochi::GridSdfParams params;
	const Vector3 size = surface.get_aabb().size + Vector3(1, 1, 1) * (2.0 * params.boundaryPaddingDist);
	real_t cell_size = p_cell_size;
	if (cell_size <= 0.0) {
		cell_size = MIN(surface.get_mean_edge_length() * params.resolutionDelta[0], size[size.max_axis_index()] / MIN_CELLS_ACROSS);
	}
	cell_size = MAX(cell_size, Math::pow(size.x * size.y * size.z / p_max_cells, (real_t)(1.0 / 3.0)));
	params.resolutionMode = mochi::GridSdfResolutionMode::Explicit;
	params.resolutionDelta = { (mochi::real)cell_size, (mochi::real)cell_size, (mochi::real)cell_size };

	mochi::Error error;
	r_model.sdf.reset();
	mochi::model_utils::BakeSdf(r_model, params, error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to bake an SDF: %s", error.GetDescription()));
	bake_count.increment();
	return true;
}

static void remove_old_cache_files(const String &p_directory) {
	constexpr int MAX_FILES = 256;
	const PackedStringArray files = DirAccess::get_files_at(p_directory);
	if (files.size() < MAX_FILES) {
		return;
	}
	String oldest;
	uint64_t oldest_time = UINT64_MAX;
	for (const String &file : files) {
		const uint64_t time = FileAccess::get_modified_time(p_directory.path_join(file));
		if (time < oldest_time) {
			oldest_time = time;
			oldest = file;
		}
	}
	DirAccess::remove_absolute(p_directory.path_join(oldest));
}

bool SuperdexModelUtils::bake_sdf_cached(mochi::ModelData &r_model) {
	constexpr int MAX_CELLS = 500'000;
	constexpr uint64_t MIN_USEC_TO_CACHE = 100'000;
	// Increase this when the same mesh should give a different SDF.
	constexpr int VERSION = 1;

	ERR_FAIL_COND_V(!r_model.mesh.has_value(), false);
	const auto &coordinates = r_model.mesh->coordinates;
	const auto &connectivity = r_model.mesh->connectivity;
	CryptoCore::MD5Context md5;
	unsigned char hash[16];
	md5.start();
	md5.update((const uint8_t *)&VERSION, sizeof(VERSION));
	md5.update((const uint8_t *)coordinates.data(), coordinates.size() * sizeof(mochi::real));
	md5.update((const uint8_t *)connectivity.data(), connectivity.size() * sizeof(int));
	md5.finish(hash);
	const String directory = "user://superdex_sdf_cache";
	const String path = directory.path_join(String::hex_encode_buffer(hash, 16) + ".mochi.h5");

	if (FileAccess::exists(path)) {
		mochi::Error error;
		const PackedByteArray data = FileAccess::get_file_as_bytes(path);
		mochi::ModelData cached = mochi::model_utils::LoadFromBytes(mochi::Span<const char>((const char *)data.ptr(), data.size()), error);
		// A damaged file only means that it has to be baked again.
		if (error.IsOK() && cached.sdf.has_value()) {
			r_model.sdf = cached.sdf;
			return true;
		}
	}

	const uint64_t start = OS::get_singleton()->get_ticks_usec();
	if (!bake_sdf(r_model, 0.0, MAX_CELLS)) {
		return false;
	}
	// Tests have no user folder.
	const bool can_cache = DirAccess::exists("user://");
	if (can_cache && OS::get_singleton()->get_ticks_usec() - start >= MIN_USEC_TO_CACHE && DirAccess::make_dir_recursive_absolute(directory) == OK) {
		remove_old_cache_files(directory);
		mochi::ModelData cached;
		cached.mesh = r_model.mesh;
		cached.sdf = r_model.sdf;
		// Another instance of the game may be reading it.
		const String temporary_path = path + vformat(".%d.tmp", OS::get_singleton()->get_process_id());
		Ref<FileAccess> file = FileAccess::open(temporary_path, FileAccess::WRITE);
		if (file.is_valid() && file->store_buffer(save(cached))) {
			file.unref();
			DirAccess::rename_absolute(temporary_path, path);
		}
	}
	return true;
}

uint32_t SuperdexModelUtils::get_bake_count() {
	return bake_count.get();
}
