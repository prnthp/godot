/**************************************************************************/
/*  superdex_mesh_builder.cpp                                             */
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

#include "superdex_mesh_builder.h"

#include "core/math/convex_hull.h"
#include "core/templates/hash_map.h"
#include "core/templates/hash_set.h"

static _FORCE_INLINE_ uint64_t edge_key(int32_t p_from, int32_t p_to) {
	return ((uint64_t)(uint32_t)p_from << 32) | (uint32_t)p_to;
}

void SuperdexTriMesh::flip_winding() {
	for (uint32_t i = 0; i < indices.size(); i += 3) {
		SWAP(indices[i + 1], indices[i + 2]);
	}
}

void SuperdexTriMesh::scale(const Vector3 &p_scale) {
	for (Vector3 &vertex : vertices) {
		vertex *= p_scale;
	}
	if (p_scale.x * p_scale.y * p_scale.z < 0.0) {
		flip_winding();
	}
}

AABB SuperdexTriMesh::get_aabb() const {
	AABB aabb;
	for (uint32_t i = 0; i < vertices.size(); i++) {
		if (i == 0) {
			aabb.position = vertices[i];
		} else {
			aabb.expand_to(vertices[i]);
		}
	}
	return aabb;
}

real_t SuperdexTriMesh::get_mean_edge_length() const {
	double sum = 0.0;
	for (uint32_t i = 0; i < indices.size(); i += 3) {
		for (int j = 0; j < 3; j++) {
			sum += vertices[indices[i + j]].distance_to(vertices[indices[i + (j + 1) % 3]]);
		}
	}
	return indices.is_empty() ? 0.0 : sum / indices.size();
}

bool SuperdexTriMesh::is_closed() const {
	// Every edge must be used equally often in both directions.
	HashMap<uint64_t, int> balance;
	for (uint32_t i = 0; i < indices.size(); i += 3) {
		for (int j = 0; j < 3; j++) {
			const int32_t from = indices[i + j];
			const int32_t to = indices[i + (j + 1) % 3];
			balance[edge_key(MIN(from, to), MAX(from, to))] += from < to ? 1 : -1;
		}
	}
	for (const KeyValue<uint64_t, int> &E : balance) {
		if (E.value != 0) {
			return false;
		}
	}
	return !indices.is_empty();
}

void SuperdexTriMesh::thicken_open_parts() {
	// Find the connected parts.
	LocalVector<int32_t> part_of_vertex;
	part_of_vertex.resize(vertices.size());
	for (uint32_t i = 0; i < vertices.size(); i++) {
		part_of_vertex[i] = i;
	}
	const auto find_part = [&](int32_t p_vertex) {
		while (part_of_vertex[p_vertex] != p_vertex) {
			part_of_vertex[p_vertex] = part_of_vertex[part_of_vertex[p_vertex]];
			p_vertex = part_of_vertex[p_vertex];
		}
		return p_vertex;
	};
	HashMap<uint64_t, int> balance;
	for (uint32_t i = 0; i < indices.size(); i += 3) {
		for (int j = 0; j < 3; j++) {
			const int32_t from = indices[i + j];
			const int32_t to = indices[i + (j + 1) % 3];
			part_of_vertex[find_part(from)] = find_part(to);
			balance[edge_key(MIN(from, to), MAX(from, to))] += from < to ? 1 : -1;
		}
	}
	HashSet<int32_t> open_parts;
	for (const KeyValue<uint64_t, int> &E : balance) {
		if (E.value != 0) {
			open_parts.insert(find_part((int32_t)(E.key & 0xffffffff)));
		}
	}
	if (open_parts.is_empty()) {
		return;
	}

	// The SDF needs at least a few cells across, but too much would stick out of the other side of walls.
	const Vector3 size = get_aabb().size;
	const real_t longest = size[size.max_axis_index()];
	const real_t coarsest_cell = Math::pow(size.x * size.y * size.z / 500'000, (real_t)(1.0 / 3.0));
	const real_t thickness = MAX(CLAMP(longest * 0.01, 0.02, 0.5), 2.5 * coarsest_cell);

	LocalVector<Vector3> normals;
	normals.resize_initialized(vertices.size());
	for (uint32_t i = 0; i < indices.size(); i += 3) {
		const Vector3 &a = vertices[indices[i]];
		const Vector3 normal = (vertices[indices[i + 1]] - a).cross(vertices[indices[i + 2]] - a);
		for (int j = 0; j < 3; j++) {
			normals[indices[i + j]] += normal;
		}
	}
	LocalVector<int32_t> back;
	back.resize(vertices.size());
	const uint32_t front_vertex_count = vertices.size();
	for (uint32_t i = 0; i < front_vertex_count; i++) {
		if (open_parts.has(find_part(i))) {
			back[i] = vertices.size();
			vertices.push_back(vertices[i] - normals[i].normalized() * thickness);
		}
	}

	const uint32_t front_index_count = indices.size();
	for (uint32_t i = 0; i < front_index_count; i += 3) {
		if (!open_parts.has(find_part(indices[i]))) {
			continue;
		}
		const int32_t triangle[3] = { indices[i], indices[i + 1], indices[i + 2] };
		for (int j : { 0, 2, 1 }) {
			indices.push_back(back[triangle[j]]);
		}
		for (int j = 0; j < 3; j++) {
			const int32_t from = triangle[j];
			const int32_t to = triangle[(j + 1) % 3];
			if (balance[edge_key(MIN(from, to), MAX(from, to))] != 0) {
				for (int32_t index : { to, from, back[from], to, back[from], back[to] }) {
					indices.push_back(index);
				}
			}
		}
	}
}

void SuperdexTriMesh::subdivide(uint32_t p_min_triangles) {
	while (!indices.is_empty() && indices.size() / 3 < p_min_triangles) {
		HashMap<uint64_t, int32_t> midpoints;
		LocalVector<int32_t> new_indices;
		new_indices.reserve(indices.size() * 4);

		for (uint32_t i = 0; i < indices.size(); i += 3) {
			const int32_t corners[3] = { indices[i], indices[i + 1], indices[i + 2] };
			int32_t middles[3];
			for (int j = 0; j < 3; j++) {
				const int32_t a = corners[j];
				const int32_t b = corners[(j + 1) % 3];
				const uint64_t key = edge_key(MIN(a, b), MAX(a, b));
				const int32_t *existing = midpoints.getptr(key);
				if (existing != nullptr) {
					middles[j] = *existing;
				} else {
					middles[j] = vertices.size();
					vertices.push_back((vertices[a] + vertices[b]) * 0.5);
					midpoints.insert(key, middles[j]);
				}
			}
			const int32_t split[12] = {
				corners[0],
				middles[0],
				middles[2], //
				middles[0],
				corners[1],
				middles[1], //
				middles[2],
				middles[1],
				corners[2], //
				middles[0],
				middles[1],
				middles[2], //
			};
			for (int32_t index : split) {
				new_indices.push_back(index);
			}
		}
		indices = new_indices;
	}
}

static real_t signed_volume(const SuperdexTriMesh &p_mesh, const Vector3 &p_origin) {
	double volume = 0.0;
	for (uint32_t i = 0; i < p_mesh.indices.size(); i += 3) {
		const Vector3 a = p_mesh.vertices[p_mesh.indices[i]] - p_origin;
		const Vector3 b = p_mesh.vertices[p_mesh.indices[i + 1]] - p_origin;
		const Vector3 c = p_mesh.vertices[p_mesh.indices[i + 2]] - p_origin;
		volume += a.dot(b.cross(c)) / 6.0;
	}
	return volume;
}

static Basis outer_product(const Vector3 &p_a, const Vector3 &p_b) {
	return Basis(p_a.x * p_b.x, p_a.x * p_b.y, p_a.x * p_b.z, p_a.y * p_b.x, p_a.y * p_b.y, p_a.y * p_b.z, p_a.z * p_b.x, p_a.z * p_b.y, p_a.z * p_b.z);
}

// From the second moments of a mass distribution to its inertia tensor.
static Basis covariance_to_inertia(const Basis &p_covariance) {
	const real_t trace = p_covariance[0][0] + p_covariance[1][1] + p_covariance[2][2];
	return Basis::from_scale(Vector3(trace, trace, trace)) - p_covariance;
}

SuperdexMassProperties SuperdexMassProperties::from_mesh(const SuperdexTriMesh &p_mesh) {
	SuperdexMassProperties properties;
	const AABB aabb = p_mesh.get_aabb();

	// Relative to the center of the bounding box, for precision.
	const Vector3 origin = aabb.get_center();
	const real_t volume = signed_volume(p_mesh, origin);

	if (p_mesh.is_closed() && volume > CMP_EPSILON2) {
		Vector3 first_moment;
		Basis covariance = Basis(Vector3(), Vector3(), Vector3());
		for (uint32_t i = 0; i < p_mesh.indices.size(); i += 3) {
			const Vector3 a = p_mesh.vertices[p_mesh.indices[i]] - origin;
			const Vector3 b = p_mesh.vertices[p_mesh.indices[i + 1]] - origin;
			const Vector3 c = p_mesh.vertices[p_mesh.indices[i + 2]] - origin;
			const real_t tetrahedron_volume = a.dot(b.cross(c)) / 6.0;
			const Vector3 sum = a + b + c;
			first_moment += sum * (tetrahedron_volume / 4.0);
			covariance += (outer_product(a, a) + outer_product(b, b) + outer_product(c, c) + outer_product(sum, sum)) * (tetrahedron_volume / 20.0);
		}
		const Vector3 center = first_moment / volume;
		properties.mass = volume;
		properties.center_of_mass = origin + center;
		properties.inertia = covariance_to_inertia(covariance - outer_product(center, center) * volume);
	} else {
		const Vector3 size = aabb.size.max(Vector3(0.001, 0.001, 0.001));
		properties.mass = size.x * size.y * size.z;
		properties.center_of_mass = origin;
		properties.inertia = covariance_to_inertia(Basis::from_scale(size * size * (properties.mass / 12.0)));
	}
	return properties;
}

void SuperdexMassProperties::set_mass(real_t p_mass) {
	if (mass > 0.0) {
		inertia *= p_mass / mass;
	}
	mass = p_mass;
}

void SuperdexMassProperties::transform(const Transform3D &p_transform) {
	center_of_mass = p_transform.xform(center_of_mass);
	inertia = p_transform.basis * inertia * p_transform.basis.transposed();
}

void SuperdexMassProperties::add(const SuperdexMassProperties &p_other) {
	const real_t total = mass + p_other.mass;
	if (total <= 0.0) {
		return;
	}
	const Vector3 offset = p_other.center_of_mass - center_of_mass;
	inertia += p_other.inertia + covariance_to_inertia(outer_product(offset, offset) * (mass * p_other.mass / total));
	center_of_mass += offset * (p_other.mass / total);
	mass = total;
}

// A cube from -1 to 1, with `p_divisions` squares along each edge.
static SuperdexTriMesh build_unit_cube(int p_divisions) {
	SuperdexTriMesh mesh;
	HashMap<Vector3i, int32_t> lookup;

	const auto add_vertex = [&](const Vector3i &p_cell) {
		const int32_t *existing = lookup.getptr(p_cell);
		if (existing != nullptr) {
			return *existing;
		}
		const int32_t index = mesh.vertices.size();
		mesh.vertices.push_back(Vector3(p_cell) * (2.0 / p_divisions) - Vector3(1, 1, 1));
		lookup.insert(p_cell, index);
		return index;
	};

	for (int axis = 0; axis < 3; axis++) {
		const int u_axis = (axis + 1) % 3;
		const int v_axis = (axis + 2) % 3;
		for (int side = 0; side < 2; side++) {
			for (int u = 0; u < p_divisions; u++) {
				for (int v = 0; v < p_divisions; v++) {
					int32_t quad[4];
					for (int corner = 0; corner < 4; corner++) {
						Vector3i cell;
						cell[axis] = side * p_divisions;
						cell[u_axis] = u + (corner == 1 || corner == 2);
						cell[v_axis] = v + (corner >= 2);
						quad[corner] = add_vertex(cell);
					}
					if (side == 0) {
						SWAP(quad[1], quad[3]);
					}
					// Alternate the diagonal, so that contacts don't favor a direction.
					const int first = (u + v) % 2;
					for (int corner = 1; corner < 3; corner++) {
						mesh.indices.push_back(quad[first]);
						mesh.indices.push_back(quad[(first + corner) % 4]);
						mesh.indices.push_back(quad[(first + corner + 1) % 4]);
					}
				}
			}
		}
	}
	return mesh;
}

// Revolves a profile of (radius, height) points around the Y axis, from bottom to top. The first and
// last points must be on the axis.
static SuperdexTriMesh build_revolved(const LocalVector<Vector2> &p_profile, int p_segments) {
	SuperdexTriMesh mesh;
	const int rings = p_profile.size() - 2;

	mesh.vertices.push_back(Vector3(0, p_profile[0].y, 0));
	for (int ring = 0; ring < rings; ring++) {
		for (int segment = 0; segment < p_segments; segment++) {
			const real_t angle = Math::TAU * segment / p_segments;
			mesh.vertices.push_back(Vector3(Math::cos(angle) * p_profile[ring + 1].x, p_profile[ring + 1].y, Math::sin(angle) * p_profile[ring + 1].x));
		}
	}
	const int32_t top = mesh.vertices.size();
	mesh.vertices.push_back(Vector3(0, p_profile[rings + 1].y, 0));

	const auto add_triangle = [&](int32_t p_a, int32_t p_b, int32_t p_c) {
		mesh.indices.push_back(p_a);
		mesh.indices.push_back(p_b);
		mesh.indices.push_back(p_c);
	};
	for (int segment = 0; segment < p_segments; segment++) {
		const int next = (segment + 1) % p_segments;
		add_triangle(0, 1 + segment, 1 + next);
		for (int ring = 0; ring + 1 < rings; ring++) {
			const int32_t lower = 1 + ring * p_segments;
			const int32_t upper = lower + p_segments;
			add_triangle(lower + segment, upper + segment, upper + next);
			add_triangle(lower + segment, upper + next, lower + next);
		}
		const int32_t last = 1 + (rings - 1) * p_segments;
		add_triangle(top, last + next, last + segment);
	}
	return mesh;
}

SuperdexTriMesh SuperdexMeshBuilder::build_box(const Vector3 &p_half_extents) {
	SuperdexTriMesh mesh = build_unit_cube(4);
	mesh.scale(p_half_extents);
	return mesh;
}

SuperdexTriMesh SuperdexMeshBuilder::build_sphere(real_t p_radius) {
	SuperdexTriMesh mesh = build_unit_cube(12);
	for (Vector3 &vertex : mesh.vertices) {
		// The tangent evens out the size of the triangles.
		for (int i = 0; i < 3; i++) {
			vertex[i] = Math::tan(vertex[i] * Math::PI / 4.0);
		}
		vertex = vertex.normalized() * p_radius;
	}
	return mesh;
}

SuperdexTriMesh SuperdexMeshBuilder::build_capsule(real_t p_radius, real_t p_height) {
	constexpr int CAP_RINGS = 8;
	constexpr int SIDE_RINGS = 4;
	const real_t half_side = MAX(0.0, p_height * 0.5 - p_radius);

	LocalVector<Vector2> profile;
	for (int i = 0; i <= CAP_RINGS; i++) {
		const real_t angle = Math::PI * 0.5 * i / CAP_RINGS;
		profile.push_back(Vector2(Math::sin(angle), -Math::cos(angle)) * p_radius - Vector2(0, half_side));
	}
	if (half_side > CMP_EPSILON) {
		for (int i = 1; i < SIDE_RINGS; i++) {
			profile.push_back(Vector2(p_radius, Math::lerp(-half_side, half_side, (real_t)i / SIDE_RINGS)));
		}
		profile.push_back(Vector2(p_radius, half_side));
	}
	for (int i = 1; i <= CAP_RINGS; i++) {
		const real_t angle = Math::PI * 0.5 * i / CAP_RINGS;
		profile.push_back(Vector2(Math::cos(angle), Math::sin(angle)) * p_radius + Vector2(0, half_side));
	}
	return build_revolved(profile, 32);
}

SuperdexTriMesh SuperdexMeshBuilder::build_cylinder(real_t p_radius, real_t p_height) {
	constexpr int DIVISIONS = 4;
	const real_t half_height = p_height * 0.5;

	LocalVector<Vector2> profile;
	for (int i = 0; i <= DIVISIONS; i++) {
		profile.push_back(Vector2(p_radius * i / DIVISIONS, -half_height));
	}
	for (int i = 1; i <= DIVISIONS; i++) {
		profile.push_back(Vector2(p_radius, Math::lerp(-half_height, half_height, (real_t)i / DIVISIONS)));
	}
	for (int i = DIVISIONS - 1; i >= 0; i--) {
		profile.push_back(Vector2(p_radius * i / DIVISIONS, half_height));
	}
	return build_revolved(profile, 32);
}

SuperdexTriMesh SuperdexMeshBuilder::build_convex_hull(const Vector<Vector3> &p_points) {
	SuperdexTriMesh mesh;
	Geometry3D::MeshData hull;
	if (p_points.size() < 4 || ConvexHullComputer::convex_hull(p_points, hull) != OK) {
		return mesh;
	}

	for (const Vector3 &vertex : hull.vertices) {
		mesh.vertices.push_back(vertex);
	}
	for (const Geometry3D::MeshData::Face &face : hull.faces) {
		for (uint32_t i = 1; i + 1 < face.indices.size(); i++) {
			mesh.indices.push_back(face.indices[0]);
			mesh.indices.push_back(face.indices[i]);
			mesh.indices.push_back(face.indices[i + 1]);
		}
	}
	if (signed_volume(mesh, mesh.get_aabb().get_center()) < 0.0) {
		mesh.flip_winding();
	}
	mesh.subdivide(128);
	return mesh;
}

SuperdexTriMesh SuperdexMeshBuilder::build_from_faces(const Vector<Vector3> &p_faces) {
	SuperdexTriMesh mesh;
	HashMap<Vector3, int32_t> lookup;

	for (int i = 0; i + 2 < p_faces.size(); i += 3) {
		int32_t triangle[3];
		for (int j = 0; j < 3; j++) {
			const Vector3 &vertex = p_faces[i + j];
			const int32_t *existing = lookup.getptr(vertex);
			if (existing != nullptr) {
				triangle[j] = *existing;
			} else {
				triangle[j] = mesh.vertices.size();
				mesh.vertices.push_back(vertex);
				lookup.insert(vertex, triangle[j]);
			}
		}
		if (triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0]) {
			continue;
		}
		mesh.indices.push_back(triangle[0]);
		mesh.indices.push_back(triangle[2]);
		mesh.indices.push_back(triangle[1]);
	}
	// Only a closed mesh has an inside that can tell whether it's inside out.
	if (mesh.is_closed()) {
		if (signed_volume(mesh, mesh.get_aabb().get_center()) < 0.0) {
			mesh.flip_winding();
		}
	} else {
		mesh.thicken_open_parts();
	}
	mesh.subdivide(64);
	return mesh;
}

SuperdexTriMesh SuperdexMeshBuilder::build_height_map(const Vector<real_t> &p_heights, int p_width, int p_depth) {
	SuperdexTriMesh mesh;
	if (p_width < 2 || p_depth < 2 || p_heights.size() != p_width * p_depth) {
		return mesh;
	}

	real_t lowest = Math::INF;
	for (real_t height : p_heights) {
		if (Math::is_finite(height)) {
			lowest = MIN(lowest, height);
		}
	}
	if (!Math::is_finite(lowest)) {
		return mesh;
	}

	// The top, followed by a flat bottom with the same layout.
	const int32_t bottom = p_width * p_depth;
	for (int layer = 0; layer < 2; layer++) {
		for (int z = 0; z < p_depth; z++) {
			for (int x = 0; x < p_width; x++) {
				const real_t height = p_heights[z * p_width + x];
				const real_t y = layer == 0 ? (Math::is_finite(height) ? height : lowest) : lowest - (real_t)1.0;
				mesh.vertices.push_back(Vector3(x - (p_width - 1) * 0.5, y, z - (p_depth - 1) * 0.5));
			}
		}
	}

	const auto add_quad = [&](int32_t p_a, int32_t p_b, int32_t p_c, int32_t p_d) {
		for (int32_t index : { p_a, p_b, p_c, p_a, p_c, p_d }) {
			mesh.indices.push_back(index);
		}
	};
	for (int z = 0; z + 1 < p_depth; z++) {
		for (int x = 0; x + 1 < p_width; x++) {
			const int32_t corner = z * p_width + x;
			// The same diagonal as Godot's debug mesh.
			add_quad(corner, corner + p_width, corner + p_width + 1, corner + 1);
			add_quad(bottom + corner, bottom + corner + 1, bottom + corner + p_width + 1, bottom + corner + p_width);
		}
	}
	for (int x = 0; x + 1 < p_width; x++) {
		const int32_t far = (p_depth - 1) * p_width + x;
		add_quad(x, x + 1, bottom + x + 1, bottom + x);
		add_quad(far + 1, far, bottom + far, bottom + far + 1);
	}
	for (int z = 0; z + 1 < p_depth; z++) {
		const int32_t left = z * p_width;
		const int32_t right = left + p_width - 1;
		add_quad(left + p_width, left, bottom + left, bottom + left + p_width);
		add_quad(right, right + p_width, bottom + right + p_width, bottom + right);
	}
	return mesh;
}
