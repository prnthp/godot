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

#pragma once

#include "../nodes/superdex_articulation_3d.h"
#include "../nodes/superdex_attachment_3d.h"
#include "../nodes/superdex_debugger_3d.h"
#include "../nodes/superdex_deformable_body_3d.h"
#include "../nodes/superdex_prefab_3d.h"
#include "../objects/superdex_body_3d.h"
#include "../objects/superdex_debug_drawing.h"
#include "../objects/superdex_soft_body_3d.h"
#include "../resources/superdex_sdf_shape_3d.h"
#include "../superdex_context.h"
#include "../superdex_physics_server_3d.h"
#include "../superdex_project_settings.h"
#include "superdex_test_world.h"

#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/object/callable_mp.h"
#include "core/os/os.h"
#include "scene/main/scene_tree.h"
#include "scene/main/window.h"
#include "scene/resources/3d/box_shape_3d.h"
#include "scene/resources/3d/capsule_shape_3d.h"
#include "scene/resources/3d/primitive_meshes.h"
#include "scene/resources/3d/sphere_shape_3d.h"
#include "scene/resources/3d/world_boundary_shape_3d.h"
#include "scene/scene_string_names.h"
#include "servers/physics_3d/physics_server_3d_manager.h"
#include "tests/test_macros.h"
#include "tests/test_tools.h"
#include "tests/test_utils.h"

namespace TestSuperdexPhysics {

TEST_CASE("[SuperdexPhysics] Server can be selected") {
	CHECK(PhysicsServer3DManager::get_singleton()->find_server_id(SuperdexPhysicsServer3D::SERVER_NAME) != -1);
}

TEST_CASE("[SuperdexPhysics] Only active spaces are stepped") {
	World world;
	const RID inactive = world.server->space_create();
	CHECK(world.server->space_is_active(world.space));
	CHECK_FALSE(world.server->space_is_active(inactive));

	world.step();
	CHECK(world.get_space()->get_last_step() == doctest::Approx(STEP));
	CHECK(world.server->get_space(inactive)->get_last_step() == 0.0);

	world.server->set_active(false);
	world.step();
	CHECK(world.get_space()->get_steps_finished() == 1);
	world.server->free_rid(inactive);
}

TEST_CASE("[SuperdexPhysics] Free fall is the same with and without async stepping") {
	Vector3 positions[2];
	for (int i = 0; i < 2; i++) {
		World world(i == 1);
		const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(1, 10, 2));
		world.step(30);
		positions[i] = world.get_position(body);
		CHECK(world.get_velocity(body).y == doctest::Approx(-9.8 * 0.5).epsilon(0.001));
		CHECK(world.get_space()->get_steps_finished() == 30);
		CHECK(world.get_space()->get_ticks_skipped() == 0);
	}
	CHECK(positions[0].y == doctest::Approx(10.0 - 9.8 * STEP * STEP * 30 * 31 / 2).epsilon(0.001));
	CHECK(positions[0] == positions[1]);
}

TEST_CASE("[SuperdexPhysics] Async stepping catches up with ticks that come too fast") {
	World world(true);
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(0, 100, 0));
	world.step(2);
	// Two ticks per frame, like a game that runs at 30 FPS.
	for (int i = 0; i < 15; i++) {
		world.server->step(STEP);
		world.server->step(STEP);
		OS::get_singleton()->delay_usec(5000);
		world.server->sync();
	}
	world.step(2);
	CHECK(world.get_space()->get_ticks_skipped() == 0);
	CHECK(world.get_velocity(body).y == doctest::Approx(-9.8 * STEP * 34).epsilon(0.001));
}

TEST_CASE("[SuperdexPhysics] Results of a running step don't undo later changes") {
	World world(true);
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(0, 10, 0));
	const RID removed = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(5, 10, 0));
	world.step(5);

	world.server->step(STEP);
	world.server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 50, 0)));
	world.server->body_set_state(body, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3(3, 0, 0));
	world.server->body_set_space(removed, RID());
	world.get_space()->wait_for_step();
	CHECK(world.get_position(body) == Vector3(0, 50, 0));
	CHECK(world.get_velocity(body) == Vector3(3, 0, 0));

	world.step();
	CHECK(world.get_position(body).x == doctest::Approx(3.0 * STEP).epsilon(0.001));
	CHECK(world.get_position(body).y == doctest::Approx(50.0).epsilon(0.001));
}

TEST_CASE("[SuperdexPhysics] Every shape comes to rest on every kind of ground") {
	World world;
	PhysicsServer3D *server = world.server;

	Dictionary capsule;
	capsule["radius"] = 0.3;
	capsule["height"] = 1.2;
	Dictionary cylinder;
	cylinder["radius"] = 0.4;
	cylinder["height"] = 0.8;
	PackedVector3Array octahedron = { Vector3(0.5, 0.3, 0.5), Vector3(-0.5, 0.3, 0.5), Vector3(0.5, 0.3, -0.5), Vector3(-0.5, 0.3, -0.5), Vector3(0.5, -0.3, 0.5), Vector3(-0.5, -0.3, 0.5), Vector3(0.5, -0.3, -0.5), Vector3(-0.5, -0.3, -0.5) };
	struct Case {
		const char *name;
		RID shape;
		real_t height;
	};
	const Case cases[] = {
		{ "box", world.add_box(Vector3(1, 0.5, 1)), 0.25 },
		{ "sphere", world.add_sphere(0.5), 0.5 },
		{ "capsule", world.add_shape(server->capsule_shape_create(), capsule), 0.6 },
		{ "cylinder", world.add_shape(server->cylinder_shape_create(), cylinder), 0.4 },
		{ "convex", world.add_shape(server->convex_polygon_shape_create(), octahedron), 0.3 },
	};

	PackedVector3Array floor_faces = { Vector3(-20, 0, -20), Vector3(20, 0, -20), Vector3(20, 0, 20), Vector3(-20, 0, -20), Vector3(20, 0, 20), Vector3(-20, 0, 20) };
	Dictionary concave;
	concave["faces"] = floor_faces;
	concave["backface_collision"] = false;
	Dictionary height_map;
	Vector<real_t> heights;
	heights.resize_initialized(41 * 41);
	height_map["width"] = 41;
	height_map["depth"] = 41;
	height_map["heights"] = heights;
	height_map["min_height"] = 0.0;
	height_map["max_height"] = 0.0;
	const RID grounds[] = {
		world.add_shape(server->world_boundary_shape_create(), Plane(0, 1, 0, 0)),
		world.add_box(Vector3(40, 2, 40)),
		world.add_shape(server->concave_polygon_shape_create(), concave),
		world.add_shape(server->heightmap_shape_create(), height_map),
	};

	LocalVector<RID> bodies;
	for (int i = 0; i < 4; i++) {
		// Far apart, except for the infinite plane, which gets its own height.
		const Vector3 origin(i * 100.0, i == 0 ? -50.0 : 0.0, 0);
		world.add_body(PS3DE::BODY_MODE_STATIC, grounds[i], origin - Vector3(0, i == 1 ? 1.0 : 0.0, 0));
		for (int j = 0; j < 5; j++) {
			bodies.push_back(world.add_body(PS3DE::BODY_MODE_RIGID, cases[j].shape, origin + Vector3(j * 3.0 - 6.0, cases[j].height + 0.05, 0)));
		}
	}
	world.step(120);
	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < 5; j++) {
			INFO("Ground ", i, ", ", cases[j].name);
			const RID body = bodies[i * 5 + j];
			CHECK(Math::abs(world.get_position(body).y - (i == 0 ? -50.0 : 0.0) - cases[j].height) < 0.02);
			CHECK(world.get_velocity(body).length() < 0.05);
		}
	}
}

TEST_CASE("[SuperdexPhysics] Bodies with several shapes behave like one rigid body") {
	World world;
	PhysicsServer3D *server = world.server;
	const RID cube = world.add_box(Vector3(1, 1, 1));
	const RID welded = world.add_body(PS3DE::BODY_MODE_RIGID, RID(), Vector3(0, 10, 0));
	server->body_add_shape(welded, cube, Transform3D(Basis(), Vector3(0, 0, 0)));
	server->body_add_shape(welded, cube, Transform3D(Basis(), Vector3(1, 0, 0)));
	const RID single = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(2, 1, 1)), Vector3(0.5, 10, 10));
	for (const RID &body : { welded, single }) {
		server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 4.0);
	}
	CHECK(server->body_get_direct_state(welded)->get_center_of_mass_local().is_equal_approx(Vector3(0.5, 0, 0)));
	CHECK(server->body_get_direct_state(welded)->get_inverse_inertia().is_equal_approx(server->body_get_direct_state(single)->get_inverse_inertia()));

	world.step(2);
	for (const RID &body : { welded, single }) {
		const Vector3 center = server->body_get_direct_state(body)->get_center_of_mass();
		server->body_apply_impulse(body, Vector3(0, 0, 4), center + Vector3(1, 0, 0));
	}
	world.step(20);
	CHECK(world.get_velocity(single).z == doctest::Approx(1.0).epsilon(0.001));
	CHECK(world.get_spin(single).y == doctest::Approx(-4.0 / (4.0 * 5.0 / 12.0)).epsilon(0.05));
	CHECK(world.get_velocity(welded).distance_to(world.get_velocity(single)) < 0.001);
	CHECK(world.get_spin(welded).distance_to(world.get_spin(single)) < 0.001);
	const Vector3 offset = world.get_transform(welded).xform(Vector3(0.5, 0, 0)) - world.get_transform(single).origin;
	CHECK(offset.distance_to(Vector3(0, 0, -10)) < 0.001);

	// It also has to land on all its shapes.
	world.add_ground();
	server->body_set_state(welded, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 0.55, 0)));
	server->body_set_state(welded, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3());
	server->body_set_state(welded, PS3DE::BODY_STATE_ANGULAR_VELOCITY, Vector3());
	world.step(90);
	CHECK(Math::abs(world.get_position(welded).y - 0.5) < 0.02);
	CHECK(world.get_transform(welded).basis.get_column(0).dot(Vector3(1, 0, 0)) > 0.999);
}

TEST_CASE("[SuperdexPhysics] Forces, gravity scale, damping and custom integration") {
	World world;
	PhysicsServer3D *server = world.server;
	const RID sphere = world.add_sphere(0.5);
	const auto add = [&](int p_index) {
		const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, sphere, Vector3(p_index * 5.0, 0, 0));
		server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 2.0);
		server->body_set_param(body, PS3DE::BODY_PARAM_GRAVITY_SCALE, 0.0);
		return body;
	};

	const RID weightless = add(0);
	const RID heavy = add(1);
	server->body_set_param(heavy, PS3DE::BODY_PARAM_GRAVITY_SCALE, 2.0);
	const RID pushed = add(2);
	const RID constant = add(3);
	server->body_set_constant_force(constant, Vector3(4, 0, 0));
	const RID damped = add(4);
	server->body_set_param(damped, PS3DE::BODY_PARAM_LINEAR_DAMP, 1.0);
	server->body_set_state(damped, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3(0, 0, 5));
	server->body_set_state(damped, PS3DE::BODY_STATE_ANGULAR_VELOCITY, Vector3(0, 3, 0));
	server->body_set_param(damped, PS3DE::BODY_PARAM_ANGULAR_DAMP, 1.0);
	const RID custom = add(5);
	server->body_set_param(custom, PS3DE::BODY_PARAM_GRAVITY_SCALE, 1.0);
	server->body_set_omit_force_integration(custom, true);

	for (int i = 0; i < 60; i++) {
		server->body_apply_central_force(pushed, Vector3(0, 6, 0));
		world.step();
	}
	CHECK(world.get_position(weightless) == Vector3());
	CHECK(world.get_velocity(heavy).y == doctest::Approx(-19.6).epsilon(0.001));
	CHECK(world.get_velocity(pushed).y == doctest::Approx(3.0).epsilon(0.001));
	CHECK(world.get_velocity(constant).x == doctest::Approx(2.0).epsilon(0.001));
	CHECK(world.get_velocity(damped).z == doctest::Approx(5.0 * Math::exp(-1.0)).epsilon(0.03));
	// Superdex's default integrator slows down rotation a bit by itself.
	CHECK(world.get_spin(damped).y == doctest::Approx(3.0 * Math::exp(-1.0)).epsilon(0.08));
	CHECK(world.get_velocity(custom) == Vector3());

	// Forces only last for one tick.
	world.step(10);
	CHECK(world.get_velocity(pushed).y == doctest::Approx(3.0).epsilon(0.001));
}

TEST_CASE("[SuperdexPhysics] Integration method") {
	real_t spins[2];
	const int old_method = SuperdexProjectSettings::integration_method;
	for (int i = 0; i < 2; i++) {
		SuperdexProjectSettings::integration_method = i;
		World world;
		const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_sphere(0.5));
		world.server->body_set_state(body, PS3DE::BODY_STATE_ANGULAR_VELOCITY, Vector3(0, 10, 0));
		world.step(60);
		spins[i] = world.get_spin(body).y;
	}
	SuperdexProjectSettings::integration_method = old_method;
	MESSAGE("Spin after 1 s: ", spins[0], " with Backward Euler, ", spins[1], " with BDF2");
	CHECK(spins[1] > spins[0]);
}

TEST_CASE("[SuperdexPhysics] Maximum solver iterations") {
	// A heavy ball at the end of a chain of light rods falls from the side.
	const int old_iterations = SuperdexProjectSettings::max_solver_iterations;
	// The default method slows down rotation by itself.
	const int old_method = SuperdexProjectSettings::integration_method;
	SuperdexProjectSettings::integration_method = 1;
	real_t speeds[2];
	for (int i = 0; i < 2; i++) {
		SuperdexProjectSettings::max_solver_iterations = i == 0 ? 4 : 20;
		World world;
		PhysicsServer3D *server = world.server;
		const RID rod_shape = world.add_sphere(0.05);
		RID previous;
		for (int j = 0; j < 7; j++) {
			const bool is_ball = j == 6;
			const Vector3 position(0.065 + 0.13 * j, 2, 0);
			const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, rod_shape, position);
			server->body_set_param(body, PS3DE::BODY_PARAM_MASS, is_ball ? 5.0 : 0.1);
			server->body_set_collision_layer(body, 0);
			server->body_set_collision_mask(body, 0);
			const RID joint = server->joint_create();
			world.rids.push_back(joint);
			const Vector3 pivot(0.13 * j, 2, 0);
			if (previous.is_valid()) {
				server->joint_make_pin(joint, previous, Vector3(0.065, 0, 0), body, Vector3(-0.065, 0, 0));
			} else {
				server->joint_make_pin(joint, body, Vector3(-0.065, 0, 0), RID(), pivot);
			}
			previous = body;
		}
		speeds[i] = 0.0;
		for (int j = 0; j < 40; j++) {
			world.step(1);
			speeds[i] = MAX(speeds[i], world.get_velocity(previous).length());
		}
	}
	SuperdexProjectSettings::max_solver_iterations = old_iterations;
	SuperdexProjectSettings::integration_method = old_method;
	MESSAGE("Highest speed: ", speeds[0], " with 4 iterations, ", speeds[1], " with 20");
	CHECK(speeds[1] > speeds[0]);
	CHECK(speeds[1] == doctest::Approx(Math::sqrt(2.0 * 9.8 * 0.845)).epsilon(0.05));
}

TEST_CASE("[SuperdexPhysics] Collision layers and exceptions") {
	World world;
	PhysicsServer3D *server = world.server;
	const RID ground = world.add_ground();
	server->body_set_collision_layer(ground, 1);
	server->body_set_collision_mask(ground, 0);
	const RID box = world.add_box(Vector3(1, 1, 1));

	const RID collides = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.55, 0));
	const RID other_layer = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(5, 0.55, 0));
	server->body_set_collision_mask(other_layer, 2);
	const RID excepted = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(10, 0.55, 0));
	server->body_add_collision_exception(excepted, ground);
	world.step(30);
	CHECK(world.get_position(collides).y > 0.45);
	CHECK(world.get_position(other_layer).y < 0.0);
	CHECK(world.get_position(excepted).y < 0.0);

	// Changing shapes recreates the ground, which must keep the exceptions. Removing them works too.
	server->body_set_shape_transform(ground, 0, Transform3D(Basis(), Vector3(0, -0.001, 0)));
	for (const RID &body : { other_layer, excepted }) {
		Transform3D transform = world.get_transform(body);
		transform.origin.y = 0.55;
		server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, transform);
		server->body_set_state(body, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3());
	}
	server->body_set_collision_mask(other_layer, 1);
	world.step(30);
	CHECK(world.get_position(other_layer).y > 0.45);
	CHECK(world.get_position(excepted).y < 0.0);

	Transform3D transform = world.get_transform(excepted);
	transform.origin.y = 0.55;
	server->body_set_state(excepted, PS3DE::BODY_STATE_TRANSFORM, transform);
	server->body_set_state(excepted, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3());
	server->body_remove_collision_exception(excepted, ground);
	world.step(30);
	CHECK(world.get_position(excepted).y > 0.45);
}

TEST_CASE("[SuperdexPhysics] Moving platforms and conveyor belts carry bodies") {
	const int old_substeps = SuperdexProjectSettings::substeps;
	for (int substeps : { 1, 4 }) {
		SuperdexProjectSettings::substeps = substeps;
		World world;
		PhysicsServer3D *server = world.server;
		const RID slab = world.add_box(Vector3(10, 1, 10));
		const RID box = world.add_box(Vector3(1, 1, 1));

		const RID platform = world.add_body(PS3DE::BODY_MODE_KINEMATIC, slab, Vector3(0, -0.5, 0));
		const RID passenger = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.5, 0));
		const RID belt = world.add_body(PS3DE::BODY_MODE_STATIC, slab, Vector3(0, -0.5, 50));
		const RID cargo = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.5, 50));
		server->body_set_state(belt, PS3DE::BODY_STATE_LINEAR_VELOCITY, Vector3(1, 0, 0));

		for (int i = 0; i < 120; i++) {
			server->body_set_state(platform, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3((i + 1) * STEP, -0.5, 0)));
			world.step();
			if (i == 60) {
				CHECK(world.get_velocity(platform).x == doctest::Approx(1.0).epsilon(0.01));
			}
		}
		INFO("Substeps: ", substeps);
		CHECK(world.get_velocity(passenger).x == doctest::Approx(1.0).epsilon(0.05));
		CHECK(world.get_position(passenger).x > 1.7);
		CHECK(world.get_velocity(cargo).x == doctest::Approx(1.0).epsilon(0.05));
		CHECK(world.get_position(belt) == Vector3(0, -0.5, 50));

		// It has to stop too.
		world.step(60);
		CHECK(world.get_velocity(passenger).length() < 0.05);
	}
	SuperdexProjectSettings::substeps = old_substeps;
}

TEST_CASE("[SuperdexPhysics] Axis locks") {
	World world;
	PhysicsServer3D *server = world.server;
	const RID box = world.add_box(Vector3(1, 1, 1));
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(1, 5, 0));
	server->body_set_axis_lock(body, PS3DE::BODY_AXIS_LINEAR_Y, true);
	const RID upright = world.add_body(PS3DE::BODY_MODE_RIGID_LINEAR, box, Vector3(10, 5, 0));
	world.step(5);
	for (const RID &rid : { body, upright }) {
		server->body_apply_impulse(rid, Vector3(1, 0, 0), Vector3(0, 0.5, 0));
	}
	world.step(30);
	CHECK(world.get_position(body).y == doctest::Approx(5.0).epsilon(0.0001));
	CHECK(world.get_velocity(body).x == doctest::Approx(1.0).epsilon(0.001));
	CHECK(world.get_spin(body).z < -1.0);
	CHECK(world.get_position(upright).y < 4.0);
	CHECK(world.get_spin(upright).length() < 0.001);
	CHECK(world.get_transform(upright).basis.is_equal_approx(Basis()));

	server->body_set_axis_lock(body, PS3DE::BODY_AXIS_LINEAR_Y, false);
	world.step(30);
	CHECK(world.get_position(body).y < 4.5);
}

static void count_state_sync(PhysicsDirectBodyState3D *p_state, int64_t p_counter) {
	(*reinterpret_cast<int *>(p_counter))++;
}

static void integrate(PhysicsDirectBodyState3D *p_state, const Variant &p_acceleration) {
	p_state->set_linear_velocity(p_state->get_linear_velocity() + (Vector3)p_acceleration * p_state->get_step());
}

TEST_CASE("[SuperdexPhysics] Callbacks and sleeping") {
	World world;
	PhysicsServer3D *server = world.server;
	world.add_ground();
	const RID box = world.add_box(Vector3(1, 1, 1));
	int syncs = 0;
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.5, 0));
	server->body_set_state_sync_callback(body, callable_mp_static(&count_state_sync).bind((int64_t)&syncs));

	const RID custom = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(20, 20, 0));
	server->body_set_omit_force_integration(custom, true);
	server->body_set_force_integration_callback(custom, callable_mp_static(&integrate), Vector3(0, 0, 2));
	world.step(31);
	CHECK(syncs == 30);
	// `get_step` is 0 until the first step finished.
	CHECK(world.get_velocity(custom).z == doctest::Approx(1.0).epsilon(0.05));
	CHECK(world.get_velocity(custom).y == 0.0);
	server->body_set_space(custom, RID());

	world.step(400);
	CHECK((bool)server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING));
	CHECK(server->get_process_info(PS3DE::INFO_ACTIVE_OBJECTS) == 0);
	syncs = 0;
	world.step(10);
	CHECK(syncs == 0);

	server->body_apply_central_impulse(body, Vector3(0, 3, 0));
	CHECK_FALSE((bool)server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING));
	world.step(5);
	CHECK(world.get_position(body).y > 0.6);
}

TEST_CASE("[SuperdexPhysics] Concave dynamic bodies collide with their actual shape") {
	// A square ring that drops over a post.
	World world;
	PhysicsServer3D *server = world.server;
	world.add_ground();
	PackedVector3Array faces;
	const auto add_quad = [&](const Vector3 &a, const Vector3 &b, const Vector3 &c, const Vector3 &d) {
		for (const Vector3 &vertex : { a, b, c, a, c, d }) {
			faces.push_back(vertex);
		}
	};
	const Vector3 corners[4] = { Vector3(1, 0, 1), Vector3(1, 0, -1), Vector3(-1, 0, -1), Vector3(-1, 0, 1) };
	for (int i = 0; i < 4; i++) {
		const Vector3 up(0, 0.2, 0);
		const Vector3 o0 = corners[i];
		const Vector3 o1 = corners[(i + 1) % 4];
		const Vector3 i0 = o0 * 0.5;
		const Vector3 i1 = o1 * 0.5;
		// Godot's front faces are clockwise.
		add_quad(o0 + up, i0 + up, i1 + up, o1 + up);
		add_quad(o0 - up, o1 - up, i1 - up, i0 - up);
		add_quad(o0 - up, o0 + up, o1 + up, o1 - up);
		add_quad(i0 - up, i1 - up, i1 + up, i0 + up);
	}
	Dictionary data;
	data["faces"] = faces;
	data["backface_collision"] = false;
	const RID ring_shape = world.add_shape(server->concave_polygon_shape_create(), data);
	world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(0.6, 2, 0.6)), Vector3(0, 1, 0));
	const RID ring = world.add_body(PS3DE::BODY_MODE_RIGID, ring_shape, Vector3(0, 2.5, 0));
	CHECK(server->body_get_direct_state(ring)->get_center_of_mass_local().length() < 0.001);
	world.step(120);
	CHECK(Math::abs(world.get_position(ring).y - 0.2) < 0.03);
}

// These need Superdex's headers, which don't mix with the ones above.
PackedByteArray make_box_model(const Vector3 &p_size);
uint32_t get_sdf_bake_count();

TEST_CASE("[SuperdexPhysics] Models keep their baked SDF and collide with it") {
	World world;
	PhysicsServer3D *server = world.server;
	world.add_ground();
	const RID shape = world.add_shape(server->custom_shape_create(), make_box_model(Vector3(1, 0.5, 1)));
	const uint32_t bake_count = get_sdf_bake_count();

	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, shape, Vector3(0, 0.3, 0));
	const RID scaled = world.add_body(PS3DE::BODY_MODE_RIGID, RID(), Vector3(5, 0.6, 0));
	server->body_add_shape(scaled, shape, Transform3D(Basis::from_scale(Vector3(2, 2, 2))));
	world.step(90);
	CHECK(Math::abs(world.get_position(body).y - 0.25) < 0.02);
	CHECK(Math::abs(world.get_position(scaled).y - 0.5) < 0.02);
	CHECK(get_sdf_bake_count() == bake_count);

	const RID stretched = world.add_body(PS3DE::BODY_MODE_RIGID, RID(), Vector3(10, 0.8, 0));
	server->body_add_shape(stretched, shape, Transform3D(Basis::from_scale(Vector3(1, 3, 1))));
	world.step(90);
	CHECK(Math::abs(world.get_position(stretched).y - 0.75) < 0.02);
	CHECK(get_sdf_bake_count() == bake_count + 1);
}

TEST_CASE("[SceneTree][SuperdexPhysics] Baked model from a Godot mesh") {
	// Different along each axis, to check the order of the grid.
	const Vector3 half(0.5, 1.0, 0.25);
	Ref<BoxMesh> box;
	box.instantiate();
	box->set_size(half * 2.0);
	Ref<SuperdexModel> model;
	model.instantiate();
	CHECK(model->get_element_type() == SuperdexModel::ELEMENT_NONE);
	REQUIRE(model->create_from_mesh(box) == OK);
	CHECK(model->get_element_type() == SuperdexModel::ELEMENT_TRIANGLES);
	CHECK(model->get_aabb().is_equal_approx(AABB(-half, half * 2.0)));

	const auto check_sdf_surface = [&](const Vector3 &p_half) {
		const PackedVector3Array surface = model->get_sdf_surface_faces();
		REQUIRE(surface.size() > 0);
		AABB aabb(surface[0], Vector3());
		bool outward = true;
		for (int i = 0; i < surface.size(); i += 3) {
			for (int j = 0; j < 3; j++) {
				aabb.expand_to(surface[i + j]);
			}
			// Around a box, a clockwise triangle's normal points away from the center.
			const Plane plane(surface[i], surface[i + 1], surface[i + 2]);
			outward &= plane.d > -0.001;
		}
		CHECK(outward);
		CHECK((aabb.size - p_half * 2.0).length() < 0.05);
		CHECK(aabb.get_center().length() < 0.02);
	};
	check_sdf_surface(half);

	const String path = TestUtils::get_temp_path("box.mochi.h5");
	REQUIRE(model->save_file(path) == OK);
	const uint32_t bake_count = get_sdf_bake_count();
	REQUIRE(model->load_file(path, true) == OK);
	CHECK(model->has_sdf());
	CHECK(get_sdf_bake_count() == bake_count);
	const Vector3 rotated(half.x, half.z, half.y);
	CHECK((model->get_aabb().size - rotated * 2.0).length() < 0.001);
	check_sdf_surface(rotated);

	Ref<SuperdexSDFShape3D> shape;
	shape.instantiate();
	shape->set_model(model);
	CHECK(shape->get_enclosing_radius() == doctest::Approx(half.length()).epsilon(0.001));
}

TEST_CASE("[SuperdexPhysics] Baked models from collision shapes") {
	World world;
	Ref<BoxShape3D> box;
	box.instantiate();
	CHECK_FALSE(SuperdexModel::needs_baking(box));
	CHECK_FALSE(SuperdexModel::needs_baking(box, Vector3(1, 2, 3)));
	Ref<SphereShape3D> sphere;
	sphere.instantiate();
	CHECK_FALSE(SuperdexModel::needs_baking(sphere));
	CHECK(SuperdexModel::needs_baking(sphere, Vector3(1, 2, 1)));
	Ref<WorldBoundaryShape3D> boundary;
	boundary.instantiate();
	CHECK_FALSE(SuperdexModel::needs_baking(boundary));

	Ref<CapsuleShape3D> capsule;
	capsule.instantiate();
	capsule->set_radius(0.2);
	capsule->set_height(1.0);
	REQUIRE(SuperdexModel::needs_baking(capsule));
	Ref<SuperdexModel> model;
	model.instantiate();
	REQUIRE(model->create_from_shape(capsule) == OK);
	CHECK((model->get_aabb().size - Vector3(0.4, 1.0, 0.4)).length() < 0.01);

	// Cells are half as large as the edges by default. The grid is rounded, so they can be a bit smaller.
	const PackedVector3Array faces = model->get_surface_faces();
	real_t edge_length = 0.0;
	for (int i = 0; i < faces.size(); i += 3) {
		edge_length += (faces[i].distance_to(faces[i + 1]) + faces[i + 1].distance_to(faces[i + 2]) + faces[i + 2].distance_to(faces[i])) / faces.size();
	}
	const auto check_cell_size = [&](real_t p_expected) {
		CHECK(model->get_sdf_cell_size() <= p_expected * 1.001);
		CHECK(model->get_sdf_cell_size() > p_expected * 0.8);
	};
	check_cell_size(edge_length * 0.5);
	REQUIRE(model->bake_sdf(0.02) == OK);
	check_cell_size(0.02);
	CHECK(model->get_sdf_resolution_mode() == SuperdexModel::SDF_RESOLUTION_EXPLICIT);
	CHECK(model->get_sdf_resolution_delta().is_equal_approx(Vector3(0.02, 0.02, 0.02)));
	model->set_sdf_resolution_mode(SuperdexModel::SDF_RESOLUTION_MEAN_EDGE);
	model->set_sdf_resolution_delta(Vector3(0.25, 0.25, 0.25));
	REQUIRE(model->bake_sdf() == OK);
	check_cell_size(edge_length * 0.25);

	Ref<SuperdexSDFShape3D> shape;
	shape.instantiate();
	CHECK_FALSE(SuperdexModel::needs_baking(shape));
	shape->set_model(model);
	CHECK_FALSE(SuperdexModel::needs_baking(shape));
	CHECK_FALSE(SuperdexModel::needs_baking(shape, Vector3(2, 2, 2)));
	CHECK(SuperdexModel::needs_baking(shape, Vector3(1, 2, 1)));

	// It lands like the original, without baking anything.
	world.add_ground();
	const uint32_t bake_count = get_sdf_bake_count();
	const RID baked = world.add_body(PS3DE::BODY_MODE_RIGID, shape->get_rid(), Vector3(0, 0.6, 0));
	world.step(60);
	CHECK(get_sdf_bake_count() == bake_count);
	const RID original = world.add_body(PS3DE::BODY_MODE_RIGID, capsule->get_rid(), Vector3(5, 0.6, 0));
	world.step(60);
	CHECK(get_sdf_bake_count() == bake_count + 1);
	CHECK(Math::abs(world.get_position(baked).y - 0.5) < 0.02);
	CHECK(Math::abs(world.get_position(original).y - 0.5) < 0.02);
}

TEST_CASE("[SuperdexPhysics] SDF parameters") {
	const Vector3 size(0.4, 1.0, 0.2);
	Ref<BoxMesh> box;
	box.instantiate();
	box->set_size(size);
	Ref<SuperdexModel> model;
	model.instantiate();
	REQUIRE(model->create_from_mesh(box) == OK);

	// Every mode, with the length that it refers to. The edges are those of the model, which has smaller triangles.
	const PackedVector3Array faces = model->get_surface_faces();
	real_t shortest = Math::INF;
	real_t longest = 0.0;
	real_t sum = 0.0;
	for (int i = 0; i < faces.size(); i++) {
		const real_t length = faces[i].distance_to(faces[i % 3 == 2 ? i - 2 : i + 1]);
		shortest = MIN(shortest, length);
		longest = MAX(longest, length);
		sum += length;
	}
	const real_t references[SuperdexModel::SDF_RESOLUTION_MAX] = { size.y, size.z, (size.x + size.y + size.z) / (real_t)3.0, longest, shortest, sum / faces.size(), 1.0 };
	const real_t padding = 0.03;
	model->set_sdf_boundary_padding(padding);
	const Vector3 grid_size = size + Vector3(1, 1, 1) * 2.0 * padding;
	for (int mode = 0; mode < SuperdexModel::SDF_RESOLUTION_MAX; mode++) {
		CAPTURE(mode);
		// Different along each axis.
		const Vector3 cell(0.021, 0.043, 0.0123);
		model->set_sdf_resolution_mode((SuperdexModel::SDFResolutionMode)mode);
		model->set_sdf_resolution_delta(cell / references[mode]);
		REQUIRE(model->bake_sdf() == OK);
		CHECK(model->get_sdf_grid_resolution() == Vector3i((grid_size / cell).ceil()));
		CHECK(model->get_sdf_aabb().is_equal_approx(AABB(-grid_size * 0.5, grid_size)));
	}

	model->set_sdf_resolution_delta(Vector3(1, 1, 1));
	REQUIRE(model->bake_sdf() == OK);
	CHECK(model->get_sdf_grid_resolution() == Vector3i(6, 6, 6));
	model->set_sdf_min_grid_resolution(Vector3i(10, 20, 30));
	REQUIRE(model->bake_sdf() == OK);
	CHECK(model->get_sdf_grid_resolution() == Vector3i(10, 20, 30));

	// Too many cells.
	ERR_PRINT_OFF;
	model->set_sdf_resolution_delta(Vector3(0.0001, 0.0001, 0.0001));
	REQUIRE(model->bake_sdf() == OK);
	const Vector3i resolution = model->get_sdf_grid_resolution();
	CHECK((int64_t)resolution.x * resolution.y * resolution.z <= 2'000'000);
	CHECK((int64_t)resolution.x * resolution.y * resolution.z > 1'800'000);
	model->set_sdf_min_grid_resolution(Vector3i(1000, 1000, 1000));
	CHECK(model->bake_sdf() != OK);
	CHECK(model->get_sdf_grid_resolution() == resolution);

	// Invalid values are ignored.
	model->set_sdf_resolution_delta(Vector3(0.5, 0, 0.5));
	model->set_sdf_boundary_padding(-1.0);
	model->set_sdf_min_grid_resolution(Vector3i(0, 6, 6));
	ERR_PRINT_ON;
	CHECK(model->get_sdf_resolution_delta().is_equal_approx(Vector3(0.0001, 0.0001, 0.0001)));
	CHECK(model->get_sdf_boundary_padding() == doctest::Approx(padding));
	CHECK(model->get_sdf_min_grid_resolution() == Vector3i(1000, 1000, 1000));

	// Files that were saved before there were these parameters.
	model.instantiate();
	model->set("cell_size", 0.0);
	model->set("relative_cell_size", 0.3);
	CHECK(model->get_sdf_resolution_mode() == SuperdexModel::SDF_RESOLUTION_MEAN_EDGE);
	CHECK(model->get_sdf_resolution_delta().is_equal_approx(Vector3(0.3, 0.3, 0.3)));
	model.instantiate();
	model->set("cell_size", 0.05);
	model->set("relative_cell_size", 0.3);
	CHECK(model->get_sdf_resolution_mode() == SuperdexModel::SDF_RESOLUTION_EXPLICIT);
	CHECK(model->get_sdf_resolution_delta().is_equal_approx(Vector3(0.05, 0.05, 0.05)));
}

SuperdexActorGroup::Builder make_prefab_builder(const Ref<SuperdexPrefab> &p_prefab, const Transform3D &p_transform, real_t p_scale);
Vector<Transform3D> run_prefab_directly(const String &p_prefab, const String &p_root, const Transform3D &p_transform, int p_steps, double p_step);

// A door on a hinge in a nested prefab, next to a box that falls on it.
String write_test_prefab() {
	const String folder = TestUtils::get_temp_path("superdex_prefab");
	DirAccess::make_dir_recursive_absolute(folder.path_join("nested"));
	const auto write = [&](const String &p_name, const String &p_text) {
		FileAccess::open(folder.path_join(p_name), FileAccess::WRITE)->store_string(p_text);
	};
	write(".superdex_root", "");
	const PackedByteArray box = make_box_model(Vector3(1, 0.1, 0.5));
	FileAccess::open(folder.path_join("box.mochi.h5"), FileAccess::WRITE)->store_buffer(box);
	write("nested/hinge.mochi_prefab", R"({
		"actors": { "articulated": [ {
			"name": "hinge",
			"joints": [
				{ "name": "base_joint", "type": "Hard" },
				{ "name": "door_joint", "type": "Revolute", "axis": [0, 1, 0],
					"parentLinkFromJoint": { "translation": [0.5, 0, 0], "rotation": [0, 0, 0, 1] },
					"minLimit": [0, -0.5, 0], "maxLimit": [0, 0.7, 0], "limitStiffness": 100000.0, "limitDamping": 100.0 }
			],
			"links": [
				{ "name": "base", "parentLink": -1, "density": 1000, "shape": "box.mochi.h5", "colliderType": "Sdf" },
				{ "name": "door", "parentLink": 0, "density": 1000, "shape": "./../box.mochi.h5", "colliderType": "Sdf",
					"parentJointFromLink": { "translation": [0.6, 0, 0], "rotation": [0, 0, 0, 1] } }
			]
		} ] },
		"contactFilter": { "actorContactSymmetric": [ { "actors": ["hinge/base", "hinge/door"], "enable": false } ] }
	})");
	write("main.mochi_prefab", R"({
		"actors": { "rigid": [ { "name": "box", "density": 500, "shape": "./box.mochi.h5", "colliderType": "Sdf", "translation": [1.2, 0.1, 1] } ] },
		"prefabs": [ { "name": "left", "path": "./nested/hinge.mochi_prefab", "translation": [0, 0, 0], "scale": 1.0 } ]
	})");
	return folder;
}

TEST_CASE("[SuperdexPhysics] Prefabs behave like in Superdex") {
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);
	CHECK(prefab->get_actor_paths() == PackedStringArray({ "left/hinge", "left/hinge/base", "left/hinge/door", "box" }));
	CHECK(prefab->get_source_files().size() == 3);

	World world;
	const Transform3D transform(Basis(Vector3(1, 0, 0), -Math::PI / 2.0), Vector3(1, 2, 3));
	Ref<SuperdexActorGroup> group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(prefab, transform, 1.0))));
	CHECK_FALSE(group->is_ready());
	world.get_space()->add_object(group);
	world.step(40);
	REQUIRE(group->is_ready());

	const Vector<Transform3D> expected = run_prefab_directly(folder.path_join("main.mochi_prefab"), folder, transform, 40, STEP);
	REQUIRE(expected.size() == group->get_actor_count());
	for (int i = 0; i < expected.size(); i++) {
		CHECK(group->get_state(i).transform.is_equal_approx(expected[i]));
	}

	// The door hangs down until its limit.
	const SuperdexActorGroup::ActorInfo info = group->get_info(0);
	CHECK(info.type == SuperdexActorGroup::ACTOR_ARTICULATED);
	CHECK(info.dof_count == 1);
	REQUIRE(info.joints.size() == 2);
	CHECK(info.joints[1].name == "door_joint");
	CHECK(info.joints[1].lower_limits[0] == doctest::Approx(-0.5));
	CHECK(info.joints[1].upper_limits[0] == doctest::Approx(0.7));
	CHECK(group->get_info(2).type == SuperdexActorGroup::ACTOR_LINK);
	CHECK(group->get_state(0).dof_positions[0] == doctest::Approx(0.7).epsilon(0.1));

	group->set_dof_positions(0, PackedFloat64Array({ -0.3 }));
	world.step();
	CHECK(group->get_state(0).dof_positions[0] == doctest::Approx(-0.3).epsilon(0.05));

	// Everything starts again, but larger.
	group->rebuild_actors(make_prefab_builder(prefab, transform, 2.0));
	CHECK(group->is_ready());
	world.step();
	REQUIRE(group->is_ready());
	CHECK(group->get_state(1).transform.origin.is_equal_approx(transform.origin));
	const Vector3 box_position = transform.xform(Vector3(1.2, 0.1, 1) * 2.0);
	CHECK(group->get_state(3).transform.origin.distance_to(box_position) < 0.01);
	CHECK(group->get_info(3).mass == doctest::Approx(500 * 0.05 * 8).epsilon(0.02));

	world.get_space()->remove_object(group);
	world.step();
}

TEST_CASE("[SuperdexPhysics] Prefabs can refer to files next to their root folder") {
	const String folder = write_test_prefab();
	const String root = folder.path_join("tasks");
	DirAccess::make_dir_recursive_absolute(root.path_join("scene"));
	const auto write = [&](const String &p_file, const String &p_reference) {
		const Ref<FileAccess> file = FileAccess::open(root.path_join(p_file), FileAccess::WRITE);
		file->store_string(vformat(R"({ "prefabs": [{ "name": "all", "path": "%s" }] })", p_reference));
		return root.path_join(p_file);
	};
	(void)write(".superdex_root", "");
	const Ref<FileAccess> crate = FileAccess::open(folder.path_join("crate.mochi_prefab"), FileAccess::WRITE);
	crate->store_string(R"({ "actors": { "rigid": [{ "name": "crate", "shape": "./box.mochi.h5" }] } })");
	crate->close();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	// Paths are relative to the root folder, or to the folder of the prefab if they only make sense there.
	CHECK(prefab->load_file(write("scene/from_root.mochi_prefab", "../crate.mochi_prefab"), root) == OK);
	CHECK(prefab->load_file(write("scene/from_folder.mochi_prefab", "../../crate.mochi_prefab")) == OK);
	CHECK(prefab->get_actor_paths().has("all/crate"));

	// Paths can be relative to different folders in the same prefab.
	const Ref<FileAccess> mixed = FileAccess::open(root.path_join("scene/mixed.mochi_prefab"), FileAccess::WRITE);
	mixed->store_string(R"({ "prefabs": [{ "name": "a", "path": "./../inner/box.mochi_prefab" }, { "name": "b", "path": "inner/box.mochi_prefab" }] })");
	mixed->close();
	DirAccess::make_dir_recursive_absolute(root.path_join("inner"));
	REQUIRE(DirAccess::copy_absolute(folder.path_join("crate.mochi_prefab"), root.path_join("inner/box.mochi_prefab")) == OK);
	REQUIRE(DirAccess::copy_absolute(folder.path_join("box.mochi.h5"), root.path_join("inner/box.mochi.h5")) == OK);
	CHECK(prefab->load_file(root.path_join("scene/mixed.mochi_prefab")) == OK);
	CHECK(prefab->get_actor_paths() == PackedStringArray({ "a/crate", "b/crate" }));
}

TEST_CASE("[SuperdexPhysics][SceneTree] Prefab nodes match the prefab") {
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);

	SuperdexPrefab3D *root = memnew(SuperdexPrefab3D);
	root->set_prefab(prefab);
	root->create_actor_nodes();
	SuperdexActor3D *door = root->get_actor("left/hinge/door");
	REQUIRE(door != nullptr);
	CHECK(String(root->get_path_to(door)) == "left/hinge/door");
	CHECK(Object::cast_to<SuperdexArticulation3D>(root->get_actor("left/hinge")) != nullptr);
	CHECK(root->get_actor("missing") == nullptr);

	// Z is up in SuperDex Studio.
	ERR_PRINT_OFF; // Another physics engine is used.
	SceneTree::get_singleton()->get_root()->add_child(root);
	ERR_PRINT_ON;
	CHECK(root->get_actor("box")->get_global_position().is_equal_approx(Vector3(1.2, 1, -0.1)));
	CHECK(door->get_global_position().is_equal_approx(Vector3(1.1, 0, 0)));
	CHECK(door->get_child_count() == 1);
	memdelete(root);
}

RID get_ray_collider(World &p_world, const Vector3 &p_from, const Vector3 &p_to, Vector3 &r_position) {
	PS3DT::RayParameters parameters;
	parameters.from = p_from;
	parameters.to = p_to;
	PS3DT::RayResult result;
	p_world.server->sync();
	const bool hit = p_world.server->space_get_direct_state(p_world.space)->intersect_ray(parameters, result);
	r_position = result.position;
	return hit ? result.rid : RID();
}

TEST_CASE("[SuperdexPhysics] Queries find bodies where they are") {
	World world;
	const RID ground = world.add_ground();
	const RID box = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(0, 3, 0));
	const RID model = world.server->custom_shape_create();
	world.add_shape(model, make_box_model(Vector3(1, 2, 1)));
	const RID model_body = world.add_body(PS3DE::BODY_MODE_STATIC, model, Vector3(5, 1, 0));

	Vector3 position;
	world.step();
	CHECK(get_ray_collider(world, Vector3(0, 10, 0), Vector3(0, -1, 0), position) == box);
	CHECK(position.y == doctest::Approx(world.get_position(box).y + 0.5).epsilon(0.001));

	world.step(120);
	CHECK(get_ray_collider(world, Vector3(0, 10, 0), Vector3(0, -1, 0), position) == box);
	CHECK(position.y == doctest::Approx(1.0).epsilon(0.01));
	CHECK(get_ray_collider(world, Vector3(2, 10, 0), Vector3(2, -1, 0), position) == ground);
	CHECK(get_ray_collider(world, Vector3(5, 10, 0), Vector3(5, -1, 0), position) == model_body);
	CHECK(position.y == doctest::Approx(2.0).epsilon(0.001));

	world.server->body_set_collision_layer(box, 2);
	PS3DT::RayParameters parameters;
	parameters.from = Vector3(0, 10, 0);
	parameters.to = Vector3(0, -1, 0);
	parameters.collision_mask = 1;
	PS3DT::RayResult result;
	CHECK(world.server->space_get_direct_state(world.space)->intersect_ray(parameters, result));
	CHECK(result.rid == ground);

	// Like `CharacterBody3D` does it.
	const RID character = world.add_body(PS3DE::BODY_MODE_KINEMATIC, world.add_sphere(0.5), Vector3(3, 1, 0));
	PS3DT::MotionParameters motion(Transform3D(Basis(), Vector3(3, 1, 0)), Vector3(4, 0, 0), 0.001);
	PS3DT::MotionResult motion_result;
	CHECK(world.server->body_test_motion(character, motion, &motion_result));
	CHECK(motion_result.travel.x == doctest::Approx(1.0).epsilon(0.02));
	CHECK(motion_result.collisions[0].collider == model_body);
}

static LocalVector<RID> bodies_in_area;

static void area_body_changed(int p_status, const RID &p_body, uint64_t p_instance, int p_body_shape, int p_area_shape) {
	if (p_status == PS3DE::AREA_BODY_ADDED) {
		bodies_in_area.push_back(p_body);
	} else {
		bodies_in_area.erase(p_body);
	}
}

TEST_CASE("[SuperdexPhysics] Areas detect bodies and change their gravity") {
	bodies_in_area.clear();
	World world;
	const RID shape = world.add_box(Vector3(1, 1, 1));
	const RID inside = world.add_body(PS3DE::BODY_MODE_RIGID, shape, Vector3(0, 0, 0));
	const RID outside = world.add_body(PS3DE::BODY_MODE_RIGID, shape, Vector3(10, 0, 0));

	const RID area = world.server->area_create();
	world.rids.push_back(area);
	world.server->area_add_shape(area, world.add_box(Vector3(6, 6, 6)));
	world.server->area_set_collision_mask(area, 1);
	world.server->area_set_monitor_callback(area, callable_mp_static(&area_body_changed));
	world.server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_REPLACE);
	world.server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_VECTOR, Vector3(0, 1, 0));
	world.server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY, 2.0);
	world.server->area_set_space(area, world.space);

	world.step(5);
	REQUIRE(bodies_in_area.size() == 1);
	CHECK(bodies_in_area[0] == inside);
	CHECK(world.server->body_get_direct_state(inside)->get_total_gravity().is_equal_approx(Vector3(0, 2, 0)));
	CHECK(world.server->body_get_direct_state(outside)->get_total_gravity().is_equal_approx(Vector3(0, -9.8, 0)));
	const real_t start_velocity = world.get_velocity(inside).y;
	world.step(30);
	CHECK(world.get_velocity(inside).y - start_velocity == doctest::Approx(2.0 * 30 * STEP).epsilon(0.01));
	CHECK(world.get_velocity(outside).y == doctest::Approx(-9.8 * 35 * STEP).epsilon(0.01));

	world.server->body_set_state(inside, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(-10, 0, 0)));
	world.step(3);
	CHECK(bodies_in_area.is_empty());
	CHECK(world.server->body_get_direct_state(inside)->get_total_gravity().is_equal_approx(Vector3(0, -9.8, 0)));
}

TEST_CASE("[SuperdexPhysics] Queries find the actors of prefabs") {
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);

	World world;
	Ref<SuperdexActorGroup> group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(prefab, Transform3D(), 1.0))));
	const LocalVector<ObjectID> colliders = { ObjectID(uint64_t(1)), ObjectID(uint64_t(2)), ObjectID(uint64_t(3)), ObjectID(uint64_t(4)) };
	group->set_colliders(colliders);
	world.get_space()->add_object(group);
	world.step(2);

	Vector3 position;
	const RID body = get_ray_collider(world, Vector3(0, 5, 0), Vector3(0, -5, 0), position);
	CHECK(body.is_valid());
	CHECK(position.y == doctest::Approx(0.05).epsilon(0.01));
	CHECK(world.server->body_get_object_instance_id(body) == colliders[1]);
	CHECK(world.server->body_get_direct_state(body) != nullptr);

	world.get_space()->remove_object(group);
	world.step(2);
	CHECK(get_ray_collider(world, Vector3(0, 5, 0), Vector3(0, -5, 0), position) == RID());
}

// Angle of a body around the Z axis.
static real_t get_roll(const World &p_world, RID p_body) {
	const Vector3 x = p_world.get_transform(p_body).basis.get_column(0);
	return Math::atan2(x.y, x.x);
}

TEST_CASE("[SuperdexPhysics] Hinge joints") {
	World world;
	const RID box = world.add_box(Vector3(1, 0.2, 0.2));
	const RID joint = world.server->joint_create();
	world.rids.push_back(joint);

	SUBCASE("Limits hold") {
		// It starts horizontally and falls to the right of the hinge.
		const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0.5, 5, 0));
		world.server->joint_make_hinge(joint, body, Transform3D(Basis(), Vector3(-0.5, 0, 0)), RID(), Transform3D(Basis(), Vector3(0, 5, 0)));
		world.server->hinge_joint_set_flag(joint, PS3DE::HINGE_JOINT_FLAG_USE_LIMIT, true);
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_LIMIT_LOWER, Math::deg_to_rad(-20.0));
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_LIMIT_UPPER, Math::deg_to_rad(30.0));
		world.step(120);
		CHECK(get_roll(world, body) == doctest::Approx(Math::deg_to_rad(-30.0)).epsilon(0.01));
		const Vector3 pivot = world.get_transform(body).xform(Vector3(-0.5, 0, 0));
		CHECK(pivot.distance_to(Vector3(0, 5, 0)) < 0.001);

		// Limits can change at any time, and don't depend on where the body is by then.
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_LIMIT_UPPER, Math::deg_to_rad(60.0));
		world.step(120);
		CHECK(get_roll(world, body) == doctest::Approx(Math::deg_to_rad(-60.0)).epsilon(0.01));

		world.server->joint_clear(joint);
		world.step(60);
		CHECK(world.get_position(body).y < 3.0);
	}

	SUBCASE("Motors reach their velocity") {
		const RID a = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0.5, 5, 0));
		world.server->body_set_param(a, PS3DE::BODY_PARAM_MASS, 10.0);
		world.server->joint_make_hinge(joint, a, Transform3D(Basis(), Vector3(-0.5, 0, 0)), RID(), Transform3D(Basis(), Vector3(0, 5, 0)));
		world.server->hinge_joint_set_flag(joint, PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR, true);
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, -2.0);
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE, 100.0);
		world.step(30);
		CHECK(world.get_spin(a).z == doctest::Approx(2.0).epsilon(0.002));
		CHECK(get_roll(world, a) == doctest::Approx(1.0).epsilon(0.05));

		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, 0.0);
		world.step(30);
		const real_t roll = get_roll(world, a);
		world.step(60);
		CHECK(get_roll(world, a) == doctest::Approx(roll).epsilon(0.002));

		// Too weak to hold its weight, which needs up to 49 Nm.
		world.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE, 0.1);
		world.step(30);
		CHECK(get_roll(world, a) < 0.5);
	}

	SUBCASE("Between two bodies") {
		const RID a = world.add_body(PS3DE::BODY_MODE_KINEMATIC, box, Vector3(-0.5, 5, 0));
		const RID b = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0.5, 5, 0));
		world.server->joint_make_hinge(joint, a, Transform3D(Basis(), Vector3(0.5, 0, 0)), b, Transform3D(Basis(), Vector3(-0.5, 0, 0)));
		world.server->joint_disable_collisions_between_bodies(joint, true);
		for (int i = 1; i <= 60; i++) {
			world.server->body_set_state(a, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(-0.5 + i * 0.01, 5, 0)));
			world.step();
		}
		const Vector3 pivot = world.get_transform(b).xform(Vector3(-0.5, 0, 0));
		CHECK(pivot.distance_to(world.get_transform(a).xform(Vector3(0.5, 0, 0))) < 0.002);
		CHECK(get_roll(world, b) < -0.5);

		// The joint goes away with its body.
		world.rids.erase(a);
		world.server->free_rid(a);
		world.step(60);
		CHECK(world.get_position(b).y < 3.0);
	}
}

TEST_CASE("[SuperdexPhysics] Other joints") {
	World world;
	const RID box = world.add_box(Vector3(0.4, 0.4, 0.4));
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 5, 0));
	const RID joint = world.server->joint_create();
	world.rids.push_back(joint);
	const Transform3D at_body(Basis(), Vector3(0, 5, 0));

	SUBCASE("Pin") {
		world.server->joint_make_pin(joint, body, Vector3(-1, 0, 0), RID(), Vector3(-1, 5, 0));
		real_t max_error = 0.0;
		real_t lowest = 5.0;
		for (int i = 0; i < 120; i++) {
			world.step();
			max_error = MAX(max_error, world.get_transform(body).xform(Vector3(-1, 0, 0)).distance_to(Vector3(-1, 5, 0)));
			lowest = MIN(lowest, world.get_position(body).y);
		}
		CHECK(max_error < 0.001);
		CHECK(lowest == doctest::Approx(4.0).epsilon(0.005));
	}

	SUBCASE("Slider") {
		// The X axis of the joint points down.
		const Basis down(Vector3(0, 0, 1), -Math::PI * 0.5);
		world.server->joint_make_slider(joint, body, Transform3D(down, Vector3()), RID(), Transform3D(down, at_body.origin));
		world.server->slider_joint_set_param(joint, PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER, 1.5);
		world.server->body_apply_torque_impulse(body, Vector3(1, 1, 1));
		world.server->body_apply_central_impulse(body, Vector3(1, 0, 1));
		world.step(120);
		CHECK(world.get_position(body).distance_to(Vector3(0, 3.5, 0)) < 0.002);
		CHECK(world.get_transform(body).basis.is_equal_approx(Basis()));
	}

	SUBCASE("Cone twist") {
		// Attached below its top, so it leans over until it reaches the limit.
		const Basis up(Vector3(0, 0, 1), Math::PI * 0.5);
		world.server->joint_make_cone_twist(joint, body, Transform3D(up, Vector3(0, -1, 0)), RID(), Transform3D(up, Vector3(0, 4, 0)));
		world.server->cone_twist_joint_set_param(joint, PS3DE::CONE_TWIST_JOINT_SWING_SPAN, 0.5);
		world.server->cone_twist_joint_set_param(joint, PS3DE::CONE_TWIST_JOINT_TWIST_SPAN, 0.2);
		world.server->body_apply_central_impulse(body, Vector3(1, 0, 0.7));
		world.server->body_apply_torque_impulse(body, Vector3(0, 1, 0));
		world.step(180);
		const real_t swing = world.get_transform(body).basis.get_column(1).angle_to(Vector3(0, 1, 0));
		CHECK(swing > 0.49);
		CHECK(swing < 0.56);
	}

	SUBCASE("6DOF limits") {
		world.server->joint_make_generic_6dof(joint, body, Transform3D(), RID(), at_body);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT, 1.0);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_LINEAR_LOWER_LIMIT, -2.0);
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT, false);
		world.server->body_apply_central_impulse(body, Vector3(1, 0, 1));
		world.server->body_apply_torque_impulse(body, Vector3(1, 0.05, 1));
		world.step(120);
		// It may bounce off the limit a little.
		CHECK(world.get_position(body).x < 1.001);
		CHECK(world.get_position(body).x > 0.95);
		CHECK(world.get_position(body).y == doctest::Approx(3.0).epsilon(0.001));
		CHECK(Math::abs(world.get_position(body).z) < 0.001);
		CHECK(world.get_spin(body).y > 0.1);
		CHECK(world.get_transform(body).basis.get_column(1).angle_to(Vector3(0, 1, 0)) < 0.001);
	}

	SUBCASE("6DOF springs and motors") {
		world.server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 2.0);
		world.server->joint_make_generic_6dof(joint, body, Transform3D(), RID(), at_body);
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, false);
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR, true);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY, 1.5);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT, 1000.0);
		world.server->body_add_constant_central_force(body, Vector3(-10, 0, 0));
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, false);
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING, true);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS, 100.0);
		world.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_LINEAR_SPRING_DAMPING, 20.0);
		world.step(180);
		CHECK(world.get_velocity(body).x == doctest::Approx(1.5).epsilon(0.01));
		// The weight of 19.6 N stretches the spring by 0.196 m.
		CHECK(world.get_position(body).y == doctest::Approx(5.0 - 0.196).epsilon(0.001));
		CHECK(Math::abs(world.get_position(body).z) < 0.001);
	}
}

TEST_CASE("[SuperdexPhysics] Single rotation axes can be locked") {
	World world;
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(0.4, 0.4, 0.4)));
	world.server->body_set_param(body, PS3DE::BODY_PARAM_GRAVITY_SCALE, 0.0);
	world.server->body_set_axis_lock(body, PS3DE::BODY_AXIS_ANGULAR_X, true);
	world.server->body_set_axis_lock(body, PS3DE::BODY_AXIS_ANGULAR_Z, true);
	world.server->body_apply_torque_impulse(body, Vector3(1, 0.05, 1));
	world.step(60);
	CHECK(world.get_spin(body).y > 1.0);
	CHECK(Math::abs(world.get_spin(body).x) < 0.001);
	CHECK(world.get_transform(body).basis.get_column(1).angle_to(Vector3(0, 1, 0)) < 0.001);

	world.server->body_set_axis_lock(body, PS3DE::BODY_AXIS_ANGULAR_X, false);
	world.server->body_apply_torque_impulse(body, Vector3(0.05, 0, 0));
	world.step(5);
	CHECK(world.get_spin(body).x > 0.5);
}

TEST_CASE("[SuperdexPhysics] Contacts") {
	World world;
	const RID ground = world.add_ground();
	world.server->body_attach_object_instance_id(ground, ObjectID((uint64_t)42));
	const RID box = world.add_box(Vector3(0.5, 0.5, 0.5));
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.25, 0));
	const RID top = world.add_body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 0.75, 0));
	world.server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 3.0);
	const PhysicsDirectBodyState3D *state = world.server->body_get_direct_state(body);
	world.step(60);
	CHECK(state->get_contact_count() == 0);

	world.server->body_set_max_contacts_reported(body, 1000);
	world.step(5);
	Vector3 from_ground;
	Vector3 from_top;
	for (int i = 0; i < state->get_contact_count(); i++) {
		if (state->get_contact_collider(i) == ground) {
			from_ground += state->get_contact_impulse(i);
			CHECK(state->get_contact_collider_id(i) == ObjectID((uint64_t)42));
			CHECK(state->get_contact_local_normal(i).is_equal_approx(Vector3(0, 1, 0)));
			CHECK(Math::abs(state->get_contact_local_position(i).y) < 0.01);
		} else {
			CHECK(state->get_contact_collider(i) == top);
			CHECK(state->get_contact_local_normal(i).is_equal_approx(Vector3(0, -1, 0)));
			from_top += state->get_contact_impulse(i);
		}
	}
	// It carries its own weight and that of the other box.
	CHECK((from_ground / STEP).distance_to(Vector3(0, 4.0 * 9.8, 0)) < 0.1);
	CHECK((from_top / STEP).distance_to(Vector3(0, -9.8, 0)) < 0.1);

	// Both are reported even if there's little space.
	world.server->body_set_max_contacts_reported(body, 2);
	world.server->body_apply_central_impulse(body, Vector3(0.1, 0, 0));
	world.step(2);
	REQUIRE(state->get_contact_count() == 2);
	CHECK(state->get_contact_collider(0) != state->get_contact_collider(1));
}

// A horizontal sheet. Every quad has its own vertices, like in many imported meshes.
static void make_sheet(real_t p_size, int p_quads, PackedVector3Array &r_vertices, PackedInt32Array &r_indices) {
	const real_t quad = p_size / p_quads;
	for (int x = 0; x < p_quads; x++) {
		for (int z = 0; z < p_quads; z++) {
			const int first = r_vertices.size();
			for (int i = 0; i < 4; i++) {
				r_vertices.push_back(Vector3((x + (i & 1)) * quad - p_size * 0.5, 0, (z + (i >> 1)) * quad - p_size * 0.5));
			}
			for (const int offset : { 0, 1, 2, 1, 3, 2 }) {
				r_indices.push_back(first + offset);
			}
		}
	}
}

static RID add_sheet(World &r_world, const Vector3 &p_position, real_t p_size = 1.0, int p_quads = 8) {
	PackedVector3Array vertices;
	PackedInt32Array indices;
	make_sheet(p_size, p_quads, vertices, indices);
	const RID sheet = r_world.server->soft_body_create();
	r_world.rids.push_back(sheet);
	r_world.server->get_soft_body(sheet)->set_triangles(vertices, indices);
	r_world.server->soft_body_set_space(sheet, r_world.space);
	r_world.server->soft_body_set_transform(sheet, Transform3D(Basis(), p_position));
	return sheet;
}

TEST_CASE("[SuperdexPhysics] Soft bodies fall, collide and can be pushed") {
	World world;
	const RID sheet = add_sheet(world, Vector3(0, 1, 0));
	// It's already there before the first step.
	CHECK(world.server->soft_body_get_point_global_position(sheet, 0).is_equal_approx(Vector3(-0.5, 1, -0.5)));
	CHECK(world.server->soft_body_get_bounds(sheet).is_equal_approx(AABB(Vector3(-0.5, 1, -0.5), Vector3(1, 0, 1))));
	world.server->soft_body_set_damping_coefficient(sheet, 0.0);
	world.server->soft_body_set_total_mass(sheet, 2.0);
	world.server->soft_body_apply_central_impulse(sheet, Vector3(1, 0, 0));
	world.step(15);
	// Vertices in the same place are one point.
	const Vector3 point = world.server->soft_body_get_point_global_position(sheet, 1);
	CHECK(point.is_equal_approx(world.server->soft_body_get_point_global_position(sheet, 8 * 4)));
	const real_t fallen = 0.5 * 9.8 * STEP * STEP * 15 * 16;
	CHECK(point.y == doctest::Approx(1.0 - fallen).epsilon(0.01));
	CHECK(point.x == doctest::Approx(-0.375 + 0.5 * STEP * 15).epsilon(0.02));

	world.add_ground();
	world.step(120);
	const AABB bounds = world.server->soft_body_get_bounds(sheet);
	CHECK(bounds.position.y > -0.001);
	CHECK(bounds.size.y < 0.05);
}

TEST_CASE("[SuperdexPhysics] Soft bodies can be pinned") {
	World world;
	const RID sheet = add_sheet(world, Vector3(0, 2, 0));
	const int corner = 0;
	world.server->soft_body_pin_point(sheet, corner, true);
	CHECK(world.server->soft_body_is_point_pinned(sheet, corner));
	world.step(120);
	const Vector3 start(-0.5, 2, -0.5);
	CHECK(world.server->soft_body_get_point_global_position(sheet, corner).distance_to(start) < 0.001);
	// It hangs from it.
	CHECK(world.server->soft_body_get_bounds(sheet).get_center().y < 1.7);
	CHECK(world.server->soft_body_get_bounds(sheet).position.y > 0.5);

	SUBCASE("The pin moves") {
		world.server->soft_body_move_point(sheet, corner, start + Vector3(0.2, 0.1, 0));
		world.step(2);
		CHECK(world.server->soft_body_get_point_global_position(sheet, corner).distance_to(start + Vector3(0.2, 0.1, 0)) < 0.001);
	}
	SUBCASE("Settings can change without letting go") {
		const AABB before = world.server->soft_body_get_bounds(sheet);
		world.server->soft_body_set_total_mass(sheet, 1.5);
		world.server->soft_body_set_linear_stiffness(sheet, 0.6);
		world.step(1);
		const AABB after = world.server->soft_body_get_bounds(sheet);
		CHECK(before.position.distance_to(after.position) < 0.05);
		CHECK(world.server->soft_body_get_point_global_position(sheet, corner).distance_to(start) < 0.001);
	}
	SUBCASE("It falls when it's released") {
		world.server->soft_body_remove_all_pinned_points(sheet);
		CHECK_FALSE(world.server->soft_body_is_point_pinned(sheet, corner));
		world.step(20);
		CHECK(world.server->soft_body_get_point_global_position(sheet, corner).y < 1.7);
	}
}

TEST_CASE("[SuperdexPhysics] Soft bodies use collision layers and exceptions") {
	World world;
	const RID ball = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_sphere(0.3), Vector3(0, 0.5, 0));
	const RID sheet = add_sheet(world, Vector3(0, 0.9, 0));
	bool collides = false;

	SUBCASE("By default they collide") {
		collides = true;
	}
	SUBCASE("Layers") {
		world.server->body_set_collision_layer(ball, 2);
		world.server->body_set_collision_mask(ball, 2);
	}
	SUBCASE("Exception of the soft body") {
		world.server->soft_body_add_collision_exception(sheet, ball);
	}
	SUBCASE("Exception of the body") {
		world.server->body_add_collision_exception(ball, sheet);
	}
	SUBCASE("Removed exception") {
		world.server->soft_body_add_collision_exception(sheet, ball);
		world.step(2);
		world.server->soft_body_remove_collision_exception(sheet, ball);
		collides = true;
	}
	world.step(60);
	const AABB bounds = world.server->soft_body_get_bounds(sheet);
	CHECK((bounds.get_end().y > 0.75) == collides);
}

TEST_CASE("[SuperdexPhysics] Pressure inflates soft bodies") {
	World world;
	world.server->area_set_param(world.space, PS3DE::AREA_PARAM_GRAVITY, 0.0);
	// A cube.
	PackedVector3Array vertices;
	for (int i = 0; i < 8; i++) {
		vertices.push_back(Vector3(i & 1, (i >> 1) & 1, i >> 2));
	}
	PackedInt32Array indices = { 0, 1, 2, 1, 3, 2, 4, 6, 5, 5, 6, 7, 0, 2, 4, 2, 6, 4, 1, 5, 3, 3, 5, 7, 0, 4, 1, 1, 4, 5, 2, 3, 6, 3, 7, 6 };
	const RID cube = world.server->soft_body_create();
	world.rids.push_back(cube);
	world.server->get_soft_body(cube)->set_triangles(vertices, indices);
	world.server->soft_body_set_linear_stiffness(cube, 0.01);
	world.server->soft_body_set_space(cube, world.space);
	world.step(30);
	CHECK(world.server->soft_body_get_bounds(cube).size.is_equal_approx(Vector3(1, 1, 1)));
	world.server->soft_body_set_pressure_coefficient(cube, 50.0);
	world.step(60);
	const AABB bounds = world.server->soft_body_get_bounds(cube);
	CHECK(bounds.size.x > 1.02);
	CHECK(bounds.get_center().distance_to(Vector3(0.5, 0.5, 0.5)) < 0.05);
	world.server->soft_body_set_pressure_coefficient(cube, 0.0);
	world.step(120);
	CHECK(world.server->soft_body_get_bounds(cube).size.x < bounds.size.x);
}

TEST_CASE("[SuperdexPhysics] Rods hang between their pins and keep their shape when settings change") {
	World world;
	PackedVector3Array path;
	for (int i = 0; i <= 20; i++) {
		path.push_back(Vector3(i * 0.05, 0, 0));
	}
	SuperdexRodSettings settings;
	settings.name = "Rope";
	Ref<SuperdexActorGroup> group(memnew(SuperdexActorGroup(SuperdexDeformableBuilder::build_rod(path, Transform3D(Basis(), Vector3(0, 1, 0)), settings))));
	group->pin_point_in_place(0, 0);
	group->pin_point_in_place(0, 20);
	world.get_space()->add_object(group);
	world.step(1);
	REQUIRE(group->get_actor_count() == 1);
	CHECK(group->get_info(0).mass == doctest::Approx(0.1).epsilon(0.01));
	const auto get_point = [&](int p_index) {
		const SuperdexActorGroup::ActorState state = group->get_state(0);
		return state.transform.xform(state.points[p_index]);
	};

	world.step(20);
	CHECK(get_point(0).distance_to(Vector3(0, 1, 0)) < 0.001);
	CHECK(get_point(20).distance_to(Vector3(1, 1, 0)) < 0.001);
	const real_t middle = get_point(10).y;
	CHECK(middle < 0.995);

	settings.bend_stiffness = 0.002;
	group->rebuild_actors(SuperdexDeformableBuilder::build_rod(path, Transform3D(Basis(), Vector3(0, 1, 0)), settings), true);
	world.step(1);
	CHECK(Math::abs(get_point(10).y - middle) < 0.005);
	CHECK(get_point(20).distance_to(Vector3(1, 1, 0)) < 0.001);

	group->unpin_point(0, 20);
	real_t lowest = 1.0;
	for (int i = 0; i < 60; i++) {
		world.step(1);
		lowest = MIN(lowest, get_point(20).y);
	}
	CHECK(get_point(0).distance_to(Vector3(0, 1, 0)) < 0.001);
	// It swings through the bottom.
	CHECK(lowest == doctest::Approx(0.0).epsilon(0.1));
	world.get_space()->remove_object(group);
}

TEST_CASE("[SuperdexPhysics] Shells get stiffer") {
	// A strip that is held at one end, and stretched by its own weight.
	real_t lengths[2];
	for (int i = 0; i < 2; i++) {
		World world;
		PackedVector3Array vertices;
		PackedInt32Array indices;
		make_sheet(1.0, 8, vertices, indices);
		const SuperdexDeformableBuilder::Surface surface = SuperdexDeformableBuilder::weld(vertices, indices);
		CHECK(surface.vertices.size() == 81);
		CHECK(surface.get_area() == doctest::Approx(1.0));
		SuperdexShellSettings settings;
		settings.density = 1.0;
		settings.damping = 5.0;
		settings.poisson_ratio = 0.0;
		settings.stretch_stiffness = i == 0 ? 100.0 : 1000.0;
		// Vertical.
		const Transform3D transform(Basis(Vector3(0, 0, 1), Math::PI * 0.5), Vector3(0, 5, 0));
		Ref<SuperdexActorGroup> group(memnew(SuperdexActorGroup(SuperdexDeformableBuilder::build_shell(surface, PackedVector3Array(), transform, settings))));
		for (int j = 0; j < surface.vertices.size(); j++) {
			if (transform.xform(surface.vertices[j]).y > 5.499) {
				group->pin_point_in_place(0, j);
			}
		}
		world.get_space()->add_object(group);
		world.step(240);
		const SuperdexActorGroup::ActorState state = group->get_state(0);
		lengths[i] = 0.0;
		for (const Vector3 &point : state.points) {
			lengths[i] = MAX(lengths[i], (real_t)5.5 - state.transform.xform(point).y);
		}
		world.get_space()->remove_object(group);
	}
	// The weight below each part stretches it, on average half of the total.
	CHECK(lengths[1] - 1.0 == doctest::Approx(9.8 * 0.5 / 1000.0).epsilon(0.1));
	CHECK(lengths[0] - 1.0 == doctest::Approx(9.8 * 0.5 / 100.0).epsilon(0.1));
}

TEST_CASE("[SceneTree][SuperdexPhysics] Deformable nodes know their points before they are simulated") {
	SuperdexRod3D *rod = memnew(SuperdexRod3D);
	CHECK(rod->get_point_count() == 0);
	CHECK(rod->get_configuration_warnings().size() == 1);
	Ref<Curve3D> curve;
	curve.instantiate();
	curve->add_point(Vector3());
	curve->add_point(Vector3(0, 0, 1));
	rod->set_curve(curve);
	rod->set_segment_length(0.1);
	rod->set_position(Vector3(1, 0, 0));
	CHECK(rod->get_configuration_warnings().is_empty());
	CHECK(rod->get_point_count() == 11);
	CHECK(rod->get_point_position(10).is_equal_approx(Vector3(1, 0, 1)));
	CHECK(rod->find_closest_point(Vector3(1, 0, 0.32)) == 3);
	// Curves can change.
	curve->set_point_position(1, Vector3(0, 0, 2));
	CHECK(rod->get_point_count() == 21);
	// Small ones keep their shape. This one starts along the X axis, and is longer than the straight line.
	Ref<Curve3D> small;
	small.instantiate();
	small->add_point(Vector3(), Vector3(), Vector3(0.1, 0, 0));
	small->add_point(Vector3(0.1, 0, 0.1), Vector3(-0.1, 0, 0), Vector3());
	rod->set_curve(small);
	rod->set_segment_length(0.01);
	CHECK(rod->get_point_count() > 15);
	const Vector3 start = rod->get_point_position(1) - rod->get_point_position(0);
	CHECK(start.angle_to(Vector3(1, 0, 0)) < 0.15);
	rod->set_curve(curve);
	rod->set_segment_length(0.1);
	ERR_PRINT_OFF; // It isn't simulated by the default physics engine.
	SceneTree::get_singleton()->get_root()->add_child(rod);
	ERR_PRINT_ON;
	// What it looks like.
	CHECK(rod->get_child_count(true) == 1);
	memdelete(rod);

	SuperdexShell3D *shell = memnew(SuperdexShell3D);
	Ref<PlaneMesh> plane;
	plane.instantiate();
	plane->set_subdivide_width(1);
	shell->set_mesh(plane);
	CHECK(shell->get_point_count() == 6);
	CHECK(shell->get_configuration_warnings().is_empty());
	memdelete(shell);
}

TEST_CASE("[SuperdexPhysics] Pausing and simulating single ticks") {
	World world;
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)));
	world.step(5);
	const double time = world.get_space()->get_statistics().simulated_time;
	CHECK(time == doctest::Approx(5 * STEP));

	world.get_space()->set_paused(true);
	world.step(5);
	const real_t height = world.get_position(body).y;
	CHECK(world.get_space()->get_statistics().simulated_time == doctest::Approx(time));

	world.get_space()->request_tick();
	world.step(5);
	CHECK(world.get_space()->get_statistics().simulated_time == doctest::Approx(time + STEP));
	CHECK(world.get_position(body).y < height);

	// It doesn't try to catch up afterwards.
	world.get_space()->set_paused(false);
	world.step(1);
	CHECK(world.get_space()->get_statistics().simulated_time == doctest::Approx(time + 2 * STEP));
	CHECK(world.get_space()->get_ticks_skipped() == 0);
}

TEST_CASE("[SuperdexPhysics] Statistics") {
	World world;
	world.add_ground();
	world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(0, 0.5, 0));
	world.step(3);
	const SuperdexSpaceStatistics statistics = world.get_space()->get_statistics();
	CHECK(statistics.actors == 2);
	CHECK(statistics.constraints == 0);
	CHECK(statistics.solver_iterations > 0);
	CHECK(statistics.solver_time > 0.0);
	// It includes the solver, but is measured in whole microseconds.
	CHECK(statistics.tick_time > statistics.solver_time - 0.000001);
}

static int find_debug_feature(const String &p_name) {
	const LocalVector<SuperdexContext::DebugFeature> &features = SuperdexContext::get_debug_features();
	for (uint32_t i = 0; i < features.size(); i++) {
		if (features[i].name == p_name) {
			return i;
		}
	}
	return -1;
}

TEST_CASE("[SuperdexPhysics] Debug drawing") {
	World world;
	SuperdexSpace3D *space = world.get_space();
	const RID body = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(2, 2, 2)), Vector3(5, 0, 0));
	Ref<SuperdexDebugDrawing> drawing;
	drawing.instantiate();
	space->add_object(drawing);
	const auto apply = [&](const SuperdexDebugDrawing::Settings &p_settings) {
		space->run_command([drawing, p_settings](mochi::Scene *p_scene) {
			drawing->apply_settings(p_scene, p_settings);
			drawing->draw(p_scene);
		});
	};
	const auto get_bounds = [&]() {
		const SuperdexDebugDrawing::Lines lines = drawing->get_lines();
		CHECK(lines.points.size() == lines.colors.size());
		CHECK(lines.points.size() % 2 == 0);
		AABB bounds;
		for (int i = 0; i < lines.points.size(); i++) {
			if (i == 0) {
				bounds.position = lines.points[i];
			}
			bounds.expand_to(lines.points[i]);
		}
		return bounds;
	};
	world.step();
	CHECK(get_bounds() == AABB());
	const uint64_t steps = space->get_statistics().steps;
	world.step(3);
	CHECK(space->get_statistics().steps == steps + 3);

	SuperdexDebugDrawing::Settings settings;
	settings.enabled = true;
	settings.features.push_back(find_debug_feature("Actor AABB World (tight fit)"));
	REQUIRE(settings.features[0] >= 0);
	apply(settings);
	world.step();
	const AABB bounds = get_bounds();
	CHECK(bounds.position.is_equal_approx(Vector3(4, -1, -1)));
	CHECK(bounds.size.is_equal_approx(Vector3(2, 2, 2)));

	SUBCASE("Bodies can be left out") {
		// Meshes and colliders respect that, boxes around them don't.
		settings.features[0] = find_debug_feature("Actor Mesh");
		REQUIRE(settings.features[0] >= 0);
		apply(settings);
		world.step(2);
		CHECK(get_bounds().size.is_equal_approx(Vector3(2, 2, 2)));
		space->set_bodies_drawn(false);
		world.step();
		CHECK(get_bounds() == AABB());
		// Also if they are added later.
		world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(2, 2, 2)), Vector3(9, 0, 0));
		world.step(2);
		CHECK(get_bounds() == AABB());
		space->set_bodies_drawn(true);
		world.step();
		CHECK(get_bounds().size.is_equal_approx(Vector3(6, 2, 2)));
	}

	SUBCASE("Contact forces have their own scale") {
		// A ball of 1 kg that lies on the box.
		const RID ball = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_sphere(0.5), Vector3(5, 1.5, 0));
		settings.features[0] = find_debug_feature("Actor Active Contact Forces");
		REQUIRE(settings.features[0] >= 0);
		settings.line_scale = 100.0;
		const auto get_total = [&]() {
			const SuperdexDebugDrawing::Lines lines = drawing->get_lines();
			CHECK(lines.points.size() == lines.colors.size());
			Vector3 total;
			for (int i = 0; i + 1 < lines.points.size(); i += 2) {
				// Only the ones that push the ball up. The others are what it does to the box.
				const Vector3 line = lines.points[i + 1] - lines.points[i];
				total += line.y > 0.0 ? line : Vector3();
			}
			return total;
		};
		world.step(120);
		settings.force_scale = 0.1;
		apply(settings);
		world.step(2);
		const Vector3 total = get_total();
		CHECK(total.y == doctest::Approx(0.98).epsilon(0.05));
		settings.force_scale = 0.2;
		apply(settings);
		world.step(2);
		CHECK(get_total().y == doctest::Approx(2.0 * total.y).epsilon(0.05));

		// Actors can disappear, and it can be turned off.
		world.rids.erase(ball);
		world.server->free_rid(ball);
		world.step(2);
		CHECK(get_total() == Vector3());
		settings.enabled = false;
		apply(settings);
		world.step(2);
		CHECK(get_total() == Vector3());
	}

	SUBCASE("Changes show up while the simulation is paused") {
		space->set_paused(true);
		settings.enabled = false;
		apply(settings);
		uint64_t waited = 0;
		while (get_bounds() != AABB() && waited < 1000) {
			OS::get_singleton()->delay_usec(1000);
			waited++;
		}
		settings.enabled = true;
		apply(settings);
		waited = 0;
		AABB current;
		while (current == AABB() && waited < 1000) {
			OS::get_singleton()->delay_usec(1000);
			current = get_bounds();
			waited++;
		}
		CHECK(current.is_equal_approx(bounds));
	}

	space->remove_object(drawing);
	world.step();
	CHECK(world.get_position(body).x == doctest::Approx(5.0));
}

static const SuperdexActorGroup::Contact *find_contact(const SuperdexActorGroup::ActorState &p_state, ObjectID p_collider) {
	for (const SuperdexActorGroup::Contact &contact : p_state.contacts) {
		if (contact.collider.id == p_collider) {
			return &contact;
		}
	}
	return nullptr;
}

TEST_CASE("[SuperdexPhysics] Actors report their contacts") {
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);
	// The articulation, its base and door, and a box of 25 kg.
	const LocalVector<ObjectID> ids = { ObjectID(uint64_t(1)), ObjectID(uint64_t(2)), ObjectID(uint64_t(3)), ObjectID(uint64_t(4)) };
	const ObjectID floor_id(uint64_t(5));
	const ObjectID weight_id(uint64_t(6));
	const ObjectID support_id(uint64_t(8));

	World world;
	const Transform3D transform(Basis(Vector3(1, 0, 0), -Math::PI / 2.0), Vector3(0, 3, 0));
	Ref<SuperdexActorGroup> group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(prefab, transform, 1.0))));
	group->set_colliders(ids);
	world.get_space()->add_object(group);
	const RID floor = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(1, 0.2, 0.4)), Vector3(1.2, 3.6, -0.1));
	world.server->body_attach_object_instance_id(floor, floor_id);
	const RID weight = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(0.1, 0.1, 0.1)), Vector3(1.3, 3.31, 0));
	world.server->body_set_param(weight, PS3DE::BODY_PARAM_MASS, 2.0);
	world.server->body_attach_object_instance_id(weight, weight_id);
	// Holds the end of the door, with the weight on top.
	const RID support = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(0.1, 0.2, 0.4)), Vector3(1.55, 2.64, 0));
	world.server->body_attach_object_instance_id(support, support_id);

	// Only if they should.
	world.step(120);
	for (int i = 0; i < 4; i++) {
		CHECK(group->get_state(i).contacts.is_empty());
	}
	group->set_contact_monitor(3, true);
	world.step(2);
	CHECK(group->get_state(1).contacts.is_empty());
	REQUIRE(group->get_state(3).contacts.size() == 1);
	const SuperdexActorGroup::Contact on_floor = group->get_state(3).contacts[0];
	CHECK(on_floor.collider.id == floor_id);
	CHECK(on_floor.collider.rid == floor);
	CHECK(on_floor.force.distance_to(Vector3(0, 25 * 9.8, 0)) < 1.0);
	REQUIRE(on_floor.points.size() > 0);
	Vector3 sum;
	for (const SuperdexActorGroup::ContactPoint &point : on_floor.points) {
		sum += point.force;
		CHECK(point.position.y == doctest::Approx(3.7).epsilon(0.002));
		CHECK(point.normal.is_equal_approx(Vector3(0, 1, 0)));
		CHECK(point.velocity.length() < 0.01);
	}
	CHECK(sum.distance_to(on_floor.force) < 1.0);

	// What the links touch belongs to the articulation too, but only the requested ones tell.
	group->set_contact_monitor(3, false);
	group->set_contact_monitor(0, true);
	world.step(2);
	CHECK(group->get_state(3).contacts.is_empty());
	CHECK(group->get_state(1).contacts.is_empty());
	const SuperdexActorGroup::ActorState hinge = group->get_state(0);
	REQUIRE(hinge.contacts.size() == 2);
	CHECK(find_contact(hinge, support_id) != nullptr);
	const SuperdexActorGroup::Contact *on_links = find_contact(hinge, weight_id);
	REQUIRE(on_links != nullptr);
	CHECK(on_links->force.distance_to(Vector3(0, -2 * 9.8, 0)) < 0.2);
	CHECK(on_links->points[0].normal.distance_to(Vector3(0, -1, 0)) < 0.05);
	group->set_contact_monitor(2, true);
	world.step(2);
	CHECK(find_contact(group->get_state(2), weight_id) != nullptr);

	// Also if nothing has moved for a while.
	group->set_contact_monitor(3, true);
	world.step(600);
	CHECK(find_contact(group->get_state(2), weight_id) != nullptr);
	CHECK(find_contact(group->get_state(3), floor_id) != nullptr);

	// It still works for new actors, which start above what they touch.
	group->rebuild_actors(make_prefab_builder(prefab, transform, 1.0));
	world.step();
	CHECK(group->get_state(3).contacts.is_empty());
	world.step(60);
	CHECK(find_contact(group->get_state(3), floor_id) != nullptr);
	CHECK(find_contact(group->get_state(2), weight_id) != nullptr);

	// Another one falls on top of the box, and both know about it.
	const Ref<FileAccess> file = FileAccess::open(folder.path_join("crate.mochi_prefab"), FileAccess::WRITE);
	file->store_string(R"({ "actors": { "rigid": [{ "name": "crate", "density": 500, "shape": "./box.mochi.h5", "colliderType": "Sdf" }] } })");
	file->close();
	Ref<SuperdexPrefab> crate;
	crate.instantiate();
	REQUIRE(crate->load_file(folder.path_join("crate.mochi_prefab")) == OK);
	Ref<SuperdexActorGroup> other = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(crate, Transform3D(transform.basis, Vector3(1.2, 4.5, -0.1)), 1.0))));
	const ObjectID other_id(uint64_t(9));
	other->set_colliders({ other_id });
	other->set_contact_monitor(0, true);
	world.get_space()->add_object(other);
	world.step(40);
	const SuperdexActorGroup::ActorState below = group->get_state(3);
	const SuperdexActorGroup::ActorState above = other->get_state(0);
	REQUIRE(find_contact(below, other_id) != nullptr);
	REQUIRE(find_contact(above, ids[3]) != nullptr);
	CHECK(find_contact(above, ids[3])->force.distance_to(Vector3(0, 25 * 9.8, 0)) < 2.0);
	CHECK(find_contact(below, other_id)->force.distance_to(-find_contact(above, ids[3])->force) < 0.1);
	CHECK(find_contact(below, floor_id)->force.distance_to(Vector3(0, 50 * 9.8, 0)) < 4.0);

	// Planes can't report contacts, but others report them.
	const RID ground = world.add_ground();
	const ObjectID ground_id(uint64_t(7));
	world.server->body_attach_object_instance_id(ground, ground_id);
	world.rids.erase(floor);
	world.server->free_rid(floor);
	world.step(2);
	CHECK(find_contact(group->get_state(3), floor_id) == nullptr);
	bool touched_ground = false;
	for (int i = 0; i < 90; i++) {
		world.step();
		touched_ground = touched_ground || find_contact(group->get_state(3), ground_id) != nullptr;
	}
	CHECK(touched_ground);

	world.get_space()->remove_object(group);
	world.get_space()->remove_object(other);
	world.step();
}

TEST_CASE("[SuperdexPhysics] Contact forces are the average of all substeps") {
	World world;
	const int previous_substeps = SuperdexProjectSettings::substeps;
	SuperdexProjectSettings::substeps = 4;
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);
	Ref<SuperdexActorGroup> group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(prefab, Transform3D(), 1.0))));
	group->set_contact_monitor(3, true);
	world.get_space()->add_object(group);
	const RID floor = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(2, 0.2, 2)), Vector3(1.2, -2, 1));
	CHECK(floor.is_valid());
	// The forces of the whole fall add up to what stops it.
	Vector3 impulse;
	for (int i = 0; i < 180; i++) {
		world.step();
		for (const SuperdexActorGroup::Contact &contact : group->get_state(3).contacts) {
			impulse += contact.force * STEP;
		}
	}
	CHECK(impulse.y == doctest::Approx(25 * 9.8 * 180 * STEP).epsilon(0.02));
	SuperdexProjectSettings::substeps = previous_substeps;
	world.get_space()->remove_object(group);
	world.step();
}

TEST_CASE("[SuperdexPhysics] Planes don't report contacts themselves") {
	World world;
	world.add_ground();
	const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_box(Vector3(1, 1, 1)), Vector3(0, 0.5, 0));
	world.server->space_set_debug_contacts(world.space, 100);
	ErrorDetector errors;
	world.step(10);
	CHECK_FALSE(errors.has_error);
	CHECK(world.server->space_get_contact_count(world.space) > 0);
	world.server->space_set_debug_contacts(world.space, 0);
	world.step(2);
	CHECK_FALSE(errors.has_error);
	CHECK(world.get_position(body).y == doctest::Approx(0.5).epsilon(0.02));
}

// A rope of 0.1 kg along the X axis with 21 points, and something that holds it.
struct Rope {
	World &world;
	SuperdexRodSettings rod_settings;
	Transform3D transform;
	Ref<SuperdexActorGroup> group;
	Ref<SuperdexAttachment> attachment;
	SuperdexAttachment::Settings settings;

	SuperdexActorGroup::Builder make_builder() const {
		PackedVector3Array path;
		for (int i = 0; i <= 20; i++) {
			path.push_back(Vector3(i * 0.05, 0, 0));
		}
		return SuperdexDeformableBuilder::build_rod(path, transform, rod_settings);
	}

	Rope(World &p_world, const Vector3 &p_position, const Basis &p_basis = Basis()) :
			world(p_world), transform(p_basis, p_position) {
		rod_settings.name = "Rope";
		group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_builder())));
		world.get_space()->add_object(group);
		attachment.instantiate();
		settings.deformable = group;
		settings.deformable_index = 0;
		settings.transform.origin = p_position;
	}
	~Rope() {
		if (attachment.is_valid() && settings.selection > 0) {
			world.get_space()->remove_object(attachment);
		}
		world.get_space()->remove_object(group);
	}

	void attach() {
		if (settings.selection++ == 0) {
			world.get_space()->add_object(attachment);
		}
		attachment->set_settings(settings);
	}
	void detach() {
		settings.deformable.unref();
		attach();
		settings.deformable = group;
	}
	Vector3 get_point(int p_index) const {
		const SuperdexActorGroup::ActorState state = group->get_state(0);
		return state.transform.xform(state.points[p_index]);
	}
};

TEST_CASE("[SuperdexPhysics] Attachments hold deformable actors") {
	World world;
	// Superdex reports forces in the coordinates of the actor, so it has to be rotated.
	Rope rope(world, Vector3(0, 3, 0), Basis(Vector3(0, 0, 1), -Math::PI / 2.0));

	SUBCASE("To a place that moves") {
		rope.attach();
		world.step(1);
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 0 }));
		CHECK(rope.attachment->get_state().selection == rope.settings.selection);
		world.step(60);
		CHECK(rope.get_point(0).distance_to(Vector3(0, 3, 0)) < 0.001);
		CHECK(rope.attachment->get_state().force.y == doctest::Approx(0.98).epsilon(0.05));
		for (int i = 0; i < 60; i++) {
			rope.settings.transform.origin.x += 0.005;
			rope.attachment->set_settings(rope.settings);
			world.step(1);
			CHECK(rope.get_point(0).distance_to(rope.settings.transform.origin) < 0.002);
		}
		// It doesn't choose another point just because it moved.
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 0 }));

		rope.detach();
		world.step(10);
		CHECK(rope.attachment->get_state().points.is_empty());
		CHECK(rope.attachment->get_state().force == Vector3());
		CHECK(rope.get_point(0).y < 2.95);
		rope.settings.transform.origin = rope.get_point(20);
		rope.attach();
		world.step(1);
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 20 }));
	}

	SUBCASE("To bodies, which feel its weight") {
		const RID body = world.add_body(PS3DE::BODY_MODE_RIGID, world.add_sphere(0.05), Vector3(0, 2, 0));
		world.server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 0.4);
		Ref<SuperdexAttachment> weight;
		weight.instantiate();
		SuperdexAttachment::Settings weight_settings = rope.settings;
		weight_settings.transform.origin = Vector3(0, 2, 0);
		weight_settings.body = body;
		weight_settings.selection = 1;
		weight->set_settings(weight_settings);
		world.get_space()->add_object(weight);
		rope.attach();
		world.step(120);
		CHECK(weight->get_state().points == PackedInt32Array({ 20 }));
		CHECK(world.get_position(body).distance_to(rope.get_point(20)) < 0.001);
		CHECK(rope.attachment->get_state().force.y == doctest::Approx(4.9).epsilon(0.03));
		CHECK(weight->get_state().force.y == doctest::Approx(-3.92).epsilon(0.03));

		// The body can change or stop moving by itself, which replaces its actor.
		world.server->body_set_shape(body, 0, world.add_box(Vector3(0.1, 0.1, 0.1)));
		world.step(30);
		CHECK(world.get_position(body).distance_to(rope.get_point(20)) < 0.001);
		world.server->body_set_mode(body, PS3DE::BODY_MODE_KINEMATIC);
		world.server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0.1, 2.1, 0)));
		world.step(3);
		CHECK(rope.get_point(20).distance_to(Vector3(0.1, 2.1, 0)) < 0.002);
		CHECK(weight->get_state().points == PackedInt32Array({ 20 }));

		// So can the rope.
		rope.rod_settings.bend_stiffness *= 2.0;
		rope.group->rebuild_actors(rope.make_builder(), true);
		world.step(3);
		CHECK(rope.get_point(20).distance_to(Vector3(0.1, 2.1, 0)) < 0.002);
		CHECK(rope.get_point(0).distance_to(Vector3(0, 3, 0)) < 0.002);

		world.rids.erase(body);
		world.server->free_rid(body);
		world.step(30);
		CHECK(weight->get_state().points.is_empty());
		CHECK(rope.get_point(20).distance_to(Vector3(0.1, 2.1, 0)) > 0.02);
		world.get_space()->remove_object(weight);
	}

	SUBCASE("To another deformable actor") {
		Rope other(world, Vector3(0, 2, 0), Basis(Vector3(0, 0, 1), -Math::PI / 2.0));
		rope.attach();
		other.settings.group = rope.group;
		other.settings.group_index = 0;
		other.attach();
		world.step(60);
		CHECK(other.attachment->get_state().points == PackedInt32Array({ 0 }));
		CHECK(other.get_point(0).distance_to(rope.get_point(20)) < 0.001);
		CHECK(rope.attachment->get_state().force.y == doctest::Approx(1.96).epsilon(0.05));
	}

	SUBCASE("Only up to a force") {
		rope.settings.max_force = 0.5;
		rope.attach();
		world.step(60);
		CHECK(rope.get_point(0).y < 2.0);
		CHECK(rope.attachment->get_state().force.length() == doctest::Approx(0.5).epsilon(0.02));
		// It can be changed without choosing other points.
		rope.settings.max_force = 0.0;
		rope.settings.damping = 1.0;
		rope.attachment->set_settings(rope.settings);
		world.step(60);
		CHECK(rope.get_point(0).distance_to(Vector3(0, 3, 0)) < 0.01);
	}

	SUBCASE("With several points") {
		rope.settings.radius = 0.12;
		rope.attach();
		world.step(1);
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 0, 1, 2 }));
		rope.settings.points = { 3, 20, 3, 21 };
		ERR_PRINT_OFF; // The last one doesn't exist.
		rope.attach();
		world.step(1);
		ERR_PRINT_ON;
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 3, 20 }));
		rope.settings.points.clear();
		rope.settings.transform.origin = Vector3(5, 5, 5);
		rope.attach();
		world.step(1);
		CHECK(rope.attachment->get_state().points.is_empty());
	}
}

TEST_CASE("[SuperdexPhysics] Attachments can hold the direction of rods") {
	for (const bool keep_direction : { false, true }) {
		World world;
		Rope rope(world, Vector3(0, 3, 0));
		rope.rod_settings.bend_stiffness = 10.0;
		rope.group->rebuild_actors(rope.make_builder());
		rope.settings.keep_direction = keep_direction;
		rope.attach();
		world.step(30);
		CHECK(rope.get_point(0).distance_to(Vector3(0, 3, 0)) < 0.001);
		if (keep_direction) {
			CHECK(rope.get_point(20).distance_to(Vector3(1, 3, 0)) < 0.05);
		} else {
			CHECK(rope.get_point(20).y < 2.5);
		}
	}
}

TEST_CASE("[SuperdexPhysics] Attached objects collide again when they are released") {
	World world;
	const RID body = world.add_body(PS3DE::BODY_MODE_STATIC, world.add_box(Vector3(4, 1, 4)), Vector3(0, -0.5, 0));
	Rope rope(world, Vector3(-0.5, 0.1, 0));
	rope.settings.body = body;

	SUBCASE("They touch each other if they should") {
		rope.settings.exclude_collision = false;
		rope.attach();
		world.step(60);
		CHECK(rope.get_point(20).y > 0.0);
		rope.settings.exclude_collision = true;
		rope.attachment->set_settings(rope.settings);
		world.step(30);
		CHECK(rope.get_point(20).y < -0.1);
	}

	SUBCASE("They don't touch each other by default") {
		rope.attach();
		world.step(60);
		// It swings through the floor.
		CHECK(rope.get_point(20).y < -0.1);
	}

	SuperdexSpaceObject::ContactFilter filter;
	filter.layer = 1;
	filter.mask = 1;
	SUBCASE("They touch each other afterwards") {
		rope.attach();
		world.step(2);
		rope.detach();
		world.step(60);
		CHECK(rope.get_point(20).y > 0.0);
		CHECK(rope.get_point(0).y > 0.0);
	}

	SUBCASE("Unless it's an exception") {
		rope.group->enable_contact_filter();
		SUBCASE("From before") {
			filter.exceptions.insert(body);
			rope.group->set_contact_filter(filter);
		}
		SUBCASE("From when it was attached") {}
		rope.attach();
		world.step(2);
		filter.exceptions.insert(body);
		rope.group->set_contact_filter(filter);
		world.step(2);
		rope.detach();
		world.step(60);
		CHECK(rope.get_point(20).y < -0.5);
	}

	SUBCASE("Exceptions and layers can end while it's attached") {
		rope.group->enable_contact_filter();
		filter.exceptions.insert(body);
		filter.mask = 0;
		filter.layer = 0;
		rope.group->set_contact_filter(filter);
		rope.attach();
		world.step(1);
		filter.exceptions.clear();
		filter.layer = 1;
		filter.mask = 1;
		rope.group->set_contact_filter(filter);
		world.step(1);
		rope.detach();
		world.step(60);
		CHECK(rope.get_point(20).y > 0.0);
	}

	SUBCASE("Only when nothing else holds it") {
		Ref<SuperdexAttachment> second;
		second.instantiate();
		SuperdexAttachment::Settings settings = rope.settings;
		settings.points = { 10 };
		settings.selection = 1;
		second->set_settings(settings);
		world.get_space()->add_object(second);
		rope.attach();
		world.step(2);
		rope.detach();
		world.step(60);
		CHECK(rope.get_point(20).y < -0.1);
		world.get_space()->remove_object(second);
		world.step(1);
	}
}

TEST_CASE("[SuperdexPhysics] Attachments hold the links of articulations") {
	const String folder = write_test_prefab();
	Ref<SuperdexPrefab> prefab;
	prefab.instantiate();
	REQUIRE(prefab->load_file(folder.path_join("main.mochi_prefab")) == OK);
	World world;
	Ref<SuperdexActorGroup> group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup(make_prefab_builder(prefab, Transform3D(Basis(), Vector3(0, 2, 0)), 1.0))));
	world.get_space()->add_object(group);
	world.step(2);
	REQUIRE(group->is_ready());

	for (const int link : { 1, 2 }) {
		const Transform3D transform = group->get_state(link).transform;
		Rope rope(world, transform.origin + Vector3(0, -0.2, 0));
		rope.settings.group = group;
		rope.settings.group_index = link;
		rope.attach();
		world.step(30);
		CHECK(rope.attachment->get_state().points == PackedInt32Array({ 0 }));
		const Vector3 expected = group->get_state(link).transform.xform(transform.xform_inv(transform.origin + Vector3(0, -0.2, 0)));
		CHECK(rope.get_point(0).distance_to(expected) < 0.002);
		// The articulation itself has no place.
		rope.settings.group_index = 0;
		rope.attach();
		world.step(2);
		CHECK(rope.attachment->get_state().points.is_empty());
	}

	// Everything can start again.
	Rope rope(world, group->get_state(2).transform.origin);
	rope.settings.group = group;
	rope.settings.group_index = 2;
	rope.attach();
	world.step(2);
	group->rebuild_actors(make_prefab_builder(prefab, Transform3D(Basis(), Vector3(0, 2, 0)), 1.0));
	world.step(5);
	CHECK(rope.get_point(0).distance_to(group->get_state(2).transform.origin) < 0.01);
	world.get_space()->remove_object(group);
	world.step(2);
	CHECK(rope.attachment->get_state().points.is_empty());
}

TEST_CASE("[SceneTree][SuperdexPhysics] Attachment node settings") {
	SuperdexAttachment3D *attachment = memnew(SuperdexAttachment3D);
	SuperdexRod3D *rod = memnew(SuperdexRod3D);
	SuperdexArticulation3D *articulation = memnew(SuperdexArticulation3D);
	Node3D *other = memnew(Node3D);
	rod->set_name("Rod");
	articulation->set_name("Articulation");
	other->set_name("Other");
	ERR_PRINT_OFF; // It isn't simulated by the default physics engine.
	SceneTree::get_singleton()->get_root()->add_child(attachment);
	attachment->add_child(rod);
	attachment->add_child(articulation);
	attachment->add_child(other);
	ERR_PRINT_ON;

	CHECK(attachment->get_configuration_warnings().size() == 1);
	attachment->set_deformable(NodePath("Rod"));
	CHECK(attachment->get_configuration_warnings().is_empty());
	for (const char *target : { "Rod", "Articulation", "Other", "Missing" }) {
		attachment->set_target(NodePath(target));
		CHECK_MESSAGE(attachment->get_configuration_warnings().size() == 1, target);
	}
	CHECK_FALSE(attachment->is_attached());
	CHECK(attachment->get_force() == Vector3());
	ERR_PRINT_OFF;
	attachment->set_stiffness(0.0);
	attachment->set_max_force(-1.0);
	attachment->set_radius(Math::NaN);
	ERR_PRINT_ON;
	CHECK(attachment->get_stiffness() == 1e4);
	CHECK(attachment->get_max_force() == 0.0);
	CHECK(attachment->get_radius() == 0.0);
	memdelete(attachment);
}

// Without a simulation, since a whole server would replace the one of the scene tree.
struct ContactScene {
	SuperdexActor3D *actor = memnew(SuperdexActor3D);
	Node3D *first = memnew(Node3D);
	Node3D *second = memnew(Node3D);

	ContactScene() {
		first->set_name("first");
		second->set_name("second");
		for (Node *node : { (Node *)actor, (Node *)first, (Node *)second }) {
			SceneTree::get_singleton()->get_root()->add_child(node);
		}
	}
	~ContactScene() {
		memdelete(actor);
		memdelete(second);
	}

	void touch(const LocalVector<Node3D *> &p_nodes) {
		SuperdexActorGroup::ActorState state;
		for (const Node3D *node : p_nodes) {
			SuperdexActorGroup::Contact contact;
			contact.collider.id = node->get_instance_id();
			contact.force = Vector3(0, 1, 0);
			contact.points.push_back(SuperdexActorGroup::ContactPoint());
			state.contacts.push_back(contact);
		}
		actor->update_state(state);
		actor->update_contacts();
	}
};

TEST_CASE("[SceneTree][SuperdexPhysics] Actor nodes tell what they touch") {
	ContactScene scene;
	SIGNAL_WATCH(scene.actor, SceneStringName(body_entered));
	SIGNAL_WATCH(scene.actor, SceneStringName(body_exited));
	ERR_PRINT_OFF;
	CHECK(scene.actor->get_colliding_bodies().is_empty()); // It isn't enabled.
	ERR_PRINT_ON;
	scene.actor->set_contact_monitor(true);
	const Array first_only = { { scene.first } };
	const Array second_only = { { scene.second } };

	scene.touch({ scene.first });
	SIGNAL_CHECK(SceneStringName(body_entered), first_only);
	SIGNAL_CHECK_FALSE(SceneStringName(body_exited));
	scene.touch({ scene.first, scene.second });
	SIGNAL_CHECK(SceneStringName(body_entered), second_only);
	CHECK(scene.actor->get_colliding_bodies().size() == 2);
	CHECK(scene.actor->get_contact_force() == Vector3(0, 2, 0));
	CHECK(scene.actor->get_contact_force(scene.first) == Vector3(0, 1, 0));
	CHECK(scene.actor->get_contact_points().size() == 2);
	const TypedArray<Dictionary> points = scene.actor->get_contact_points(scene.second);
	REQUIRE(points.size() == 1);
	CHECK(Dictionary(points[0])["collider"] == Variant(scene.second));
	scene.touch({ scene.first, scene.second });
	SIGNAL_CHECK_FALSE(SceneStringName(body_entered));

	SUBCASE("Contacts end") {
		scene.touch({ scene.second });
		SIGNAL_CHECK(SceneStringName(body_exited), first_only);
		scene.actor->set_contact_monitor(false);
		SIGNAL_CHECK(SceneStringName(body_exited), second_only);
		memdelete(scene.first);
	}

	SUBCASE("Bodies leave the scene tree") {
		scene.first->get_parent()->remove_child(scene.first);
		SIGNAL_CHECK(SceneStringName(body_exited), first_only);
		CHECK(scene.actor->get_colliding_bodies().size() == 1);
		// From a step that started before.
		scene.touch({ scene.first, scene.second });
		SIGNAL_CHECK_FALSE(SceneStringName(body_entered));
		memdelete(scene.first);
		scene.touch({ scene.second });
		SIGNAL_CHECK_FALSE(SceneStringName(body_exited));
	}

	SUBCASE("The actor stops being simulated") {
		scene.actor->unbind_actor();
		const Array both = { { scene.first }, { scene.second } };
		SIGNAL_CHECK(SceneStringName(body_exited), both);
		CHECK(scene.actor->get_colliding_bodies().is_empty());
		memdelete(scene.first);
	}

	SUBCASE("The node above listens as well") {
		SuperdexPrefab3D *group = memnew(SuperdexPrefab3D);
		SIGNAL_WATCH(group, "actor_body_entered");
		SIGNAL_WATCH(group, "actor_body_exited");
		scene.actor->set_contact_listener(group->get_instance_id());
		const Array both = { { scene.actor, scene.first }, { scene.actor, scene.second } };
		SIGNAL_CHECK("actor_body_entered", both);
		SIGNAL_CHECK_FALSE(SceneStringName(body_entered));
		const Array expected = { { scene.actor, scene.first } };
		scene.touch({ scene.second });
		SIGNAL_CHECK("actor_body_exited", expected);
		SIGNAL_CHECK_FALSE("actor_body_entered");
		SIGNAL_CHECK(SceneStringName(body_exited), first_only);
		scene.actor->set_contact_monitor(false);
		SIGNAL_CHECK(SceneStringName(body_exited), second_only);
		SIGNAL_CHECK_FALSE("actor_body_exited");
		scene.touch({ scene.first, scene.second });
		SIGNAL_CHECK("actor_body_entered", expected);
		SIGNAL_CHECK_FALSE(SceneStringName(body_entered));
		CHECK(scene.actor->get_colliding_bodies().size() == 2);
		SIGNAL_UNWATCH(group, "actor_body_entered");
		SIGNAL_UNWATCH(group, "actor_body_exited");
		memdelete(group);
		memdelete(scene.first);
	}
	SIGNAL_UNWATCH(scene.actor, SceneStringName(body_entered));
	SIGNAL_UNWATCH(scene.actor, SceneStringName(body_exited));
}

TEST_CASE("[SceneTree][SuperdexPhysics] Debugger node") {
	// Superdex tells what it can draw once it runs. A whole server would replace the one of the scene tree.
	SuperdexContext::create();
	SuperdexContext::destroy();
	const PackedStringArray features = SuperdexDebugger3D::get_feature_list();
	SuperdexDebugger3D *debugger = memnew(SuperdexDebugger3D);
	int enabled = 0;
	for (const String &feature : features) {
		CHECK_MESSAGE(feature.is_valid_ascii_identifier(), feature);
		CHECK_FALSE(SuperdexDebugger3D::get_feature_description(feature).is_empty());
		bool can_revert = false;
		CHECK(debugger->property_can_revert("features/" + feature));
		CHECK(debugger->property_get_revert("features/" + feature) == debugger->get("features/" + feature, &can_revert));
		enabled += debugger->is_feature_enabled(feature) ? 1 : 0;
	}
	// If this fails, Superdex has renamed one of the features that are enabled by default.
	CHECK(enabled == 3);

	debugger->set("features/actor_root_transform", true);
	CHECK(debugger->is_feature_enabled("actor_root_transform"));
	debugger->set_feature_enabled("actor_root_transform", false);
	CHECK_FALSE(bool(debugger->get("features/actor_root_transform")));
	ERR_PRINT_OFF;
	debugger->set_feature_enabled("something_else", true);
	CHECK_FALSE(debugger->is_feature_enabled("something_else"));

	// Without Superdex, it doesn't do anything.
	SceneTree::get_singleton()->get_root()->add_child(debugger);
	debugger->step();
	debugger->start_recording("user://recording.h5");
	ERR_PRINT_ON;
	CHECK_FALSE(debugger->is_recording());
	CHECK(debugger->get_statistics().is_empty());
	memdelete(debugger);
}

} // namespace TestSuperdexPhysics
