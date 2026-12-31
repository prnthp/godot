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

#include "../superdex_context.h"
#include "../superdex_physics_server_3d.h"

#include "servers/physics_3d/physics_server_3d_manager.h"
#include "tests/test_macros.h"

namespace TestSuperdexPhysics {

TEST_CASE("[SuperdexPhysics] Server can be selected") {
	CHECK(PhysicsServer3DManager::get_singleton()->find_server_id(SuperdexPhysicsServer3D::SERVER_NAME) != -1);
}

TEST_CASE("[SuperdexPhysics] Only active spaces are stepped") {
	SuperdexPhysicsServer3D *server = memnew(SuperdexPhysicsServer3D);
	ERR_PRINT_OFF;
	server->init();
	ERR_PRINT_ON;
	REQUIRE(SuperdexContext::get() != nullptr);

	const RID active = server->space_create();
	const RID inactive = server->space_create();
	server->space_set_active(active, true);
	CHECK(server->space_is_active(active));
	CHECK_FALSE(server->space_is_active(inactive));

	server->step(1.0 / 60.0);
	CHECK(server->get_space(active)->get_last_step() == doctest::Approx(1.0 / 60.0));
	CHECK(server->get_space(inactive)->get_last_step() == 0.0);

	server->set_active(false);
	server->step(1.0 / 30.0);
	CHECK(server->get_space(active)->get_last_step() == doctest::Approx(1.0 / 60.0));

	server->free_rid(active);
	server->free_rid(inactive);
	server->finish();
	CHECK(SuperdexContext::get() == nullptr);
	memdelete(server);
}

void check_sdf_model_round_trip_and_contact(SuperdexSpace3D *p_space);

TEST_CASE("[SuperdexPhysics] Baked SDF survives a .mochi.h5 round trip and collides") {
	SuperdexPhysicsServer3D *server = memnew(SuperdexPhysicsServer3D);
	ERR_PRINT_OFF;
	server->init();
	ERR_PRINT_ON;

	const RID space = server->space_create();
	server->space_set_active(space, true);
	check_sdf_model_round_trip_and_contact(server->get_space(space));

	server->free_rid(space);
	server->finish();
	memdelete(server);
}

} // namespace TestSuperdexPhysics
