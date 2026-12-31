/**************************************************************************/
/*  superdex_test_world.h                                                 */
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

#include "../superdex_physics_server_3d.h"
#include "../superdex_project_settings.h"

#include "servers/physics_3d/physics_server_3d_wrap_mt.h"
#include "tests/test_macros.h"

namespace TestSuperdexPhysics {

constexpr real_t STEP = 1.0 / 60.0;

// A server with one active space.
struct World {
	SuperdexPhysicsServer3D *server = nullptr;
	// What shape resources use, like in a game.
	PhysicsServer3D *wrapper = nullptr;
	RID space;
	LocalVector<RID> rids;
	bool was_async = SuperdexProjectSettings::async_stepping;

	explicit World(bool p_async = false) {
		SuperdexProjectSettings::async_stepping = p_async;
		server = memnew(SuperdexPhysicsServer3D);
		wrapper = memnew(PhysicsServer3DWrapMT(server, false));
		ERR_PRINT_OFF;
		wrapper->init();
		ERR_PRINT_ON;
		space = server->space_create();
		server->space_set_active(space, true);
	}

	~World() {
		for (const RID &rid : rids) {
			server->free_rid(rid);
		}
		server->free_rid(space);
		wrapper->finish();
		memdelete(wrapper);
		SuperdexProjectSettings::async_stepping = was_async;
	}

	SuperdexSpace3D *get_space() const { return server->get_space(space); }

	RID add_shape(RID p_shape, const Variant &p_data) {
		server->shape_set_data(p_shape, p_data);
		rids.push_back(p_shape);
		return p_shape;
	}
	RID add_box(const Vector3 &p_size) { return add_shape(server->box_shape_create(), p_size * 0.5); }
	RID add_sphere(real_t p_radius) { return add_shape(server->sphere_shape_create(), p_radius); }

	RID add_body(PS3DE::BodyMode p_mode, RID p_shape, const Vector3 &p_position = Vector3()) {
		const RID body = server->body_create();
		server->body_set_mode(body, p_mode);
		if (p_shape.is_valid()) {
			server->body_add_shape(body, p_shape);
		}
		server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), p_position));
		server->body_set_space(body, space);
		rids.push_back(body);
		return body;
	}
	RID add_ground() { return add_body(PS3DE::BODY_MODE_STATIC, add_shape(server->world_boundary_shape_create(), Plane(0, 1, 0, 0))); }

	Transform3D get_transform(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_TRANSFORM); }
	Vector3 get_position(RID p_body) const { return get_transform(p_body).origin; }
	Vector3 get_velocity(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_LINEAR_VELOCITY); }
	Vector3 get_spin(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_ANGULAR_VELOCITY); }

	void step(int p_count = 1) {
		for (int i = 0; i < p_count; i++) {
			server->sync();
			server->flush_queries();
			server->end_sync();
			server->step(STEP);
			get_space()->wait_for_step();
		}
	}
};

} // namespace TestSuperdexPhysics
