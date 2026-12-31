/**************************************************************************/
/*  superdex_physics_server_3d.cpp                                        */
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

#include "superdex_physics_server_3d.h"

#include "superdex_context.h"

RID SuperdexPhysicsServer3D::space_create() {
	SuperdexSpace3D *space = memnew(SuperdexSpace3D);
	RID rid = space_owner.make_rid(space);
	space->set_rid(rid);
	return rid;
}

void SuperdexPhysicsServer3D::space_set_active(RID p_space, bool p_active) {
	SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);

	space->set_active(p_active);
	if (p_active) {
		active_spaces.insert(space);
	} else {
		active_spaces.erase(space);
	}
}

bool SuperdexPhysicsServer3D::space_is_active(RID p_space) const {
	const SuperdexSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, false);
	return space->is_active();
}

void SuperdexPhysicsServer3D::free_rid(RID p_rid) {
	if (p_rid.is_null()) {
		// What the dummy server returns for everything that is not implemented yet.
		return;
	}

	SuperdexSpace3D *space = space_owner.get_or_null(p_rid);
	ERR_FAIL_NULL_MSG(space, "Failed to free RID: The specified RID has no owner.");

	active_spaces.erase(space);
	space_owner.free(p_rid);
	memdelete(space);
}

void SuperdexPhysicsServer3D::init() {
	PhysicsServer3DDummy::init();

	if (SuperdexContext::create()) {
		WARN_PRINT("Superdex physics is under development: 3D bodies, areas, joints and queries have no effect yet.");
	}
}

void SuperdexPhysicsServer3D::step(real_t p_step) {
	if (!active) {
		return;
	}

	for (SuperdexSpace3D *space : active_spaces) {
		space->step(p_step);
	}
}

void SuperdexPhysicsServer3D::finish() {
	SuperdexContext::destroy();
	PhysicsServer3DDummy::finish();
}
