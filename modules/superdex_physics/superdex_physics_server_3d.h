/**************************************************************************/
/*  superdex_physics_server_3d.h                                          */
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

#include "spaces/superdex_space_3d.h"

#include "core/templates/hash_set.h"
#include "core/templates/rid_owner.h"
#include "servers/physics_3d/physics_server_3d_dummy.h"

// Simulates each space with a Superdex scene.
//
// Only spaces are implemented so far. Everything else falls through to the dummy server, so shapes,
// bodies, areas, joints and queries exist as nodes but have no effect.
class SuperdexPhysicsServer3D final : public PhysicsServer3DDummy {
	GDSOFTCLASS(SuperdexPhysicsServer3D, PhysicsServer3DDummy);

	mutable RID_PtrOwner<SuperdexSpace3D, true> space_owner;
	HashSet<SuperdexSpace3D *> active_spaces;
	bool active = true;

public:
	static constexpr const char *SERVER_NAME = "Superdex";

	virtual RID space_create() override;
	virtual void space_set_active(RID p_space, bool p_active) override;
	virtual bool space_is_active(RID p_space) const override;

	virtual void free_rid(RID p_rid) override;

	virtual void set_active(bool p_active) override { active = p_active; }
	virtual void init() override;
	virtual void step(real_t p_step) override;
	virtual void finish() override;

	SuperdexSpace3D *get_space(RID p_space) const { return space_owner.get_or_null(p_space); }
};
