/**************************************************************************/
/*  superdex_articulation_3d.h                                            */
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

#include "superdex_actor_3d.h"

// Rigid links connected by joints, which Superdex simulates as one actor.
class SuperdexArticulation3D : public SuperdexActor3D {
	GDCLASS(SuperdexArticulation3D, SuperdexActor3D);

protected:
	static void _bind_methods();

public:
	int get_joint_count() const;
	String get_joint_name(int p_joint) const;
	int find_joint(const String &p_name) const;
	// Joints have between 0 and 6 degrees of freedom.
	int get_joint_first_dof(int p_joint) const;
	int get_joint_dof_count(int p_joint) const;

	int get_dof_count() const;
	PackedFloat64Array get_dof_lower_limits() const;
	PackedFloat64Array get_dof_upper_limits() const;
	void set_dof_positions(const PackedFloat64Array &p_positions);
	PackedFloat64Array get_dof_positions() const { return get_actor_state().dof_positions; }
	void set_dof_velocities(const PackedFloat64Array &p_velocities);
	PackedFloat64Array get_dof_velocities() const { return get_actor_state().dof_velocities; }
	void set_dof_forces(const PackedFloat64Array &p_forces);
};
