/**************************************************************************/
/*  superdex_debug_drawing.h                                              */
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

#include "../spaces/superdex_space_object.h"

#include "core/math/color.h"
#include "core/os/mutex.h"
#include "core/templates/hash_map.h"
#include "core/variant/callable.h"
#include "core/variant/variant.h"

// Lets Superdex draw what happens in a space, and passes the lines on to the main thread. There can only be
// one for each space, because Superdex has one set of enabled features for each scene.
class SuperdexDebugDrawing : public SuperdexSpaceObject {
	GDSOFTCLASS(SuperdexDebugDrawing, SuperdexSpaceObject);

public:
	struct Settings {
		bool enabled = false;
		// Indices of `SuperdexContext::get_debug_features`.
		LocalVector<int> features;
		// Only for the distance between the ends of a line.
		real_t line_scale = 1.0;
		// How long the lines of contact forces are, in meters per newton.
		real_t force_scale = 0.1;
		// Instead of white, which is what Superdex uses for meshes.
		Color mesh_color = Color(1, 1, 1);
	};

	// Each line has two points. All of them are in global coordinates.
	struct Lines {
		PackedVector3Array points;
		PackedColorArray colors;
	};

private:
	// Used by the simulation.
	Settings settings;
	// Superdex draws contact forces 20 meters long for each newton, and there's no way to tell which lines they are.
	// So they are drawn here instead, which needs the contacts of each actor.
	bool draw_forces = false;
	HashMap<uint64_t, uint64_t> contact_queries;

	void _cancel_contact_queries(mochi::Scene *p_scene);
	void _draw_forces(mochi::Scene *p_scene, Lines &r_lines);

	Mutex mutex;
	// Not passed on yet.
	Lines lines;
	bool has_lines = false;
	Callable updated_callback;

public:
	// These are called by the simulation.
	virtual void create(mochi::Scene *p_scene) override {}
	virtual void destroy(mochi::Scene *p_scene) override;
	virtual void post_step(mochi::Scene *p_scene, double p_duration) override { draw(p_scene); }
	void apply_settings(mochi::Scene *p_scene, const Settings &p_settings);
	void draw(mochi::Scene *p_scene);

	virtual void call_queries() override;

	// Called on the main thread when there are new lines.
	void set_updated_callback(const Callable &p_callback) { updated_callback = p_callback; }
	Lines get_lines();
};
