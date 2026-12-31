/**************************************************************************/
/*  superdex_debugger_3d.h                                                */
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

#include "../objects/superdex_debug_drawing.h"

#include "core/templates/hash_set.h"
#include "scene/3d/node_3d.h"
#include "scene/resources/material.h"
#include "scene/resources/mesh.h"

class SuperdexSpace3D;

// Shows what Superdex does in the world that this node is in, and can pause and record it.
class SuperdexDebugger3D : public Node3D {
	GDCLASS(SuperdexDebugger3D, Node3D);

	bool draw_enabled = true;
	bool draw_on_top = true;
	real_t line_scale = 1.0;
	real_t force_scale = 0.1;
	Color mesh_color = Color(1, 1, 1, 0.2);
	// Names of properties without "features/".
	HashSet<String> features;
	bool paused = false;

	// Added by the engine to show collision shapes that Godot doesn't know about.
	bool is_automatic = false;

	RID space;
	Ref<SuperdexDebugDrawing> drawing;
	// The recording that the simulation currently writes.
	Ref<RefCounted> recording;

	Ref<ArrayMesh> mesh;
	Ref<StandardMaterial3D> material;
	RID instance;

	static bool _is_default_feature(const String &p_feature);
	static SuperdexDebugger3D *_find(RID p_space);

	SuperdexSpace3D *_get_space() const;
	void _attach();
	void _detach();
	void _update_drawing();
	void _update_material();
	void _update_mesh();

protected:
	static void _bind_methods();
	void _notification(int p_what);
	bool _set(const StringName &p_name, const Variant &p_value);
	bool _get(const StringName &p_name, Variant &r_value) const;
	void _get_property_list(List<PropertyInfo> *p_list) const;
	bool _property_can_revert(const StringName &p_name) const;
	bool _property_get_revert(const StringName &p_name, Variant &r_value) const;

public:
	SuperdexDebugger3D();

	// Makes the collision shapes near a node visible if that's enabled in the scene tree.
	static void show_collisions(Node3D *p_node);

	static PackedStringArray get_feature_list();
	static String get_feature_description(const String &p_feature);

	void set_draw_enabled(bool p_enabled);
	bool is_draw_enabled() const { return draw_enabled; }
	void set_draw_on_top(bool p_on_top);
	bool is_draw_on_top() const { return draw_on_top; }
	void set_line_scale(real_t p_scale);
	real_t get_line_scale() const { return line_scale; }
	void set_force_scale(real_t p_scale);
	real_t get_force_scale() const { return force_scale; }
	void set_mesh_color(const Color &p_color);
	Color get_mesh_color() const { return mesh_color; }
	void set_feature_enabled(const String &p_feature, bool p_enabled);
	bool is_feature_enabled(const String &p_feature) const;

	void set_paused(bool p_paused);
	bool is_paused() const { return paused; }
	void step();

	void start_recording(const String &p_path, bool p_all_data = false);
	void stop_recording();
	bool is_recording() const;

	Dictionary get_statistics() const;

	PackedStringArray get_configuration_warnings() const override;
};
