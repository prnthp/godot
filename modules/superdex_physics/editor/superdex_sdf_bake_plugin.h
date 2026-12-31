/**************************************************************************/
/*  superdex_sdf_bake_plugin.h                                            */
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

#include "editor/inspector/editor_inspector.h"
#include "editor/plugins/editor_plugin.h"
#include "scene/gui/box_container.h"

class CollisionObject3D;
class EditorSpinSlider;
class OptionButton;

// Bakes every SDF that a body would otherwise need to bake while the game runs.
class SuperdexSDFBakeControls : public VBoxContainer {
	GDCLASS(SuperdexSDFBakeControls, VBoxContainer);

	enum Unit {
		UNIT_EDGES,
		UNIT_METERS,
	};

	ObjectID body_id;
	EditorSpinSlider *relative_size = nullptr;
	EditorSpinSlider *size = nullptr;
	OptionButton *unit = nullptr;

	void _unit_selected(int p_unit);
	void _bake_pressed();
	void _bake(CollisionObject3D *p_body);

public:
	explicit SuperdexSDFBakeControls(const CollisionObject3D *p_body);
};

// Adds them to bodies.
class EditorInspectorPluginSuperdexSDF : public EditorInspectorPlugin {
	GDCLASS(EditorInspectorPluginSuperdexSDF, EditorInspectorPlugin);

public:
	virtual bool can_handle(Object *p_object) override;
	virtual void parse_begin(Object *p_object) override;
};

class SuperdexSDFBakePlugin : public EditorPlugin {
	GDCLASS(SuperdexSDFBakePlugin, EditorPlugin);

public:
	virtual String get_plugin_name() const override { return "SuperdexSDFBake"; }

	SuperdexSDFBakePlugin();
};
