/**************************************************************************/
/*  superdex_space_3d.cpp                                                 */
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

#include "superdex_space_3d.h"

#include "../superdex_context.h"

#include "core/error/error_macros.h"

#include <mochi_physics/mochi_physics.h>

SuperdexSpace3D::~SuperdexSpace3D() {
	// Destroying the context also destroys its scenes.
	if (scene != nullptr && SuperdexContext::get() != nullptr) {
		SuperdexContext::get()->DestroyScene(scene);
	}
}

mochi::Scene *SuperdexSpace3D::get_scene() {
	if (scene == nullptr) {
		ERR_FAIL_NULL_V(SuperdexContext::get(), nullptr);
		scene = SuperdexContext::get()->CreateScene("Godot space");
		ERR_FAIL_NULL_V_MSG(scene, nullptr, "Failed to create a Superdex scene.");
	}
	return scene;
}

void SuperdexSpace3D::step(double p_step) {
	mochi::Scene *current_scene = get_scene();
	if (current_scene != nullptr) {
		current_scene->Step(p_step);
	}
}

double SuperdexSpace3D::get_last_step() const {
	return scene != nullptr ? scene->GetLastTimeStep() : 0.0;
}
