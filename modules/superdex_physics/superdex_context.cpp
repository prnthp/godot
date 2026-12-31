/**************************************************************************/
/*  superdex_context.cpp                                                  */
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

#include "superdex_context.h"

#include "misc/superdex_shape_owner.h"
#include "superdex_project_settings.h"

#include "core/config/engine.h"
#include "core/error/error_macros.h"
#include "core/string/print_string.h"
#include "core/variant/variant.h"

#include <mochi_core/utils/coordinate_space.h>
#include <mochi_physics/mochi_physics.h>

#include <string>

static mochi::Context *context = nullptr;

static LocalVector<SuperdexContext::DebugFeature> debug_features;

static void read_debug_features() {
	if (!debug_features.is_empty()) {
		return;
	}
	// They are the same for all scenes, but only a scene can list them.
	mochi::Scene *scene = context->CreateScene("Godot debug features");
	ERR_FAIL_NULL(scene);
	const mochi::DebugDraw &debug_draw = scene->GetDebugDraw();
	for (int i = 0; i < debug_draw.GetNumFeatures(); i++) {
		const std::string name(debug_draw.GetFeatureName(i));
		const std::string description(debug_draw.GetFeatureDescription(i));
		debug_features.push_back({ String::utf8(name.c_str()), String::utf8(description.c_str()) });
	}
	context->DestroyScene(scene);
}

static void start_debugger() {
#ifdef DEBUG_ENABLED
	// The editor has a physics server too, but nothing to debug.
	if (!SuperdexProjectSettings::debugger_enabled || Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	mochi::DebugServer &server = context->GetDebugServer();
	server.SetCoordinateSpace(mochi::CoordinateSpace(mochi::CoordinateSpaceAxes::RUB, 1.0));
	server.Start(SuperdexProjectSettings::debugger_port);
	if (server.GetPort() != 0) {
		print_line(vformat("Superdex: The physics debugger can connect to port %d.", server.GetPort()));
	} else {
		WARN_PRINT("Superdex couldn't open a port for its physics debugger.");
	}
#endif
}

// Can be called from Superdex's worker threads.
static void log_callback(mochi::LogChannel p_channel, const char *p_message, const char *p_file, int p_line) {
	const String message = "Superdex: " + String::utf8(p_message).strip_edges();

	switch (p_channel) {
		case mochi::LogChannel::Error: {
			_err_print_error("Superdex", p_file, p_line, message);
		} break;
		case mochi::LogChannel::Warning: {
			_err_print_error("Superdex", p_file, p_line, message, false, ERR_HANDLER_WARNING);
		} break;
		default: {
			print_verbose(message);
		} break;
	}
}

bool SuperdexContext::create() {
	ERR_FAIL_COND_V_MSG(context != nullptr, false, "Only one Superdex physics server can exist at a time.");

	mochi::Context::SetLogCallback(&log_callback);
	context = mochi::CreateContext();
	ERR_FAIL_NULL_V_MSG(context, false, "Failed to create the Superdex context.");

	read_debug_features();
	start_debugger();
	print_verbose(vformat("Superdex: Created context with %d threads.", context->GetNumThreads()));
	return true;
}

void SuperdexContext::destroy() {
	if (context != nullptr) {
		context->GetDebugServer().Stop();
		SuperdexShapeOwner::release_all_shapes();
		mochi::DestroyContext(context);
		context = nullptr;
	}
	mochi::Context::SetLogCallback({});
}

mochi::Context *SuperdexContext::get() {
	return context;
}

bool SuperdexContext::is_debugger_connected() {
	return context != nullptr && context->GetDebugServer().HasConnection();
}

void SuperdexContext::disconnect_debugger() {
	if (context != nullptr) {
		context->GetDebugServer().Stop();
		start_debugger();
	}
}

const LocalVector<SuperdexContext::DebugFeature> &SuperdexContext::get_debug_features() {
	return debug_features;
}
