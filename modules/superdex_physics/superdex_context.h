/**************************************************************************/
/*  superdex_context.h                                                    */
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

#include "core/string/ustring.h"
#include "core/templates/local_vector.h"

// Superdex headers are only included from .cpp files, so that other code can use this module's
// headers without Superdex's include paths and defines.
namespace mochi {
class Context;
} // namespace mochi

// There is one context, because Superdex allows only one for each thread. It owns the worker threads and creates scenes and shapes.
// The thread that creates it is bound to it; any other thread must be bound before using it.
namespace SuperdexContext {

// Returns false if the context could not be created.
bool create();
void destroy();

// Null unless a Superdex physics server is running.
mochi::Context *get();

// SuperDex's debugger app can connect to this and pause the simulation, even in the middle of a step.
bool is_debugger_connected();
// Ends the connection, so that nothing waits for the debugger anymore. A new one can be made afterwards.
void disconnect_debugger();

// Something that Superdex can draw to show what happens in a scene.
struct DebugFeature {
	String name;
	String description;
};
// In the order that Superdex uses. Empty until a Superdex physics server has been running.
const LocalVector<DebugFeature> &get_debug_features();

} // namespace SuperdexContext
