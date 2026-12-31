/**************************************************************************/
/*  superdex_bot_controller.h                                             */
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

#include "core/io/resource.h"

// One of Superdex's controllers with its settings, which have the same names as in Superdex.
class SuperdexBotController : public Resource {
	GDCLASS(SuperdexBotController, Resource);

	String controller_name;
	String type = "BASIC_JSC_PD";
	Dictionary parameters;
	Dictionary init_arguments;

protected:
	static void _bind_methods();

public:
	void set_controller_name(const String &p_name);
	String get_controller_name() const { return controller_name; }
	void set_type(const String &p_type);
	String get_type() const { return type; }
	void set_parameters(const Dictionary &p_parameters);
	Dictionary get_parameters() const { return parameters; }
	void set_init_arguments(const Dictionary &p_arguments);
	Dictionary get_init_arguments() const { return init_arguments; }

	// Finds out what type of controller the settings in a `.superdex_controller` file are for.
	Error load_file(const String &p_path);
};
