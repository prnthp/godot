/**************************************************************************/
/*  superdex_bot_sensor.h                                                 */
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

// A sensor that is added to a robot, in addition to those in its file.
class SuperdexBotSensor : public Resource {
	GDCLASS(SuperdexBotSensor, Resource);

	String sensor_name;
	String type = "SENSOR_LINK_CONTACT_FORCE";
	String link;
	Transform3D transform;
	Dictionary parameters;
	PackedStringArray inputs;

protected:
	static void _bind_methods();

public:
	void set_sensor_name(const String &p_name);
	String get_sensor_name() const { return sensor_name; }
	void set_type(const String &p_type);
	String get_type() const { return type; }
	void set_link(const String &p_link);
	String get_link() const { return link; }
	void set_transform(const Transform3D &p_transform);
	Transform3D get_transform() const { return transform; }
	void set_parameters(const Dictionary &p_parameters);
	Dictionary get_parameters() const { return parameters; }
	void set_inputs(const PackedStringArray &p_inputs);
	PackedStringArray get_inputs() const { return inputs; }
};
