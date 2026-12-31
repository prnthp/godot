/**************************************************************************/
/*  superdex_bot_sensor.cpp                                               */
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

#include "superdex_bot_sensor.h"

#include "core/object/class_db.h"

void SuperdexBotSensor::set_sensor_name(const String &p_name) {
	sensor_name = p_name;
	emit_changed();
}

void SuperdexBotSensor::set_type(const String &p_type) {
	type = p_type;
	emit_changed();
}

void SuperdexBotSensor::set_link(const String &p_link) {
	link = p_link;
	emit_changed();
}

void SuperdexBotSensor::set_transform(const Transform3D &p_transform) {
	transform = p_transform;
	emit_changed();
}

void SuperdexBotSensor::set_parameters(const Dictionary &p_parameters) {
	parameters = p_parameters;
	emit_changed();
}

void SuperdexBotSensor::set_inputs(const PackedStringArray &p_inputs) {
	inputs = p_inputs;
	emit_changed();
}

void SuperdexBotSensor::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_sensor_name", "name"), &SuperdexBotSensor::set_sensor_name);
	ClassDB::bind_method(D_METHOD("get_sensor_name"), &SuperdexBotSensor::get_sensor_name);
	ClassDB::bind_method(D_METHOD("set_type", "type"), &SuperdexBotSensor::set_type);
	ClassDB::bind_method(D_METHOD("get_type"), &SuperdexBotSensor::get_type);
	ClassDB::bind_method(D_METHOD("set_link", "link"), &SuperdexBotSensor::set_link);
	ClassDB::bind_method(D_METHOD("get_link"), &SuperdexBotSensor::get_link);
	ClassDB::bind_method(D_METHOD("set_transform", "transform"), &SuperdexBotSensor::set_transform);
	ClassDB::bind_method(D_METHOD("get_transform"), &SuperdexBotSensor::get_transform);
	ClassDB::bind_method(D_METHOD("set_parameters", "parameters"), &SuperdexBotSensor::set_parameters);
	ClassDB::bind_method(D_METHOD("get_parameters"), &SuperdexBotSensor::get_parameters);
	ClassDB::bind_method(D_METHOD("set_inputs", "inputs"), &SuperdexBotSensor::set_inputs);
	ClassDB::bind_method(D_METHOD("get_inputs"), &SuperdexBotSensor::get_inputs);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "sensor_name"), "set_sensor_name", "get_sensor_name");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "type", PROPERTY_HINT_ENUM_SUGGESTION, "SENSOR_LINK_CONTACT_FORCE,SENSOR_LINK_VERTEX_FORCE,SENSOR_JOINT_ENCODER,SENSOR_ARTICULATED_JOINT_WRENCH,SENSOR_AGGREGATE_FORCE,SENSOR_CONCAT,SENSOR_DELAY_LINE,SENSOR_GAUSSIAN_NOISE,SENSOR_UNIFORM_NOISE,SENSOR_OUTLIER_INJECTION"), "set_type", "get_type");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "link"), "set_link", "get_link");
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "transform", PROPERTY_HINT_NONE, "suffix:m"), "set_transform", "get_transform");
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "parameters"), "set_parameters", "get_parameters");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "inputs"), "set_inputs", "get_inputs");
}
