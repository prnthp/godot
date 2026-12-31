/**************************************************************************/
/*  superdex_project_settings.h                                           */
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

class SuperdexProjectSettings {
public:
	// If true, a physics tick never waits for the simulation. If false, every tick waits for the step
	// that the previous tick started, so the simulation always advances by the same amount.
	inline static bool async_stepping = true;
	// Number of simulation steps that each physics tick is divided into.
	inline static int substeps = 1;
	// One of `mochi::IntegrationMethod`.
	inline static int integration_method = 0;
	// Steps usually end earlier because they have converged.
	inline static int max_solver_iterations = 4;

	enum JointWorldNode {
		JOINT_WORLD_NODE_A,
		JOINT_WORLD_NODE_B,
	};
	// Which body stands for the world if a joint only has one.
	inline static int joint_world_node = JOINT_WORLD_NODE_A;

	// Whether SuperDex's debugger app can connect to the running game, and the first port to try.
	inline static bool debugger_enabled = false;
	inline static int debugger_port = 7333;

	static void register_settings();
	static void read_settings();
};
