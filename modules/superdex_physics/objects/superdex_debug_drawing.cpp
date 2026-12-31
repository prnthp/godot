/**************************************************************************/
/*  superdex_debug_drawing.cpp                                            */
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

#include "superdex_debug_drawing.h"

#include "../misc/superdex_conversions.h"

void SuperdexDebugDrawing::destroy(mochi::Scene *p_scene) {
	apply_settings(p_scene, Settings());
}

void SuperdexDebugDrawing::apply_settings(mochi::Scene *p_scene, const Settings &p_settings) {
	settings = p_settings;
	mochi::DebugDraw &debug_draw = p_scene->GetDebugDraw();
	const int forces_feature = debug_draw.FindFeature("Actor Active Contact Forces");
	for (int i = 0; i < debug_draw.GetNumFeatures(); i++) {
		debug_draw.EnableFeature(i, i != forces_feature && settings.features.has(i));
	}
	debug_draw.Enable(settings.enabled && !settings.features.is_empty());

	draw_forces = settings.enabled && settings.features.has(forces_feature);
	if (!draw_forces) {
		_cancel_contact_queries(p_scene);
	}
}

void SuperdexDebugDrawing::_cancel_contact_queries(mochi::Scene *p_scene) {
	if (contact_queries.is_empty()) {
		return;
	}
	p_scene->ForEachActor([this](mochi::Actor *p_actor) {
		const uint64_t *query = contact_queries.getptr(p_actor->GetHandle().value);
		if (query != nullptr) {
			p_actor->CancelQuery(mochi::QueryHandle{ *query });
		}
	});
	contact_queries.clear();
}

void SuperdexDebugDrawing::_draw_forces(mochi::Scene *p_scene, Lines &r_lines) {
	// The same colors as in Superdex. The second one is for forces that an actor gets from the surface of another one.
	const Color direct_color = Color(0, 0, 1);
	const Color indirect_color = Color(0, 1, 1);

	// Without the actors that don't exist anymore.
	HashMap<uint64_t, uint64_t> current_queries;
	p_scene->ForEachActor([&](mochi::Actor *p_actor) {
		const mochi::ActorHandle handle = p_actor->GetHandle();
		mochi::Error error;
		const uint64_t *query = contact_queries.getptr(handle.value);
		if (query != nullptr) {
			current_queries.insert(handle.value, *query);
		} else if (p_actor->IsQuerySupported(mochi::QueryType::ContactPoints)) {
			current_queries.insert(handle.value, p_actor->RegisterQuery(mochi::QueryType::ContactPoints, error).value);
		} else {
			return;
		}
		// This fails until there are results, which can take until the next step.
		const mochi::Span<const mochi::ContactPoint> contacts = p_actor->GetContactPointsWorld(error);
		if (!error.IsOK()) {
			return;
		}
		for (const mochi::ContactPoint &contact : contacts) {
			const Vector3 force = to_godot(contact.force);
			if (force == Vector3()) {
				continue;
			}
			const bool is_direct = contact.actorB != handle;
			const Vector3 start = to_godot(is_direct ? contact.posA : contact.posB);
			r_lines.points.push_back(start);
			r_lines.points.push_back(start + force * (is_direct ? settings.force_scale : -settings.force_scale));
			const Color color = is_direct ? direct_color : indirect_color;
			r_lines.colors.push_back(color);
			r_lines.colors.push_back(color);
		}
	});
	contact_queries = current_queries;
}

void SuperdexDebugDrawing::draw(mochi::Scene *p_scene) {
	constexpr int CIRCLE_SEGMENTS = 12;

	Lines drawn;
	mochi::DebugDraw &debug_draw = p_scene->GetDebugDraw();
	if (settings.enabled && debug_draw.IsEnabled()) {
		// Superdex reuses the memory of this.
		const mochi::DebugDrawData data = debug_draw.GatherData();
		const mochi::DebugDrawLineVertices &vertices = data.lineVertices;
		const mochi::DebugDrawSpheres &spheres = data.spheres;
		const int line_points = vertices.positions.size() / 2 * 2;
		const int sphere_points = 3 * CIRCLE_SEGMENTS * 2;
		drawn.points.resize(line_points + spheres.positions.size() * sphere_points);
		drawn.colors.resize(drawn.points.size());
		Vector3 *points = drawn.points.ptrw();
		Color *colors = drawn.colors.ptrw();

		const auto to_color = [this](const mochi::Color &p_color) {
			if (p_color[0] == 255 && p_color[1] == 255 && p_color[2] == 255) {
				return settings.mesh_color;
			}
			return Color::from_rgba8(p_color[0], p_color[1], p_color[2], p_color[3]);
		};
		for (int i = 0; i < line_points; i += 2) {
			const Vector3 start = to_godot(vertices.positions[i]);
			points[i] = start;
			points[i + 1] = start + (to_godot(vertices.positions[i + 1]) - start) * settings.line_scale;
			colors[i] = to_color(vertices.colors[i]);
			colors[i + 1] = to_color(vertices.colors[i + 1]);
		}

		// A circle around each axis.
		int index = line_points;
		for (size_t i = 0; i < spheres.positions.size(); i++) {
			const Vector3 center = to_godot(spheres.positions[i]);
			const Color color = to_color(spheres.colors[i]);
			for (int j = 0; j < sphere_points; j++) {
				const int axis = j / (CIRCLE_SEGMENTS * 2);
				const real_t angle = Math::TAU * ((j + 1) / 2 % CIRCLE_SEGMENTS) / CIRCLE_SEGMENTS;
				Vector3 offset;
				offset[(axis + 1) % 3] = Math::cos(angle);
				offset[(axis + 2) % 3] = Math::sin(angle);
				points[index] = center + offset * spheres.radii[i];
				colors[index] = color;
				index++;
			}
		}
	}
	if (draw_forces) {
		_draw_forces(p_scene, drawn);
	}

	MutexLock lock(mutex);
	lines = drawn;
	has_lines = true;
}

void SuperdexDebugDrawing::call_queries() {
	{
		MutexLock lock(mutex);
		if (!has_lines) {
			return;
		}
	}
	if (updated_callback.is_valid()) {
		updated_callback.call();
	}
}

SuperdexDebugDrawing::Lines SuperdexDebugDrawing::get_lines() {
	MutexLock lock(mutex);
	has_lines = false;
	const Lines result = lines;
	lines = Lines();
	return result;
}
