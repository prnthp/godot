/**************************************************************************/
/*  test_superdex_robotics.cpp                                            */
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

// The test header isn't included, since that would add its tests twice.

#include "../misc/superdex_bot_loader.h"
#include "../objects/superdex_bot_simulation.h"
#include "../resources/superdex_bot.h"

#include "modules/superdex_physics/misc/superdex_conversions.h"

namespace TestSuperdexRobotics {

Ref<SuperdexBotSimulation> make_simulation(const Ref<SuperdexBot> &p_bot, SuperdexBotSimulation::Settings p_settings, const SuperdexBotSimulation::Drive &p_drive) {
	p_settings.loader = p_bot->get_loader();
	p_settings.name = "test";
	return Ref<SuperdexBotSimulation>(memnew(SuperdexBotSimulation(p_settings, PackedFloat64Array(), p_drive)));
}

PackedVector3Array get_link_positions(const Ref<SuperdexBot> &p_bot, const PackedFloat64Array &p_pose) {
	LocalVector<SuperdexActorLayout> actors;
	p_bot->get_loader()->get_layout(p_pose, actors);
	PackedVector3Array positions;
	for (const SuperdexActorLayout &actor : actors) {
		if (actor.type == SuperdexActorGroup::ACTOR_LINK) {
			positions.push_back(actor.transform.origin);
		}
	}
	return positions;
}

PackedStringArray get_skin_links(const Ref<SuperdexBot> &p_bot, const PackedFloat64Array &p_pose, Vector<Transform3D> &r_transforms) {
	LocalVector<SuperdexActorLayout> actors;
	p_bot->get_loader()->get_layout(p_pose, actors);
	PackedStringArray names;
	const SuperdexActorLayout &robot = actors[0];
	for (int i = 0; i < robot.skin_links.size(); i++) {
		for (const SuperdexActorLayout &actor : actors) {
			if (actor.path == robot.skin_links[i]) {
				names.push_back(actor.path.get_file());
				r_transforms.push_back(actor.transform.scaled_local(Vector3(1, 1, 1) * actor.scale) * robot.skin_transforms[i]);
			}
		}
	}
	return names;
}

} // namespace TestSuperdexRobotics
