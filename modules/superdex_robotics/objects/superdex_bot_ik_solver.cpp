/**************************************************************************/
/*  superdex_bot_ik_solver.cpp                                            */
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

#include "superdex_bot_ik_solver.h"

#include "../misc/superdex_bot_loader.h"
#include "../resources/superdex_bot.h"

#include "modules/superdex_physics/misc/superdex_conversions.h"
#include "modules/superdex_physics/superdex_context.h"

using namespace superdex::robotics;

namespace {

// This runs on the thread that calls it, unlike the simulation.
class ScopedThreadBinding {
	mochi::Context *context = SuperdexContext::get();

public:
	ScopedThreadBinding() {
		if (context != nullptr) {
			context->BindThisThread();
		}
	}
	~ScopedThreadBinding() {
		if (context != nullptr) {
			context->UnbindThisThread();
		}
	}
};

} // namespace

SuperdexBotIKSolver::SuperdexBotIKSolver(const Ref<SuperdexBot> &p_bot, real_t p_scale) :
		bot(p_bot) {
	const Ref<SuperdexBotLoader> loader = bot->get_loader();
	ERR_FAIL_COND(loader.is_null() || !loader->is_valid());
	if (SuperdexContext::get() == nullptr) {
		// The node of the robot warns about this.
		return;
	}
	const ScopedThreadBinding binding;
	BotPrefab prefab = loader->get_prefab();
	prefab.worldFromRoot = mochi::TransformRT::Identity();
	prefab.scale *= (mochi::real)p_scale;
	BotIKCreateParams params;
	params.fixedBase = true;
	mochi::Error error;
	ik = BotIK::Create(SuperdexContext::get(), prefab, params, *loader.ptr(), error);
	if (!error.IsOK()) {
		ERR_PRINT(vformat("Failed to set up inverse kinematics for the Superdex robot '%s': %s", loader->get_name(), error.GetDescription()));
		BotIK::Destroy(ik);
		ik = nullptr;
	}
}

SuperdexBotIKSolver::~SuperdexBotIKSolver() {
	const ScopedThreadBinding binding;
	BotIK::Destroy(ik);
}

void SuperdexBotIKSolver::_remove_other_goals(HashSet<int> &r_links, const HashSet<int> &p_new_links, bool p_rotation) {
	mochi::Error error;
	for (int link : r_links) {
		if (!p_new_links.has(link)) {
			if (p_rotation) {
				ik->ClearRotationGoal(link, error);
			} else {
				ik->ClearPositionGoal(link, error);
			}
		}
	}
	r_links.clear();
	for (int link : p_new_links) {
		r_links.insert(link);
	}
}

bool SuperdexBotIKSolver::solve(const Vector<Goal> &p_goals, const Limits &p_limits, PackedFloat64Array &r_pose) {
	ERR_FAIL_NULL_V(ik, false);
	const ScopedThreadBinding binding;
	const Ref<SuperdexBotLoader> loader = bot->get_loader();
	const BotPrefab &prefab = loader->get_prefab();
	const int dofs = ik->GetNumDofs();
	ERR_FAIL_COND_V(r_pose.size() != dofs, false);

	mochi::Error error;
	std::vector<mochi::real> pose;
	for (double position : r_pose) {
		pose.push_back((mochi::real)position);
	}
	ik->SetJointPositions(mochi::Span<const mochi::real>(pose.data(), pose.size()), error);

	mochi::experimental::IKSolverParams params = ik->GetSolverParams();
	params.maxIter = p_limits.max_iterations;
	params.positionErrorThres = p_limits.position_tolerance;
	params.rotationErrorThres = p_limits.rotation_tolerance;
	ik->SetSolverParams(params);

	HashSet<int> new_position_links;
	HashSet<int> new_rotation_links;
	HashSet<int> moving_links;
	for (const Goal &goal : p_goals) {
		const int link = FindLinkIndexByName(prefab, std::string_view(goal.link.utf8().get_data()));
		if (link < 0) {
			ERR_PRINT_ONCE(vformat("The Superdex robot '%s' has no link called '%s' for inverse kinematics.", loader->get_name(), goal.link));
			continue;
		}
		const mochi::TransformRT offset = to_superdex(goal.offset);
		const mochi::TransformRT target = to_superdex(goal.target);
		if (goal.position_stiffness > 0.0) {
			ik->SetPositionGoal(link, to_superdex(goal.offset.origin), to_superdex(goal.target.origin), (mochi::real)goal.position_stiffness, error);
			new_position_links.insert(link);
		}
		if (goal.rotation_stiffness > 0.0) {
			ik->SetRotationGoal(link, offset.GetRotation(), target.GetRotation(), (mochi::real)goal.rotation_stiffness, error);
			new_rotation_links.insert(link);
		}
		if (goal.position_stiffness > 0.0 || goal.rotation_stiffness > 0.0) {
			for (int moving = link; moving >= 0; moving = prefab.links[moving].parentLink) {
				moving_links.insert(moving);
			}
		}
	}
	_remove_other_goals(position_links, new_position_links, false);
	_remove_other_goals(rotation_links, new_rotation_links, true);
	if (moving_links.is_empty()) {
		return true;
	}

	const bool reached = ik->SolveIK(error);
	ERR_FAIL_COND_V_MSG(!error.IsOK(), false, vformat("Failed to run inverse kinematics for the Superdex robot '%s': %s", loader->get_name(), error.GetDescription()));
	const mochi::Span<const mochi::real> positions = ik->GetJointPositions();
	for (int i = 0; i < dofs; i++) {
		// Every joint has the same index as the link that it moves.
		if (moving_links.has(prefab._dofIndices[i]) && Math::is_finite(positions[i])) {
			r_pose.write[i] = positions[i];
		}
	}
	return reached;
}
