/**************************************************************************/
/*  superdex_actor_layout.h                                               */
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

#include "superdex_actor_group.h"

// Where an actor of a prefab or robot is before the simulation starts, and what it looks like.
struct SuperdexActorLayout {
	SuperdexActorGroup::ActorType type = SuperdexActorGroup::ACTOR_RIGID;
	// Unique, starting with the names of nested prefabs.
	String path;
	// Within the prefab or robot, with SuperDex Studio's axes.
	Transform3D transform;
	// The scale of everything that belongs to this actor.
	real_t scale = 1.0;
	// Where the models are within the actor, before `scale`. Empty paths mean that there is none.
	String shape;
	Transform3D shape_transform;
	String render_model;
	Transform3D render_transform;
	// For articulated actors, a model that bends with the links. For each of its bones there's the path of a link, and
	// where the model is within that link while the actor is at rest, before `scale`.
	String skin_model;
	PackedStringArray skin_links;
	Vector<Transform3D> skin_transforms;
};
