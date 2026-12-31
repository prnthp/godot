/**************************************************************************/
/*  superdex_skin_3d.h                                                    */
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

#include "scene/3d/visual_instance_3d.h"
#include "scene/resources/mesh.h"
#include "scene/resources/packed_scene.h"

// The skin of an articulated actor, such as a glove that covers all links of a hand. The prefab or robot that the parent
// belongs to defines which link each bone of the model follows.
class SuperdexSkin3D : public GeometryInstance3D {
	GDCLASS(SuperdexSkin3D, GeometryInstance3D);

	struct Bone {
		String link_path;
		ObjectID link;
		// Where the mesh is within the link while the actor is at rest.
		Transform3D link_from_mesh;
		// The part of the mesh that this bone moves. The size is negative if there's nothing.
		AABB bounds;
		// Within this node.
		Transform3D transform;
	};

	Ref<PackedScene> model;
	Ref<Mesh> mesh;
	RID skeleton;
	LocalVector<Bone> bones;
	bool update_needed = false;

	bool _find_bounds();
	void _create();
	void _destroy();
	void _update();

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	void set_model(const Ref<PackedScene> &p_model);
	Ref<PackedScene> get_model() const { return model; }

	// Null outside of the scene tree.
	Ref<Mesh> get_mesh() const { return mesh; }
	int get_bone_count() const { return bones.size(); }
	const Transform3D &get_bone_transform(int p_bone) const { return bones[p_bone].transform; }

	virtual AABB get_aabb() const override;
	virtual PackedStringArray get_configuration_warnings() const override;

	~SuperdexSkin3D();
};
