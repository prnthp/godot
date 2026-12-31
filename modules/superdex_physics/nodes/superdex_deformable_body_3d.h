/**************************************************************************/
/*  superdex_deformable_body_3d.h                                         */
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

#include "../objects/superdex_deformable_builder.h"
#include "../resources/superdex_model.h"
#include "superdex_deformable_3d.h"

#include "scene/resources/curve.h"

// Creates a single deformable actor on its own, without a prefab.
class SuperdexDeformableBody3D : public SuperdexDeformable3D {
	GDCLASS(SuperdexDeformableBody3D, SuperdexDeformable3D);

	SuperdexSpaceObject::ContactFilter filter;
	real_t friction = 0.5;
	real_t damping = 0.0;
	real_t internal_damping = 0.0;
	real_t contact_margin = 0.005;
	bool affected_by_gravity = true;
	bool self_collision = false;
	PackedInt32Array initial_pins;

	RID space;
	bool created = false;
	bool initial_pins_known = false;
	MeshInstance3D *preview = nullptr;
	bool preview_queued = false;
	// What it's made of, in local coordinates.
	mutable PackedVector3Array rest_points;
	mutable bool rest_points_known = false;

	Ref<SuperdexActorGroup> _create_group(Transform3D &r_transform, real_t &r_scale);
	void _create();
	void _destroy();
	void _update_actor();
	void _update_preview();

protected:
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

	// Returns null if something is missing.
	virtual SuperdexActorGroup::Builder create_builder(const Transform3D &p_transform, real_t p_scale) const { return nullptr; }
	virtual PackedVector3Array create_rest_points() const { return PackedVector3Array(); }
	virtual Ref<Mesh> create_preview() const { return Ref<Mesh>(); }

	void apply_settings(SuperdexDeformableSettings &r_settings) const;
	void shape_changed();
	void settings_changed();

public:
	virtual void update_state(const SuperdexActorGroup::ActorState &p_state) override;

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return filter.layer; }
	void set_collision_mask(uint32_t p_mask);
	uint32_t get_collision_mask() const { return filter.mask; }
	void add_collision_exception_with(Node *p_node);
	void remove_collision_exception_with(Node *p_node);

	void set_friction(real_t p_friction);
	real_t get_friction() const { return friction; }
	void set_damping(real_t p_damping);
	real_t get_damping() const { return damping; }
	void set_internal_damping(real_t p_damping);
	real_t get_internal_damping() const { return internal_damping; }
	void set_contact_margin(real_t p_margin);
	real_t get_contact_margin() const { return contact_margin; }
	void set_affected_by_gravity(bool p_enabled);
	bool is_affected_by_gravity() const { return affected_by_gravity; }
	void set_self_collision_enabled(bool p_enabled);
	bool is_self_collision_enabled() const { return self_collision; }
	void set_initial_pins(const PackedInt32Array &p_points);
	PackedInt32Array get_initial_pins() const { return initial_pins; }

	// These also work before it's simulated.
	virtual PackedVector3Array get_point_positions() const override;

	// Moves it back to its original shape, at the current transform of this node.
	void reset();
};

class SuperdexShell3D : public SuperdexDeformableBody3D {
	GDCLASS(SuperdexShell3D, SuperdexDeformableBody3D);

	Ref<Mesh> mesh;
	Ref<SuperdexModel> model;
	real_t density = 0.3;
	real_t stretch_stiffness = 1000.0;
	real_t poisson_ratio = 0.25;
	real_t bend_stiffness = 0.0001;

protected:
	static void _bind_methods();
	virtual SuperdexActorGroup::Builder create_builder(const Transform3D &p_transform, real_t p_scale) const override;
	virtual PackedVector3Array create_rest_points() const override;
	virtual Ref<Mesh> create_preview() const override;

public:
	void set_mesh(const Ref<Mesh> &p_mesh);
	Ref<Mesh> get_mesh() const { return mesh; }
	void set_model(const Ref<SuperdexModel> &p_model);
	Ref<SuperdexModel> get_model() const { return model; }
	void set_density(real_t p_density);
	real_t get_density() const { return density; }
	void set_stretch_stiffness(real_t p_stiffness);
	real_t get_stretch_stiffness() const { return stretch_stiffness; }
	void set_poisson_ratio(real_t p_ratio);
	real_t get_poisson_ratio() const { return poisson_ratio; }
	void set_bend_stiffness(real_t p_stiffness);
	real_t get_bend_stiffness() const { return bend_stiffness; }

	virtual PackedStringArray get_configuration_warnings() const override;
};

class SuperdexRod3D : public SuperdexDeformableBody3D {
	GDCLASS(SuperdexRod3D, SuperdexDeformableBody3D);

	Ref<Curve3D> curve;
	Ref<Material> material;
	real_t radius = 0.01;
	real_t segment_length = 0.05;
	real_t density = 0.1;
	real_t stretch_stiffness = 1000.0;
	real_t bend_stiffness = 0.001;
	real_t twist_stiffness = 0.001;

	PackedVector3Array _get_path(real_t p_scale) const;

protected:
	static void _bind_methods();
	virtual SuperdexActorGroup::Builder create_builder(const Transform3D &p_transform, real_t p_scale) const override;
	virtual PackedVector3Array create_rest_points() const override;
	virtual Ref<Mesh> create_preview() const override;

public:
	void set_curve(const Ref<Curve3D> &p_curve);
	Ref<Curve3D> get_curve() const { return curve; }
	void set_material(const Ref<Material> &p_material);
	Ref<Material> get_material() const { return material; }
	void set_radius(real_t p_radius);
	real_t get_radius() const { return radius; }
	void set_segment_length(real_t p_length);
	real_t get_segment_length() const { return segment_length; }
	void set_density(real_t p_density);
	real_t get_density() const { return density; }
	void set_stretch_stiffness(real_t p_stiffness);
	real_t get_stretch_stiffness() const { return stretch_stiffness; }
	void set_bend_stiffness(real_t p_stiffness);
	real_t get_bend_stiffness() const { return bend_stiffness; }
	void set_twist_stiffness(real_t p_stiffness);
	real_t get_twist_stiffness() const { return twist_stiffness; }

	virtual PackedStringArray get_configuration_warnings() const override;
};

class SuperdexSoft3D : public SuperdexDeformableBody3D {
	GDCLASS(SuperdexSoft3D, SuperdexDeformableBody3D);

	Ref<SuperdexModel> model;
	Ref<Material> material;
	real_t density = 1000.0;
	real_t youngs_modulus = 100'000.0;
	real_t poisson_ratio = 0.3;

protected:
	static void _bind_methods();
	virtual SuperdexActorGroup::Builder create_builder(const Transform3D &p_transform, real_t p_scale) const override;
	virtual PackedVector3Array create_rest_points() const override;
	virtual Ref<Mesh> create_preview() const override;

public:
	void set_model(const Ref<SuperdexModel> &p_model);
	Ref<SuperdexModel> get_model() const { return model; }
	void set_material(const Ref<Material> &p_material);
	Ref<Material> get_material() const { return material; }
	void set_density(real_t p_density);
	real_t get_density() const { return density; }
	void set_youngs_modulus(real_t p_modulus);
	real_t get_youngs_modulus() const { return youngs_modulus; }
	void set_poisson_ratio(real_t p_ratio);
	real_t get_poisson_ratio() const { return poisson_ratio; }

	virtual PackedStringArray get_configuration_warnings() const override;
};
