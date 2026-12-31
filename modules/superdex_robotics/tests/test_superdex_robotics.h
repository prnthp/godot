/**************************************************************************/
/*  test_superdex_robotics.h                                              */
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

#include "../nodes/superdex_bot_3d.h"
#include "../nodes/superdex_bot_ik_3d.h"
#include "../nodes/superdex_ik_goal_3d.h"

#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/main/scene_tree.h"
#include "scene/main/window.h"
#include "tests/test_macros.h"
#include "tests/test_utils.h"

#ifdef TOOLS_ENABLED
#include "../editor/resource_importer_superdex_scene.h"

#include "modules/superdex_physics/nodes/superdex_prefab_3d.h"
#endif

#include "modules/superdex_physics/nodes/superdex_skin_3d.h"
#include "modules/superdex_physics/tests/superdex_test_world.h"

namespace TestSuperdexRobotics {

using TestSuperdexPhysics::STEP;
using TestSuperdexPhysics::World;

constexpr double MASS = 2.0;
constexpr double LENGTH = 0.5;

// These need Superdex's headers, so they are in a file of their own.
Ref<SuperdexBotSimulation> make_simulation(const Ref<SuperdexBot> &p_bot, SuperdexBotSimulation::Settings p_settings, const SuperdexBotSimulation::Drive &p_drive);
PackedVector3Array get_link_positions(const Ref<SuperdexBot> &p_bot, const PackedFloat64Array &p_pose);
// The links that the bones of a skin belong to, and where each of them puts the skin.
PackedStringArray get_skin_links(const Ref<SuperdexBot> &p_bot, const PackedFloat64Array &p_pose, Vector<Transform3D> &r_transforms);

// An arm with two joints and a weight at the end of each link. Z is the up axis, and it extends along X.
static const char *ARM = R"({
	"name": "arm",
	"joints": [
		{ "name": "mount", "type": "Hard" },
		{ "name": "shoulder", "type": "Revolute", "axis": [0, -1, 0] },
		{ "name": "elbow", "type": "Revolute", "axis": [0, -1, 0], "parentLinkFromJoint": { "translation": [0.5, 0, 0] } }
	],
	"links": [
		{ "name": "base", "mass": 1, "centerOfMass": [0, 0, 0], "momentOfInertia": [0.01, 0, 0, 0.01, 0, 0.01] },
		{ "name": "upper", "parentLink": 0, "mass": 2, "centerOfMass": [0.5, 0, 0], "momentOfInertia": [0.001, 0, 0, 0.001, 0, 0.001] },
		{ "name": "lower", "parentLink": 1, "mass": 2, "centerOfMass": [0.5, 0, 0], "momentOfInertia": [0.001, 0, 0, 0.001, 0, 0.001],
			"sensors": [{ "type": "SENSOR_JOINT_ENCODER", "name": "encoder" }] }
	],
	"defaultPose": [0.2, -0.4]
})";

struct TestFiles {
	String folder;

	explicit TestFiles(const String &p_name) :
			folder(TestUtils::get_temp_path(p_name)) {
		DirAccess::make_dir_recursive_absolute(folder);
	}
	String add(const String &p_path, const String &p_content) const {
		const String path = folder.path_join(p_path);
		DirAccess::make_dir_recursive_absolute(path.get_base_dir());
		const Ref<FileAccess> file = FileAccess::open(path, FileAccess::WRITE);
		file->store_string(p_content);
		return path;
	}
};

static Ref<SuperdexBot> load_arm(const String &p_test) {
	const TestFiles files(p_test);
	Ref<SuperdexBot> bot;
	bot.instantiate();
	CHECK(bot->load_file(files.add("arm.superdex_bot", ARM)) == OK);
	return bot;
}

struct BotWorld : public World {
	Ref<SuperdexBotSimulation> simulation;
	Ref<SuperdexActorGroup> group;

	BotWorld(const Ref<SuperdexBot> &p_bot, const SuperdexBotSimulation::Settings &p_settings, const SuperdexBotSimulation::Drive &p_drive) {
		simulation = make_simulation(p_bot, p_settings, p_drive);
		group = Ref<SuperdexActorGroup>(memnew(SuperdexActorGroup([created = simulation](mochi::Scene *p_scene, SuperdexActorGroup::BuildResult &r_result) mutable {
			return created->create(p_scene, r_result);
		})));
		get_space()->add_object(group);
	}
	~BotWorld() {
		get_space()->remove_object(group);
	}
	PackedFloat64Array get_positions() const { return group->get_state(0).dof_positions; }
};

TEST_CASE("[SuperdexRobotics] Robots can be loaded and put together") {
	const TestFiles files("superdex_bots");
	(void)files.add(".superdex_root", "");
	(void)files.add("arms/arm.superdex_bot", ARM);
	const String path = files.add("combos/long_arm.superdex_bot", R"({
		"name": "long_arm",
		"base": "//arms/arm.superdex_bot",
		"modifications": [{ "AttachLink": {
			"name": "hand", "parentLinkName": "lower",
			"joint": { "name": "wrist", "type": "Prismatic", "axis": [1, 0, 0], "parentLinkFromJoint": { "translation": [0.5, 0, 0] } },
			"link": { "name": "hand", "mass": 1, "centerOfMass": [0, 0, 0], "momentOfInertia": [0.001, 0, 0, 0.001, 0, 0.001],
				"sensors": [{ "type": "SENSOR_LINK_CONTACT_FORCE", "name": "touch", "params": "touch.superdex_sensor" }] }
		} }]
	})");
	(void)files.add("combos/touch.superdex_sensor", R"({ "sampleRateHz": 30.0 })");

	Ref<SuperdexBot> bot;
	bot.instantiate();
	REQUIRE(bot->load_file(path) == OK);
	CHECK(bot->get_bot_name() == "long_arm");
	CHECK(bot->get_link_names() == PackedStringArray({ "base", "upper", "lower", "hand" }));
	CHECK(bot->get_joint_names() == PackedStringArray({ "shoulder", "elbow", "wrist" }));
	CHECK(bot->get_default_pose().size() == 3);
	CHECK(bot->get_default_pose()[0] == doctest::Approx(0.2));
	CHECK(bot->get_source_files().size() == 3);
	// Nothing may depend on where the files were.
	const String json = bot->get("json");
	CHECK_FALSE(json.contains(files.folder));
	CHECK(json.contains("sampleRateHz"));

	const PackedVector3Array positions = get_link_positions(bot, PackedFloat64Array({ Math::PI / 2.0, -Math::PI / 2.0, 0.25 }));
	REQUIRE(positions.size() == 4);
	CHECK(positions[2].is_equal_approx(Vector3(0, 0, 0.5)));
	CHECK(positions[3].is_equal_approx(Vector3(0.75, 0, 0.5)));

	ERR_PRINT_OFF;
	CHECK(bot->load_file(files.folder.path_join("missing.superdex_bot")) != OK);
	CHECK(bot->load_file(files.add("broken.superdex_bot", "{ \"links\": 3 }")) != OK);
	ERR_PRINT_ON;
	CHECK(bot->get_bot_name() == "long_arm");
}

TEST_CASE("[SuperdexRobotics][SceneTree] Skins bend with the links") {
	const TestFiles files("superdex_skins");
	(void)files.add(".superdex_root", "");
	(void)files.add("arm.superdex_bot", ARM);
	(void)files.add("skinned.superdex_bot", R"({
		"name": "skinned",
		"base": "//arm.superdex_bot",
		"modifications": [{ "AttachSkin": { "name": "skin", "skin": { "renderModel": "skin.glb", "renderModelTranslation": [0, 0, 0.1], "renderModelScale": [2, 2, 2] } } }]
	})");
	const String combo = files.add("combo.superdex_bot", R"({
		"name": "combo",
		"base": "//arm.superdex_bot",
		"modifications": [{ "AttachBot": { "name": "hand", "parentLinkName": "lower", "path": "//skinned.superdex_bot", "prefix": "hand_", "joint": { "name": "wrist", "type": "Hard", "parentLinkFromJoint": { "translation": [0.5, 0, 0] } } } }]
	})");

	Ref<SuperdexBot> bot;
	bot.instantiate();
	REQUIRE(bot->load_file(files.folder.path_join("skinned.superdex_bot")) == OK);
	const Transform3D placement(Basis::from_scale(Vector3(2, 2, 2)), Vector3(0, 0, 0.1));
	Vector<Transform3D> transforms;
	CHECK(get_skin_links(bot, PackedFloat64Array({ 0, 0 }), transforms) == PackedStringArray({ "base", "upper", "lower" }));
	for (const Transform3D &transform : transforms) {
		// Undeformed, so all bones agree.
		CHECK(transform.is_equal_approx(placement));
	}
	transforms.clear();
	(void)get_skin_links(bot, PackedFloat64Array({ 0, Math::PI / 2.0 }), transforms);
	REQUIRE(transforms.size() == 3);
	CHECK(transforms[1].is_equal_approx(placement));
	// The elbow is at (0.5, 0, 0) and turns X to Z, so what was at the end of the arm is now above the elbow.
	CHECK(transforms[2].xform(placement.affine_inverse().xform(Vector3(1, 0, 0))).is_equal_approx(Vector3(0.5, 0, 0.5)));

	// As a part of another robot, its bones aren't the first links anymore.
	REQUIRE(bot->load_file(combo) == OK);
	transforms.clear();
	CHECK(get_skin_links(bot, PackedFloat64Array({ 0, 0, 0, 0 }), transforms) == PackedStringArray({ "hand_base", "hand_upper", "hand_lower" }));
	for (const Transform3D &transform : transforms) {
		CHECK(transform.is_equal_approx(transforms[0]));
	}

	SuperdexBot3D *node = memnew(SuperdexBot3D);
	node->set_bot(bot);
	node->create_actor_nodes();
	const TypedArray<Node> skins = node->find_children("*", "SuperdexSkin3D", true, false);
	REQUIRE(skins.size() == 1);
	SuperdexSkin3D *skin = Object::cast_to<SuperdexSkin3D>(skins[0]);

	// One vertex per bone, at the start, middle and end of the arm. Models have Y as the up axis.
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	const PackedVector3Array vertices = { Vector3(0, -0.05, 0), Vector3(0.25, -0.05, 0), Vector3(0.5, -0.05, 0) };
	arrays[Mesh::ARRAY_VERTEX] = vertices;
	arrays[Mesh::ARRAY_BONES] = PackedInt32Array({ 0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0 });
	arrays[Mesh::ARRAY_WEIGHTS] = PackedFloat32Array({ 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0 });
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	MeshInstance3D *instance = memnew(MeshInstance3D);
	instance->set_mesh(mesh);
	Ref<PackedScene> model;
	model.instantiate();
	REQUIRE(model->pack(instance) == OK);
	memdelete(instance);
	skin->set_model(model);

	node->set_position(Vector3(1, 2, 3));
	SceneTree::get_singleton()->get_root()->add_child(node);
	CHECK(skin->get_mesh() == mesh);
	REQUIRE(skin->get_bone_count() == 3);
	const char *links[] = { "hand_base", "hand_upper", "hand_lower" };
	const auto check_vertices = [&]() {
		for (int i = 0; i < 3; i++) {
			// At rest each vertex is this far from the first link of the skinned part, and the joints are at 0, 0 and 0.5.
			const Vector3 within_link = Vector3(i == 2 ? 0.5 : i * 0.5, 0, 0);
			const Vector3 expected = node->get_link(links[i])->get_global_transform().xform(within_link);
			CHECK(skin->get_global_transform().xform(skin->get_bone_transform(i).xform(vertices[i])).is_equal_approx(expected));
		}
	};
	check_vertices();
	node->get_link("hand_lower")->rotate_x(0.5);
	node->get_link("hand_lower")->translate(Vector3(0.1, 0.2, 0.3));
	SceneTree::get_singleton()->process(0.01);
	check_vertices();
	CHECK(skin->get_aabb().grow(0.0001).has_point(skin->get_bone_transform(2).xform(vertices[2])));

	skin->set_model(Ref<PackedScene>());
	CHECK(skin->get_mesh().is_null());
	memdelete(node);
}

TEST_CASE("[SuperdexRobotics] Robots hold their pose and move to their targets") {
	const Ref<SuperdexBot> bot = load_arm("superdex_drive");
	SuperdexBotSimulation::Settings settings;
	SuperdexBotSimulation::Drive drive;

	SUBCASE("Without gravity") {
		settings.gravity = false;
		BotWorld world(bot, settings, drive);
		world.step(30);
		CHECK(world.get_positions()[0] == doctest::Approx(0.2).epsilon(0.0001));
		CHECK(world.get_positions()[1] == doctest::Approx(-0.4).epsilon(0.0001));

		world.simulation->set_targets(PackedFloat64Array({ 1.0, 0.5 }));
		world.step(60);
		CHECK(world.get_positions()[0] == doctest::Approx(1.0).epsilon(0.001));
		CHECK(world.get_positions()[1] == doctest::Approx(0.5).epsilon(0.001));
	}

	SUBCASE("With gravity, joints sag like springs") {
		settings.pose = PackedFloat64Array({ 0.0, 0.0 });
		drive.frequency = 10.0;
		// Superdex's Z axis is up, but the space's gravity points along -Y.
		settings.transform = SuperdexActorGroup3D::get_studio_to_godot();
		BotWorld world(bot, settings, drive);
		world.step(180);
		const double gravity = 9.8;
		const double omega = Math::TAU * drive.frequency;
		const double elbow_inertia = MASS * LENGTH * LENGTH + 0.001;
		const double elbow = -MASS * gravity * LENGTH / (elbow_inertia * omega * omega);
		CHECK(world.get_positions()[1] == doctest::Approx(elbow).epsilon(0.02));
		const double shoulder_inertia = MASS * LENGTH * LENGTH * 5.0 + 0.002;
		const double shoulder = -MASS * gravity * LENGTH * 3.0 / (shoulder_inertia * omega * omega);
		CHECK(world.get_positions()[0] == doctest::Approx(shoulder).epsilon(0.02));
	}

	SUBCASE("Passive joints swing freely") {
		settings.pose = PackedFloat64Array({ 0.0, 0.0 });
		settings.transform = SuperdexActorGroup3D::get_studio_to_godot();
		drive.passive_joints = { "elbow" };
		BotWorld world(bot, settings, drive);
		world.step(20);
		CHECK(Math::abs(world.get_positions()[0]) < 0.3);
		CHECK(world.get_positions()[1] < -0.5);

		// Both do once there's no drive.
		drive.enabled = false;
		world.simulation->set_drive(drive);
		world.step(20);
		CHECK(world.get_positions()[0] < -0.5);
	}

	SUBCASE("The base can move") {
		settings.base_mode = SuperdexBotSimulation::BASE_MODE_FREE;
		BotWorld world(bot, settings, drive);
		world.step(30);
		CHECK(world.group->get_info(0).dof_count == 8);
		CHECK(world.group->get_state(1).transform.origin.y < -1.0);
		// The rest still holds its pose, since everything falls together.
		CHECK(world.get_positions()[6] == doctest::Approx(0.2).epsilon(0.01));
	}
}

TEST_CASE("[SuperdexRobotics] Sensors") {
	const Ref<SuperdexBot> bot = load_arm("superdex_sensors");
	SuperdexBotSimulation::Settings settings;
	settings.gravity = false;
	SuperdexBotSimulation::SensorSettings encoder;
	encoder.name = "elbow_only";
	encoder.type = "SENSOR_JOINT_ENCODER";
	encoder.link = "base";
	encoder.params = R"({ "joints": ["elbow"], "offset": [1.0] })";
	settings.sensors.push_back(encoder);
	BotWorld world(bot, settings, SuperdexBotSimulation::Drive());
	world.simulation->set_targets(PackedFloat64Array({ 1.0, 0.5 }));
	world.step(5);

	const Vector<SuperdexBotSimulation::Sensor> sensors = world.simulation->get_sensors();
	REQUIRE(sensors.size() == 2);
	const SuperdexActorGroup::ActorState state = world.group->get_state(0);
	CHECK(sensors[0].name == "base/elbow_only");
	CHECK(sensors[0].shape == PackedInt32Array({ 2, 1 }));
	REQUIRE(sensors[0].values.size() == 2);
	CHECK(sensors[0].values[0] == doctest::Approx(state.dof_positions[1] + 1.0));
	CHECK(sensors[1].name == "lower/encoder");
	REQUIRE(sensors[1].values.size() == 4);
	CHECK(sensors[1].values[0] == doctest::Approx(state.dof_positions[0]));
	CHECK(sensors[1].values[2] == doctest::Approx(state.dof_velocities[0]));
	CHECK(state.dof_velocities[0] > 0.1);
}

TEST_CASE("[SuperdexRobotics] Controllers") {
	const Ref<SuperdexBot> bot = load_arm("superdex_controllers");
	SuperdexBotSimulation::Settings settings;
	settings.gravity = false;
	SuperdexBotSimulation::Controller controller;
	controller.name = "test";

	SUBCASE("Joint space") {
		controller.type = "BASIC_JSC_PD";
		controller.params = R"({ "Kp": [100.0, 20.0], "Kd": [15.0, 3.0], "saturation": [-1.0, -1.0], "deadband": [0.0, 0.0] })";
		settings.controllers.push_back(controller);
		BotWorld world(bot, settings, SuperdexBotSimulation::Drive());
		world.step(30);
		CHECK(world.get_positions()[0] == doctest::Approx(0.2).epsilon(0.001));
		// It replaces the drive, so the targets of that don't matter.
		world.simulation->set_targets(PackedFloat64Array({ -1.0, -1.0 }));
		world.simulation->set_controller_input("test", PackedFloat64Array({ 0.8, 0.3 }));
		world.step(180);
		CHECK(world.get_positions()[0] == doctest::Approx(0.8).epsilon(0.01));
		CHECK(world.get_positions()[1] == doctest::Approx(0.3).epsilon(0.01));
	}

	SUBCASE("Joint space with a free base") {
		settings.base_mode = SuperdexBotSimulation::BASE_MODE_FREE;
		controller.type = "BASIC_JSC_PD";
		controller.params = R"({ "Kp": [0, 0, 0, 0, 0, 0, 5.0, 2.0], "Kd": [0, 0, 0, 0, 0, 0, 0.5, 0.2], "saturation": [-1, -1, -1, -1, -1, -1, -1, -1], "deadband": [0, 0, 0, 0, 0, 0, 0, 0] })";
		settings.controllers.push_back(controller);
		BotWorld world(bot, settings, SuperdexBotSimulation::Drive());
		// There are no values for the base.
		world.simulation->set_controller_input("test", PackedFloat64Array({ 0.8, 0.3 }));
		world.step(300);
		REQUIRE(world.get_positions().size() == 8);
		CHECK(world.get_positions()[6] == doctest::Approx(0.8).epsilon(0.02));
		CHECK(world.get_positions()[7] == doctest::Approx(0.3).epsilon(0.02));

		world.simulation->set_controller_input("test", PackedFloat64Array({ 0.0 }));
		ERR_PRINT_OFF;
		world.step();
		ERR_PRINT_ON;
		CHECK(world.get_positions()[6] == doctest::Approx(0.8).epsilon(0.02));
	}

	SUBCASE("Task space") {
		settings.pose = PackedFloat64Array({ 0.8, -1.6 });
		// Moved and turned, to check that the target is global.
		settings.transform = Transform3D(Basis(Vector3(0, 0, 1), 1.0), Vector3(1, 2, 3));
		controller.type = "BASIC_OSC_PD";
		controller.params = R"({ "Kp_p": 400.0, "Kd_p": 60.0, "Kp_r": 0.0, "Kd_r": 0.0, "EELinkFromEE": { "translation": [0.5, 0, 0] }, "bApplyMaxErrorMagnitudeNormalization": false })";
		controller.init_args = R"({ "baseLinkName": "base", "eeLinkName": "lower" })";
		settings.controllers.push_back(controller);
		BotWorld world(bot, settings, SuperdexBotSimulation::Drive());
		const Transform3D target = settings.transform * Transform3D(Basis(), Vector3(0.6, 0.0, 0.3));
		world.simulation->set_controller_pose("test", target);
		world.step(300);
		const Vector3 tip = world.group->get_state(3).transform.xform(Vector3(0.5, 0, 0));
		CHECK(tip.distance_to(target.origin) < 0.002);
	}
}

TEST_CASE("[SuperdexRobotics] Forces on links") {
	const Ref<SuperdexBot> bot = load_arm("superdex_link_forces");
	SuperdexBotSimulation::Settings settings;
	settings.gravity = false;
	const double stiffness[2] = { 100.0, 20.0 };
	SuperdexBotSimulation::Controller controller;
	controller.name = "test";
	controller.type = "BASIC_JSC_PD";
	controller.params = R"({ "Kp": [100.0, 20.0], "Kd": [15.0, 3.0], "saturation": [-1.0, -1.0], "deadband": [0.0, 0.0] })";
	settings.controllers.push_back(controller);
	BotWorld world(bot, settings, SuperdexBotSimulation::Drive());
	world.step(2);

	// The controller's springs give way until they balance the force. Links are listed after the articulation.
	const Vector3 force(1.0, 0.5, -3.0);
	const Vector3 local_point(0.3, 0.0, 0.1);
	const Vector3 torque(0.2, -0.4, 0.1);
	for (int i = 0; i < 240; i++) {
		world.group->apply_force(3, force, world.group->get_state(3).transform.basis.xform(local_point));
		world.group->apply_torque(3, torque);
		world.step();
	}
	const PackedFloat64Array start = { 0.2, -0.4 };
	const Vector3 point = world.group->get_state(3).transform.xform(local_point);
	for (int i = 0; i < 2; i++) {
		const Vector3 arm = point - world.group->get_state(2 + i).transform.origin;
		const double expected = Vector3(0, -1, 0).dot(arm.cross(force) + torque) / stiffness[i];
		CHECK(Math::abs(expected) > 0.005);
		CHECK(world.get_positions()[i] - start[i] == doctest::Approx(expected).epsilon(0.01));
	}

	// It only acts for as long as it's applied.
	world.step(240);
	CHECK(world.get_positions()[0] == doctest::Approx(0.2).epsilon(0.001));
	CHECK(world.get_positions()[1] == doctest::Approx(-0.4).epsilon(0.001));

	world.group->apply_impulse(3, Vector3(0, 0, 0.5), Vector3());
	world.step();
	CHECK(world.group->get_state(0).dof_velocities[0] > 0.01);
}

// Where the end of the arm is, along X and Z.
static Vector2 get_arm_tip(const PackedFloat64Array &p_pose, double p_scale = 1.0) {
	return (Vector2::from_angle(p_pose[0]) + Vector2::from_angle(p_pose[0] + p_pose[1])) * LENGTH * p_scale;
}

TEST_CASE("[SuperdexRobotics] Inverse kinematics") {
	const Ref<SuperdexBot> bot = load_arm("superdex_ik");
	World world;
	SuperdexBotIKSolver::Limits limits;
	limits.position_tolerance = 0.001;
	limits.rotation_tolerance = 0.001;
	SuperdexBotIKSolver::Goal goal;
	goal.link = "lower";
	goal.offset.origin = Vector3(LENGTH, 0, 0);
	goal.position_stiffness = 100.0;

	SUBCASE("Position") {
		for (double scale : { 1.0, 2.0 }) {
			const Ref<SuperdexBotIKSolver> solver = memnew(SuperdexBotIKSolver(bot, scale));
			REQUIRE(solver->is_valid());
			goal.offset.origin = Vector3(LENGTH * scale, 0, 0);
			PackedFloat64Array pose = bot->get_default_pose();
			for (const Vector2 &target : { Vector2(0.6, 0.3), Vector2(0.3, 0.7), Vector2(0.5, -0.2) }) {
				goal.target.origin = Vector3(target.x, 0, target.y) * scale;
				CHECK(solver->solve({ goal }, limits, pose));
				CHECK(get_arm_tip(pose, scale).distance_to(target * scale) < 0.002);
			}
			// Too far away, so it points there.
			goal.target.origin = Vector3(0, 0, 3.0 * scale);
			for (int i = 0; i < 20; i++) {
				CHECK_FALSE(solver->solve({ goal }, limits, pose));
			}
			CHECK(get_arm_tip(pose, scale).distance_to(Vector2(0, 2.0 * LENGTH * scale)) < 0.05 * scale);
		}
	}

	SUBCASE("Rotation, and joints that don't matter") {
		const Ref<SuperdexBotIKSolver> solver = memnew(SuperdexBotIKSolver(bot, 1.0));
		PackedFloat64Array pose({ 0.1, 0.7 });
		goal.link = "upper";
		goal.offset = Transform3D();
		goal.position_stiffness = 0.0;
		goal.rotation_stiffness = 1.0;
		goal.target.basis = Basis(Vector3(0, -1, 0), 0.9);
		CHECK(solver->solve({ goal }, limits, pose));
		CHECK(pose[0] == doctest::Approx(0.9).epsilon(0.005));
		CHECK(pose[1] == 0.7);

		// Goals don't stay when they are gone.
		goal.link = "lower";
		goal.target.basis = Basis(Vector3(0, -1, 0), 0.2);
		CHECK(solver->solve({ goal }, limits, pose));
		CHECK(pose[0] + pose[1] == doctest::Approx(0.2).epsilon(0.01));
		const PackedFloat64Array before = pose;
		CHECK(solver->solve({}, limits, pose));
		CHECK(pose == before);
	}
}

TEST_CASE("[SuperdexRobotics][SceneTree] Robot nodes match the robot") {
	const Ref<SuperdexBot> bot = load_arm("superdex_bot_nodes");
	SuperdexBot3D *node = memnew(SuperdexBot3D);
	node->set_bot(bot);
	node->create_actor_nodes();
	SceneTree::get_singleton()->get_root()->add_child(node);

	CHECK(node->get_joint_count() == 2);
	CHECK(node->get_joint_names() == PackedStringArray({ "shoulder", "elbow" }));
	const SuperdexActor3D *lower = node->get_link("lower");
	REQUIRE(lower != nullptr);
	CHECK(lower->get_global_position().is_equal_approx(Vector3(0.5 * Math::cos(0.2), 0.5 * Math::sin(0.2), 0)));
	CHECK(node->get_link("missing") == nullptr);

	CHECK(node->get_target_position("elbow") == doctest::Approx(-0.4));
	node->set_target_position("elbow", 0.7);
	CHECK(node->get_target_positions()[1] == doctest::Approx(0.7));
	CHECK(node->get_target_position("shoulder") == doctest::Approx(0.2));
	ERR_PRINT_OFF;
	node->set_target_position("wrist", 1.0);
	node->set_target_positions(PackedFloat64Array({ 1.0 }));
	ERR_PRINT_ON;
	CHECK(node->get_target_position("elbow") == doctest::Approx(0.7));
	memdelete(node);
}

#ifdef TOOLS_ENABLED
TEST_CASE("[SuperdexRobotics][SceneTree] Scenes from SuperDex Studio") {
	const TestFiles files("superdex_robot_scenes");
	(void)files.add(".superdex_root", "");
	(void)files.add("arm.superdex_bot", ARM);
	const String surroundings = R"({ "scene": { "gravity": %s }, "actors": { "rigid": [{ "name": "table", "isStatic": true, "translation": [0, 0, 1], "colliderType": "Plane", "shape": "plane.mochi.json" }] } })";
	(void)files.add("plane.mochi.json", R"({ "triangle_mesh": { "coordinates": [-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0], "connectivity": [0, 1, 2, 0, 2, 3] } })");
	(void)files.add("pd.superdex_controller", R"({ "Kp": [1.0, 2.0], "Kd": [0.1, 0.2] })");
	const String path = files.add("lab.superdex_scene", R"({
		"scene": { "baseScene": "surroundings.mochi_scene", "spawnablePrefabs": [{ "name": "cube", "path": "cube.superdex_prefab" }] },
		"bots": [
			{ "name": "first", "path": "//arm.superdex_bot", "initialPose": [0.3, 0.1], "hasGravity": false,
				"parentFromBot": { "translation": [1, 2, 3] },
				"controllers": [
					{ "type": "BASIC_JSC_PD", "name": "pd", "params": "pd.superdex_controller" },
					{ "type": "SOMETHING_ELSE", "name": "unknown" }
				] },
			{ "name": "alternative", "path": "//arm.superdex_bot", "parentFromBot": { "translation": [5, 0, 0] } },
			{ "name": "same_place", "path": "//arm.superdex_bot", "parentFromBot": { "translation": [1, 2, 3] } },
			{ "name": "second", "path": "//arm.superdex_bot", "parentFromBot": { "translation": [-1, 0, 0] } }
		],
		"slots": [{ "name": "left", "controlledBots": ["first", "alternative"] }, { "name": "right", "controlledBots": ["second"] }]
	})");

	for (bool y_up : { false, true }) {
		(void)files.add("surroundings.mochi_scene", surroundings.replace("%s", y_up ? "[0, -9.8, 0]" : "[0, 0, -9.8]"));
		PackedStringArray used;
		ERR_PRINT_OFF;
		Node3D *scene = ResourceImporterSuperdexScene::load_scene(path, false, true, used);
		ERR_PRINT_ON;
		REQUIRE(scene != nullptr);
		SceneTree::get_singleton()->get_root()->add_child(scene);
		CHECK(scene->get_child_count() == 3);
		const SuperdexPrefab3D *prefab = Object::cast_to<SuperdexPrefab3D>(scene->get_node_or_null(NodePath("Surroundings")));
		const SuperdexBot3D *first = Object::cast_to<SuperdexBot3D>(scene->get_node_or_null(NodePath("first")));
		const SuperdexBot3D *second = Object::cast_to<SuperdexBot3D>(scene->get_node_or_null(NodePath("second")));
		REQUIRE((prefab != nullptr && first != nullptr && second != nullptr));

		CHECK(first->get_link("base")->get_global_position().is_equal_approx(y_up ? Vector3(1, 2, 3) : Vector3(1, 3, -2)));
		CHECK(second->get_link("base")->get_global_position().is_equal_approx(Vector3(-1, 0, 0)));
		const Node3D *table = Object::cast_to<Node3D>(prefab->get_child(0));
		REQUIRE(table != nullptr);
		CHECK(table->get_global_position().is_equal_approx(y_up ? Vector3(0, 0, 1) : Vector3(0, 1, 0)));

		CHECK(first->get_initial_pose().size() == 2);
		CHECK_FALSE(first->is_gravity_enabled());
		CHECK(second->is_gravity_enabled());
		REQUIRE(first->get_controllers().size() == 1);
		const Ref<SuperdexBotController> controller = first->get_controllers()[0];
		CHECK(controller->get_controller_name() == "pd");
		CHECK((double)((Array)controller->get_parameters()["Kp"])[1] == 2.0);
		CHECK(((Dictionary)scene->get_meta("spawnable_prefabs")).has("cube"));
		int controller_files = 0;
		for (const String &file : used) {
			controller_files += file.ends_with("pd.superdex_controller");
		}
		CHECK(controller_files == 1);
		memdelete(scene);

		ERR_PRINT_OFF;
		scene = ResourceImporterSuperdexScene::load_scene(path, true, true, used);
		ERR_PRINT_ON;
		REQUIRE(scene != nullptr);
		CHECK(scene->get_child_count() == 5);
		memdelete(scene);
	}
}
#endif // TOOLS_ENABLED

} // namespace TestSuperdexRobotics
