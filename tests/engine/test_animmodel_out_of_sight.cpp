// the parts and the lamps of the instances of the models (model/AnimModel.cpp) which come back into view after a while

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_models.h"

#include "model/AnimModel.h"
#include "scene/scenenode.h"

#include <string>

namespace {

// the instance drawn in a frame of Length at the time
void draw(TAnimModel &Node, double const Time, double const Length = 0.02)
{
	test::clock().frame = Length;
	test::clock().now = Time;
	Node.RaAnimate(Node.m_framestamp + 1);
}

// the time goes by without the instance drawn, up to a frame at the time
void outOfSight(double const Time)
{
	test::clock().frame = 0.02;
	test::clock().now = Time;
}

// what the submodels are given as the instance is drawn in a frame at the time
std::string given(TAnimModel &Node, double const Time)
{
	draw(Node, Time);
	test::takeJournal();
	Node.RaPrepare();
	return test::takeJournal();
}

// the frames up to the time go by without the instance drawn: only the parts with an event at the end are moved on
void unseen(double const From, double const To)
{
	auto time{From};
	while (time < To)
	{
		test::clock().frame = 0.02;
		test::clock().now = time;
		TAnimModel::AnimUpdate(0.02);
		time += 0.02;
	}
}

} // namespace

TEST_CASE("model instance: a barrier closed out of sight is seen closed")
{
	test::clock() = {};
	test::Model model{"barrier", {"arm"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const arm{node.GetContainer("arm")};
	draw(node, 10.0);
	outOfSight(50.0);
	arm->SetRotateAnim({0.f, 0.f, 90.f}, 10.0);
	// halfway, as the snapshot of the simulation tells and as it's drawn
	outOfSight(54.48);
	CHECK(arm->Motion().angles.z == doctest::Approx(44.6f));
	draw(node, 54.48);
	CHECK(arm->RotateAngles().z == doctest::Approx(44.8f));
	// opened again before it's seen, from where it was by then
	outOfSight(56.48);
	arm->SetRotateAnim({0.f, 0.f, 0.f}, 10.0);
	draw(node, 58.46);
	CHECK(arm->RotateAngles().z == doctest::Approx(44.8f));
	draw(node, 100.0);
	CHECK(arm->RotateAngles().z == 0.f);
	CHECK_FALSE(arm->InMovement());
	test::clock() = {};
}

TEST_CASE("model instance: a part in sight moves by the steps of the frames")
{
	test::clock() = {};
	test::Model model{"barrier", {"arm"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const arm{node.GetContainer("arm")};
	draw(node, 1000.0);
	outOfSight(1000.02);
	arm->SetRotateAnim({0.f, 0.f, 90.f}, 10.0);
	auto expected{0.f};
	for (int frame = 1; frame <= 100; ++frame)
	{
		draw(node, 1000.0 + frame * 0.02);
		expected = static_cast<float>(expected + 10.0 * 0.02);
		CHECK(arm->RotateAngles().z == expected);
	}
	test::clock() = {};
}

TEST_CASE("model instance: a lamp switched off out of sight is seen dark")
{
	test::clock() = {};
	auto node{TAnimModel{scene::node_data{}}};
	node.iNumLights = 1;
	node.LightSet(0, 1.f);
	draw(node, 1.0);
	CHECK(node.m_lightopacities[0] == 1.f);
	node.LightSet(0, 0.f);
	draw(node, 1.02);
	// in sight it fades
	CHECK(node.m_lightopacities[0] > 0.9f);
	node.LightSet(0, 1.f);
	draw(node, 5.0);
	node.LightSet(0, 0.f);
	draw(node, 9.0);
	CHECK(node.m_lightopacities[0] == 0.f);
	test::clock() = {};
}

TEST_CASE("model instance: a part brought back to its rest out of sight is drawn at its rest")
{
	for (bool const event : {false, true})
	{
		CAPTURE(event);
		test::clock() = {};
		test::Model model{"barrier", {"arm"}};
		auto node{TAnimModel{scene::node_data{}}};
		node.pModel = &model.model();
		auto const arm{node.GetContainer("arm")};
		arm->EventAssign(event ? test::someEvent() : nullptr);
		arm->SetPose({0.f, 0.f, 90.f}, {}, 1);
		CHECK(given(node, 1.0) == "  arm turned 0 0 90\n");
		outOfSight(10.0);
		arm->SetRotateAnim({0.f, 0.f, 0.f}, 30.0);
		unseen(10.0, 20.0);
		// once, the submodel keeps it from there on
		CHECK(given(node, 20.0) == "  arm turned 0 0 0\n");
		CHECK_FALSE(arm->InMovement());
		CHECK(arm->PoseKinds() == 0);
		CHECK(given(node, 20.02).empty());

		arm->SetPose({}, {0.0, 0.0, 3.0}, 2);
		CHECK(given(node, 21.0) == "  arm moved 0 0 3\n");
		outOfSight(30.0);
		arm->SetTranslateAnim({0.0, 0.0, 0.0}, 1.0);
		unseen(30.0, 40.0);
		// the frame after the one it arrives in ends a shift
		auto const back{given(node, 40.0) + given(node, 40.02)};
		CHECK(back.ends_with("arm moved 0 0 0\n"));
		CHECK(arm->PoseKinds() == 0);
		CHECK(given(node, 40.04).empty());
		TAnimModel::acAnimList.clear();
	}
	test::clock() = {};
}

TEST_CASE("model instance: a part brought back to its rest in one way is still drawn moved in the other")
{
	test::clock() = {};
	test::Model model{"gate", {"wing"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const wing{node.GetContainer("wing")};
	// the submodel is drawn by the kind it's given last: the shift at its rest goes before the rotation
	wing->SetPose({0.f, 0.f, 45.f}, {0.0, 0.0, 2.0}, 3);
	CHECK(given(node, 1.0) == "  wing turned 0 0 45\n  wing moved 0 0 2\n");
	outOfSight(10.0);
	wing->SetTranslateAnim({0.0, 0.0, 0.0}, 1.0);
	draw(node, 30.0);
	CHECK(given(node, 30.02) == "  wing moved 0 0 0\n  wing turned 0 0 45\n");
	CHECK(given(node, 30.04) == "  wing turned 0 0 45\n");
	test::clock() = {};
}

TEST_CASE("model instance: a part put back to its rest by a snapshot is drawn at its rest")
{
	test::clock() = {};
	test::Model model{"barrier", {"arm"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const arm{node.GetContainer("arm")};
	arm->SetPose({0.f, 0.f, 90.f}, {}, 1);
	CHECK(given(node, 1.0) == "  arm turned 0 0 90\n");
	arm->Motion(part_motion{});
	CHECK(given(node, 1.02) == "  arm turned 0 0 0\n");
	CHECK(given(node, 1.04).empty());
	test::clock() = {};
}

TEST_CASE("model instance: the track of a turntable turned out of sight follows it")
{
	test::clock() = {};
	test::Model model{"turntable", {"bridge"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const bridge{node.GetContainer("bridge")};
	draw(node, 10.0);
	outOfSight(20.0);
	bridge->SetRotateAnim({0.f, 0.f, 90.f}, 10.0);
	bridge->SetTranslateAnim({1.0, 2.0, 3.0}, 0.5);
	// on its way, as the snapshot of the simulation tells and as it's drawn once it's seen
	outOfSight(24.0);
	CHECK(bridge->AngleGet() == bridge->Motion().angles.z);
	CHECK(bridge->AngleGet() == doctest::Approx(39.8));
	CHECK(bridge->InMovement());
	CHECK_FALSE(bridge->ArrivedUnseen());
	// there, and locked before anybody looks
	outOfSight(60.0);
	CHECK(bridge->AngleGet() == 90.0);
	CHECK(bridge->TransGet() == glm::dvec3{-1.0, 3.0, 2.0});
	CHECK(bridge->ArrivedUnseen());
	draw(node, 60.02);
	draw(node, 60.04);
	CHECK(bridge->AngleGet() == 90.0);
	CHECK(bridge->TransGet() == glm::dvec3{-1.0, 3.0, 2.0});
	CHECK_FALSE(bridge->InMovement());
	CHECK_FALSE(bridge->ArrivedUnseen());
	test::clock() = {};
}

TEST_CASE("model instance: a part with an event at its end is never taken for one which arrived unseen")
{
	test::clock() = {};
	test::Model model{"barrier", {"arm"}};
	auto node{TAnimModel{scene::node_data{}}};
	node.pModel = &model.model();
	auto const arm{node.GetContainer("arm")};
	arm->EventAssign(test::someEvent());
	outOfSight(10.0);
	arm->SetRotateAnim({0.f, 0.f, 90.f}, 10.0);
	outOfSight(60.0);
	CHECK_FALSE(arm->ArrivedUnseen());
	CHECK(arm->AngleGet() == 0.0);
	TAnimModel::acAnimList.clear();
	test::clock() = {};
}
