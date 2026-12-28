// the instances of the models of a scenery (model/AnimModel.cpp): their parts moved by the events, their lamps, what they're read from
// and written to, kept as they were before these functions were split

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_models.h"
#include "fake_renderer.h"
#include "kept_text.h"

#include "model/AnimModel.h"
#include "scene/scenenode.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

#include <array>
#include <cmath>
#include <format>
#include <iomanip>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

std::string text(glm::dvec3 const &Vector)
{
	return std::format("{} {} {}", test::number(Vector.x), test::number(Vector.y), test::number(Vector.z));
}

std::string text(std::array<float, iMaxNumLights> const &Values)
{
	std::string line;
	for (auto const value : Values)
	{
		line += " " + test::number(value);
	}
	return line;
}

std::string text(TAnimContainer const &Part)
{
	return std::format("  = turned {} moved {} kinds {} going on {}\n", text(Part.RotateAngles()), text(Part.Translation()), Part.PoseKinds(), Part.InMovement());
}

TAnimModel instance()
{
	return TAnimModel{scene::node_data{}};
}

std::vector<std::string> const lamps{"Light_On00", "Light_Off00", "Light_On01", "Light_Off01", "Light_On02", "Light_Off03", "Light_On04", "Light_Off04"};

// the frames of a move of a part, till it's over or for as many as Frames
struct Move
{
	glm::vec3 from;
	glm::vec3 to;
	double speed;
};

std::string moved(TAnimContainer &Part, int const Frames)
{
	std::string text;
	for (int frame = 0; frame < Frames; ++frame)
	{
		Part.UpdateModel();
		text += test::takeJournal() + ::text(Part);
	}
	Part.PrepareModel();
	return text + test::takeJournal();
}

std::string turned(Move const &Move, bool const Event, int const Frames)
{
	test::Model model{"gate", {"arm"}};
	auto node{instance()};
	node.pModel = &model.model();
	auto const part{node.GetContainer("arm")};
	part->SetPose(Move.from, {}, 1);
	part->EventAssign(Event ? test::someEvent() : nullptr);
	part->SetRotateAnim(Move.to, Move.speed);
	test::takeJournal();
	auto const text{std::format("turned from {} to {} at {}\n{}", ::text(Move.from), ::text(Move.to), test::number(Move.speed), moved(*part, Frames))};
	TAnimModel::acAnimList.clear();
	return text;
}

std::string shifted(Move const &Move, bool const Event, int const Frames)
{
	test::Model model{"gate", {"arm"}};
	auto node{instance()};
	node.pModel = &model.model();
	auto const part{node.GetContainer("arm")};
	part->SetPose({}, Move.from, 2);
	part->EventAssign(Event ? test::someEvent() : nullptr);
	part->SetTranslateAnim(Move.to, Move.speed);
	test::takeJournal();
	auto const text{std::format("moved from {} to {} at {}\n{}", ::text(Move.from), ::text(Move.to), test::number(Move.speed), moved(*part, Frames))};
	TAnimModel::acAnimList.clear();
	return text;
}

// a model of two lamps which take turns, dark, as the signal of a level crossing at the place
void makeCrossingSignal(TAnimModel &Node, glm::dvec3 const &Place)
{
	Node.location(Place);
	Node.iNumLights = 2;
}

// the lamps in a frame drawn at the time of the simulation
void drawnAt(TAnimModel &Node, double const Time)
{
	test::clock().frame = Time - test::clock().now;
	test::clock().now = Time;
	Node.RaAnimate(Node.m_framestamp + 1);
}

// the lamps taken through frames of uneven length
std::string animated(TAnimModel &Node, int const Frames)
{
	std::string text;
	test::clock() = {};
	for (int frame = 1; frame <= Frames; ++frame)
	{
		test::clock().frame = 0.0307 * (1 + frame % 3);
		test::clock().drawn = 0.0211 * (1 + frame % 2);
		test::clock().now += test::clock().frame;
		test::clock().drawnnow += test::clock().drawn;
		Node.RaAnimate(Node.m_framestamp + 1);
		text += std::format("  lit{}\n", ::text(Node.m_lightopacities));
	}
	return std::format("{}  timers{}\n", text, ::text(Node.m_lighttimers));
}

std::string loaded(std::string const &Definition, bool const Terrain = false)
{
	auto node{instance()};
	test::takeJournal();
	cParser parser{Definition};
	auto const result{node.Load(&parser, Terrain)};
	auto text{std::format("{}\n{}", Definition, test::takeJournal())};
	text += std::format("  = {} lights {}{} angles {} scale {} transition {} skin \"{}\" text \"{}\" instanced {}\n", result, node.iNumLights, ::text(node.lsLights), ::text(node.vAngle), ::text(node.m_scale),
	                    node.transition(), node.m_skintoken, node.asText, node.m_instanceable);
	for (int i = 0; i < node.iNumLights; ++i)
	{
		text += std::format("  colour {}\n", ::text(node.m_lightcolors[i]));
	}
	std::string rest;
	for (auto token{parser.getToken<std::string>()}; false == token.empty(); token = parser.getToken<std::string>())
	{
		rest += " " + token;
	}
	return std::format("{}  left{}\n", text, rest);
}

std::string exported(TAnimModel const &Node)
{
	std::ostringstream output;
	Node.export_as_text_(output);
	// the stream goes on with the format it's left in
	output << 1.5 << ' ' << std::setw(4) << 26 << '\n'; // NOSONAR(cpp:S6495) the format the stream is left in is what the line shows
	return output.str();
}

} // namespace

TEST_CASE("model instance: a part turned")
{
	test::clock() = {0.04, 0.04, 0.0};
	std::string text;
	for (auto const event : {true, false})
	{
		text += turned({{0.f, 0.f, 0.f}, {0.f, 90.f, 0.f}, 900.0}, event, 5);
		text += turned({{10.f, -20.f, 30.f}, {-15.f, 25.f, 30.f}, 300.0}, event, 6);
		text += turned({{10.f, 5.f, -5.f}, {0.f, 0.f, 0.f}, 100.0}, event, 5);
		text += turned({{350.f, -350.f, 0.f}, {725.f, -400.f, 10.f}, 500.0}, event, 9);
		text += turned({{350.f, -350.f, 0.f}, {725.f, -725.f, 1080.f}, -9000.0}, event, 5);
		text += turned({{0.f, 0.f, 0.f}, {720.f, 0.f, -720.f}, 1e6}, event, 3);
		text += turned({{-350.f, 350.f, 350.f}, {-725.f, 725.f, 400.f}, 500.0}, event, 6);
		text += turned({{1.f, 2.f, 3.f}, {4.f, 5.f, 6.f}, 0.0}, event, 2);
	}
	test::checkKept("model_turned", text);
}

TEST_CASE("model instance: a part moved")
{
	test::clock() = {0.04, 0.04, 0.0};
	std::string text;
	for (auto const event : {true, false})
	{
		text += shifted({{0.f, 0.f, 0.f}, {0.f, 1.f, 0.5f}, 9.0}, event, 6);
		text += shifted({{1.f, 2.f, -1.f}, {0.f, 0.f, 0.f}, 20.0}, event, 6);
		text += shifted({{1.f, 2.f, 3.f}, {1.005f, 2.f, 3.f}, 1.0}, event, 2);
		text += shifted({{0.f, 0.f, 0.f}, {0.004f, 0.f, 0.f}, 1.0}, event, 2);
		text += shifted({{0.f, 0.f, 0.f}, {4.f, 0.f, 3.f}, -2.0}, event, 3);
	}
	test::checkKept("model_moved", text);
}

TEST_CASE("model instance: a part without its submodel stays")
{
	TAnimContainer part;
	part.SetPose({1.f, 2.f, 3.f}, {}, 1);
	part.SetRotateAnim({9.f, 9.f, 9.f}, 100.0);
	part.UpdateModel();
	CHECK(part.RotateAngles() == glm::vec3{1.f, 2.f, 3.f});
	CHECK(part.InMovement());
}

TEST_CASE("model instance: parts moved at random")
{
	std::mt19937 random{20261222}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	auto const angle{[&random] { return static_cast<float>(static_cast<int>(random() % 1601) - 800) / 2.f; }};
	auto const shift{[&random] { return static_cast<float>(static_cast<int>(random() % 401) - 200) / 64.f; }};
	std::string text;
	for (auto run{test::runs(12, 20000)}; run > 0; --run)
	{
		test::clock().frame = 0.01 + 0.001 * static_cast<double>(random() % 90);
		Move turn{};
		Move move{};
		for (auto const axis : {0, 1, 2})
		{
			turn.from[axis] = angle();
			turn.to[axis] = random() % 4 == 0 ? 0.f : angle();
			move.from[axis] = shift();
			move.to[axis] = random() % 3 == 0 ? 0.f : shift();
		}
		turn.speed = 30.0 + static_cast<double>(random() % 6000);
		turn.speed *= random() % 4 == 0 ? -1.0 : 1.0;
		move.speed = 0.3 + static_cast<double>(random() % 400) / 16.0;
		bool const event{random() % 2 == 0};
		text += turned(turn, event, 6);
		text += shifted(move, event, 6);
	}
	test::checkKept("model_random_moves", text);
}

TEST_CASE("model instance: the lamps blink and fade")
{
	std::string text;
	for (auto const editor : {false, true})
	{
		Global.editor_open = editor;
		for (auto const transition : {true, false})
		{
			// every mode with no fraction, a small one, and a fraction either way
			for (auto const &states : {std::array<float, iMaxNumLights>{0.f, 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 0.f}, std::array<float, iMaxNumLights>{0.2f, 1.25f, 2.7f, 3.4f, 4.4f, 5.3f, 0.005f, 1.004f},
			                           std::array<float, iMaxNumLights>{-0.2f, -1.25f, -2.7f, -3.4f, -4.4f, -5.3f, -2.f, -1.f}})
			{
				auto node{instance()};
				node.iNumLights = iMaxNumLights;
				node.lsLights = states;
				node.m_transition = transition;
				text += std::format("editor {} transition {}{}\n{}", editor, transition, ::text(states), animated(node, 24));
			}
		}
	}
	Global.editor_open = false;
	test::checkKept("model_lamps_blink", text);
}

TEST_CASE("model instance: lamps switched on together blink together, whichever of the models was in sight")
{
	test::clock() = {};
	auto seen{instance()};
	auto unseen{instance()};
	makeCrossingSignal(seen, {10.0, 0.0, 20.0});
	makeCrossingSignal(unseen, {17.0, 0.0, -31.0});
	drawnAt(seen, 1.0);
	auto const switched{[&seen, &unseen](float const First, float const Second) {
		for (auto *signal : {&seen, &unseen})
		{
			signal->LightSet(0, First);
			signal->LightSet(1, Second);
		}
	}};
	// a second time too, after they were dark with one of them out of sight
	for (auto const start : {40.0, 91.3})
	{
		test::clock().now = start;
		switched(1.35f, -1.35f);
		for (auto const time : {0.1, 0.25, 0.4, 3.9})
		{
			drawnAt(seen, start + time);
		}
		for (auto const time : {4.05, 4.2, 4.45, 4.6, 4.95})
		{
			CAPTURE(time);
			drawnAt(seen, start + time);
			drawnAt(unseen, start + time);
			for (std::size_t lamp{0}; lamp < 2; ++lamp)
			{
				CHECK(seen.m_lighttimers[lamp] == doctest::Approx(time - 4.0).epsilon(0.001));
				CHECK(unseen.m_lighttimers[lamp] == doctest::Approx(seen.m_lighttimers[lamp]).epsilon(0.001));
			}
		}
		switched(0.f, 0.f);
		drawnAt(seen, start + 6.7);
	}
}

TEST_CASE("model instance: lamps blinking since the scenery was loaded start apart, those of one model as they are to each other")
{
	auto const timers{[](glm::dvec3 const &Place, bool const Again) {
		test::clock() = {};
		auto node{instance()};
		makeCrossingSignal(node, Place);
		node.lsLights = {2.f, -2.f};
		if (Again)
		{
			// an event setting what the lamps do already changes nothing
			node.LightSet(0, 2.f);
		}
		drawnAt(node, 0.5);
		CHECK(node.m_lighttimers[0] == node.m_lighttimers[1]);
		CHECK(node.m_lighttimers[0] >= 0.f);
		CHECK(node.m_lighttimers[0] < 1.f);
		return node.m_lighttimers[0];
	}};
	auto const first{timers({100.0, 0.0, 50.0}, false)};
	CHECK(timers({100.0, 0.0, 50.0}, false) == first);
	CHECK(timers({100.0, 0.0, 50.0}, true) == first);
	CHECK(std::abs(timers({104.5, 0.0, 50.0}, false) - first) > 0.05f);
	CHECK(std::abs(timers({100.0, 0.0, 1050.0}, false) - first) > 0.05f);
}

TEST_CASE("model instance: the lamps of a frame drawn already stay, and the parts with an event wait for the events")
{
	test::Model model{"gate", {"arm", "leg"}};
	auto node{instance()};
	node.pModel = &model.model();
	node.iNumLights = 1;
	node.lsLights[0] = 1.f;
	node.m_lightopacities[0] = 0.f;
	auto const arm{node.GetContainer("arm")};
	auto const leg{node.GetContainer("leg")};
	leg->EventAssign(test::someEvent());
	arm->SetRotateAnim({90.f, 0.f, 0.f}, 1000.0);
	leg->SetRotateAnim({90.f, 0.f, 0.f}, 1000.0);
	test::clock().frame = 0.01;
	node.RaAnimate(0);
	CHECK(node.m_lightopacities[0] == 0.f);
	CHECK(arm->RotateAngles().x == 0.f);
	node.RaAnimate(1);
	CHECK(node.m_lightopacities[0] == 1.f);
	CHECK(arm->RotateAngles().x == doctest::Approx(10.f));
	CHECK(leg->RotateAngles().x == 0.f);
	TAnimModel::acAnimList.clear();
	test::takeJournal();
}

TEST_CASE("model instance: a lamp of a number outside of the lights is neither set nor read")
{
	test::Model model{"lamps", lamps};
	auto node{instance()};
	node.pModel = &model.model();
	node.iNumLights = iMaxNumLights;
	node.lsLights.fill(1.f);
	auto const before{node.lsLights};
	auto const angles{node.vAngle};
	for (auto const number : {-1, -20, iMaxNumLights, iMaxNumLights + 20})
	{
		CAPTURE(number);
		node.LightSet(number, 3.f);
		CHECK(node.lsLights == before);
		CHECK(node.vAngle == angles);
		CHECK_FALSE(node.LightGet(number).has_value());
	}
	node.LightSet(iMaxNumLights - 1, 3.f);
	CHECK(node.lsLights.back() == 3.f);
	node.LightSet(0, 2.f);
	CHECK(node.lsLights.front() == 2.f);
}

TEST_CASE("model instance: a lamp lit when it gets dark is drawn whole, with its parts, whatever faded it before")
{
	test::Model model{"lamp", {"Light_On00", "Light_Off00"}};
	auto node{instance()};
	cParser parser{"lamp none lights endmodel"};
	node.Load(&parser);
	auto const *lit{model.part("Light_On00")};
	auto const *dark{model.part("Light_Off00")};
	auto const luminance{Global.fLuminance};
	auto const overcast{Global.Overcast};
	simulation::Time.data() = {};
	simulation::Time.data().wHour = 22;
	Global.Overcast = 0.f;
	for (auto const mode : {3.f, 4.f}) // by the light outside, and the same but off late at night
	{
		CAPTURE(mode);
		node.lsLights[0] = mode;
		// switched off before, all the way: nothing moves the opacity in these modes
		node.m_lightopacities[0] = 0.f;
		// another instance of the model left its own light half faded
		model.part("Light_On00")->fVisible = 0.5f;
		model.part("Light_Off00")->fVisible = 0.5f;
		Global.fLuminance = 0.1f;
		test::takeJournal();
		node.RaPrepare();
		CHECK(lit->iVisible);
		CHECK(lit->fVisible == 1.f);
		CHECK_FALSE(dark->iVisible);
		CHECK(contains(test::takeJournal(), "Light_On00 at level 1 children true"));
		// and the dark part by day
		Global.fLuminance = 0.9f;
		node.RaPrepare();
		CHECK_FALSE(lit->iVisible);
		CHECK(dark->iVisible);
		CHECK(dark->fVisible == 1.f);
		CHECK(contains(test::takeJournal(), "Light_Off00 at level 1 children true"));
	}
	Global.fLuminance = luminance;
	Global.Overcast = overcast;
	simulation::Time.data() = {};
}

TEST_CASE("model instance: the lamps at random")
{
	std::mt19937 random{20261223}; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
	std::string text;
	for (auto run{test::runs(6, 6000)}; run > 0; --run)
	{
		auto node{instance()};
		node.iNumLights = static_cast<int>(random() % (iMaxNumLights + 1));
		node.fOnTime = 0.1f + static_cast<float>(random() % 100) / 90.f;
		node.fOffTime = 0.1f + static_cast<float>(random() % 100) / 90.f;
		node.m_transition = random() % 3 != 0;
		for (auto &state : node.lsLights)
		{
			state = static_cast<float>(random() % 560) / 97.f;
			state *= random() % 3 == 0 ? -1.f : 1.f;
		}
		text += std::format("run{}\n{}", ::text(node.lsLights), animated(node, 20));
	}
	test::checkKept("model_random_lamps", text);
}

TEST_CASE("model instance: the submodels prepared for the drawing")
{
	std::string text;
	auto parts{lamps};
	parts.insert(parts.end(), {"winter_variant", "summer_variant", "arm"});
	simulation::Time.data() = {};
	auto const luminance{Global.fLuminance};
	auto const overcast{Global.Overcast};
	for (auto const hour : std::array<WORD, 5>{0, 1, 4, 5, 22})
	{
		simulation::Time.data().wHour = hour;
		for (auto const &[light, clouds] : {std::pair{0.1f, 0.f}, std::pair{0.6f, 0.5f}, std::pair{0.9f, 1.65f}})
		{
			Global.fLuminance = light;
			Global.Overcast = clouds;
			for (auto const &states : {std::array<float, iMaxNumLights>{0.f, 1.f, 2.f, 3.f, 4.f}, std::array<float, iMaxNumLights>{3.4f, 4.4f, 3.95f, 4.95f, 5.f}, std::array<float, iMaxNumLights>{4.f, -3.f, 3.05f, -1.5f, 6.f}})
			{
				test::Model model{"lamp", parts};
				auto node{instance()};
				cParser parser{"lamp none lights endmodel"};
				node.Load(&parser);
				node.lsLights = states;
				node.m_lightopacities = {0.f, 1.f, 0.4f, 0.25f, 0.75f};
				node.m_lightcolors[1] = {0.5f, 0.25f, 1.f};
				test::takeJournal();
				node.RaPrepare();
				text += std::format("at {} light {} clouds {}{}\n{}{}", hour, test::number(light), test::number(clouds), ::text(states), test::takeJournal(), model.shown());
				CHECK(TSubModel::iVariantSeed == 0);
				CHECK(TSubModel::pasText == &node.asText);
				CHECK(model.model().state_version() == 1);
			}
		}
	}
	Global.fLuminance = luminance;
	Global.Overcast = overcast;
	simulation::Time.data() = {};
	test::checkKept("model_prepared", text);
}

TEST_CASE("model instance: the parts moved are set on the submodels, and the variants of the season")
{
	test::Model const model{"gate", {"arm", "winter_variant", "spring_variant", "summer_variant", "autumn_variant"}};
	auto node{instance()};
	cParser parser{"gate none endmodel"};
	node.Load(&parser);
	auto const arm{node.GetContainer("arm")};
	arm->SetPose({1.f, 2.f, 3.f}, {4.f, 5.f, 6.f}, 3);
	test::takeJournal();
	std::string text;
	auto const update{Global.UpdateMaterials};
	for (auto const seasons : {true, false})
	{
		Global.UpdateMaterials = seasons;
		node.RaPrepare();
		text += std::format("seasons {}\n{}", seasons, test::takeJournal());
	}
	Global.UpdateMaterials = update;
	auto empty{instance()};
	empty.RaPrepare();
	text += "nothing in it\n" + test::takeJournal();
	test::checkKept("model_prepared_parts", text);
}

TEST_CASE("model instance: the definitions read")
{
	test::Model const lamp{"lamp", lamps};
	test::Model const pole{"poles\\pole", {}};
	test::Model const slashed{"poles/pole", {}};
	std::string text;
	for (auto const *definition :
	     {"lamp none endmodel rest", "LAMP none lights 1 0 2.5 3 4 5 6 endmodel rest", "lamp none lights 1 off 2,5 lightcolors ff8000 -1 00ff7f nocolour 123456 0 endmodel rest", "lamp skin.dds lights endmodel",
	      "lamp *Warszawa lights 3.4 angles 10 20 30 scale 2 3 4 notransition endmodel rest", "lamp missing scale 0 1 1 scale -1 2 2 scale 0.5 0.5 2 endmodel", "poles\\pole tex\\wood notransition lights 1 1 angles 1 2 3 endmodel rest",
	      "nomodel none endmodel rest", "notload none angles 0 45 0 endmodel", "lamp none strange words lights 1 endmodel rest", "lamp none lights 1 2", "lamp none lightcolors 0000ff lights 2 1 lights 0 endmodel", "lamp"})
	{
		text += loaded(definition);
	}
	text += loaded("ground.t3d none endmodel rest", true);
	test::checkKept("model_read", text);
}

TEST_CASE("model instance: the definitions written")
{
	test::Model const lamp{"models/lamps/lamp", lamps};
	test::Model const tree{"Tree_h14", {}};
	test::Renderer const renderer{{"textures/wood/pine", "stone"}};
	std::string text;
	auto node{instance()};
	node.location({1.5, -2.25, 1000.0625});
	text += exported(node);
	node.vAngle = {0.f, 45.f, 0.f};
	cParser parser{"models/lamps/lamp none lights 1 0 2.5 3.25 4 endmodel"};
	node.Load(&parser);
	text += exported(node);
	node.m_lightcolors[1] = {1.f, 0.5f, 0.25f};
	node.m_lightcolors[3] = {0.f, 2.f, 0.02f};
	node.m_skintoken = "a skin with spaces";
	text += exported(node);
	node.m_transition = false;
	node.m_scale = {1.f, 2.f, 1.f};
	node.vAngle = {10.f, 20.f, 30.f};
	text += exported(node);
	node.m_skintoken.clear();
	node.m_scale = {1.f, 1.f, 0.5f};
	node.vAngle = {0.f, 20.f, 30.f};
	for (material_handle const skin : {null_handle, 1, 2})
	{
		node.m_materialdata.replacable_skins[1] = skin;
		text += exported(node);
	}
	cParser trees{"tree_h14 none endmodel"};
	test::Model const sapling{"tree_h14", {}};
	node.Load(&trees);
	text += exported(node);
	test::takeJournal();
	test::checkKept("model_written", text);
}

TEST_CASE("model instance: a model which couldn't be read is written by the name of its definition")
{
	auto node{instance()};
	CHECK(exported(node).find(" none none ") != std::string::npos);
	cParser missing{"houses/missing.t3d none endmodel"};
	node.Load(&missing);
	CHECK(exported(node).find(" houses/missing.t3d none ") != std::string::npos);
	CHECK(exported(node).find("light") == std::string::npos);
	// with the states and the colours of its lights
	cParser signal{"signals/missing.t3d none lights 1 0 2.5 lightcolors ff0000 -1 notransition endmodel"};
	node.Load(&signal);
	CHECK(exported(node).find(" signals/missing.t3d none lights 1 0 2.5 lightcolors ff0000 -1 notransition ") != std::string::npos);
	model_words::record_values record;
	record.model = "signals/missing.t3d";
	record.skin = "none";
	record.lights = {"1", "0"};
	record.colours = {"-1", "00ff00"};
	node.Load(record, [] { return std::string{"the test"}; });
	CHECK(exported(node).find(" signals/missing.t3d none lights 1 0 lightcolors -1 00ff00 ") != std::string::npos);
	// and not once the instance is given a model there is
	test::Model const lamp{"lamp", lamps};
	cParser found{"lamp none endmodel"};
	node.Load(&found);
	CHECK(exported(node).find(" lamp.t3d none ") != std::string::npos);
	CHECK(exported(node).find("00ff00") == std::string::npos);
	test::takeJournal();
}

TEST_CASE("model instance: a part given the motion of another goes on as that one, to the event at its end")
{
	test::Model model{"gate", {"arm"}};
	auto first{instance()};
	first.pModel = &model.model();
	auto const arm{first.GetContainer("arm")};
	arm->EventAssign(test::someEvent());
	arm->SetPose({10.f, 0.f, 0.f}, {}, 1);
	test::clock().frame = 0.1;
	arm->SetRotateAnim({-90.f, 5.f, 0.f}, 15.0);
	arm->SetTranslateAnim({0.0, 0.5, 0.0}, 0.122);
	moved(*arm, 20);
	REQUIRE(arm->InMovement());
	auto const motion{arm->Motion()};
	CHECK(motion.kinds == 3);
	CHECK(motion.angles_to == glm::vec3{-90.f, 5.f, 0.f});
	TAnimModel::acAnimList.clear();

	auto second{instance()};
	second.pModel = &model.model();
	auto const other{second.GetContainer("arm")};
	other->EventAssign(test::someEvent());
	other->Motion(motion);
	CHECK(other->Motion() == motion);
	// it moves on undrawn, once a frame however often it's set
	other->Motion(motion);
	CHECK(TAnimModel::acAnimList.size() == 1);
	test::takeJournal();
	auto const goeson{moved(*arm, 100)};
	CHECK(moved(*other, 100) == goeson);
	CHECK_FALSE(other->InMovement());
	CHECK(goeson.find("event queued") != std::string::npos);
	TAnimModel::acAnimList.clear();

	// a part which stands sets off nothing
	auto third{instance()};
	third.pModel = &model.model();
	auto const standing{third.GetContainer("arm")};
	standing->EventAssign(test::someEvent());
	standing->Motion(other->Motion());
	CHECK(TAnimModel::acAnimList.empty());
	CHECK(moved(*standing, 3).find("event queued") == std::string::npos);
	test::clock().frame = 0.0;
}

TEST_CASE("model instance: the skins changed since the model was read are told from the others")
{
	test::Model const lamp{"lamp", lamps};
	auto node{instance()};
	cParser parser{"lamp none endmodel"};
	node.Load(&parser);
	for (auto const skin : {0, 1, 2, 3, 4, 5})
		CHECK_FALSE(node.SkinChanged(skin));
	node.SkinSet(2, null_handle);
	CHECK_FALSE(node.SkinChanged(1));
	CHECK(node.SkinChanged(2));
	cParser again{"lamp none endmodel"};
	node.Load(&again);
	CHECK_FALSE(node.SkinChanged(2));
	test::takeJournal();
}
