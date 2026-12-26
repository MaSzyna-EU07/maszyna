/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldloadscenario.h"

#include "scene/scenenode.h"
#include "simulation/scenariovalues.h"
#include "simulation/simulationstateserializer.h"
#include "simulation/simulationtest.h"
#include "utilities/Globals.h"

#include <string>
#include <utility>
#include <vector>

namespace world_load {

namespace {

// a statement whose values go to a function of its own, which the text way calls too
template <typename Values_> class applied_statement final : public Statement {
public:
	using Apply = void (*)(Values_ const &, Context &, Origin const &);
	applied_statement(Origin const &Where, Values_ Values, Apply const Applied) : Statement{Where}, values{std::move(Values)}, apply{Applied} {}

	void Make(Context &Load) override { apply(values, Load, Where()); }

private:
	Values_ values;
	Apply apply{nullptr};
};

template <typename Values_> std::unique_ptr<Statement> applied(Origin const &Where, Values_ Values, typename applied_statement<Values_>::Apply const Apply) {
	return std::make_unique<applied_statement<Values_>>(Where, std::move(Values), Apply);
}

// a statement of a section of old, which the game reads past
class passed_statement final : public Statement {
public:
	using Statement::Statement;
	void Make(Context &) override {
		// nothing: the text way reads past it
	}
};

// the types of the scenario have one form, of version 1
bool taken(std::uint32_t const Form, std::uint32_t const Version) {
	return Form == 0 && Version == 1;
}

// a vehicle of the node: made as the text way makes it, and put into the scene
void makeVehicle(scenario_values::PlacedVehicle const &Placed, Context &Load, std::function<std::string()> const &Place) {
	scene::node_data node{Load.node};
	node.range_max = Placed.node.rangeMax;
	node.range_min = Placed.node.rangeMin;
	node.name = simulation::state_serializer::NodeName(Placed.node.name);
	node.type = "dynamic";
	if (auto *vehicle{Load.serializer.MakeVehicle(Placed.vehicle, Load.scratchpad, node, Place)}; vehicle != nullptr)
		Load.serializer.AddVehicle(*vehicle, Place);
}

void makeTrainset(scenario_values::TrainsetRecord const &Trainset, Context &Load, Origin const &Where) {
	auto const place{[&Where]() { return Where.Text(); }};
	auto &serializer{Load.serializer};
	serializer.LoadTrainset(Trainset.header, Load.scratchpad, place, place);
	if (Trainset.reversed)
		serializer.LoadReversed(Load.scratchpad, place);
	for (std::size_t member = 0; member < Trainset.vehicles.size(); ++member) {
		// each vehicle where its line is, as the text way gives it in the log
		auto at{Where};
		at.line += Trainset.lines[member];
		makeVehicle(Trainset.vehicles[member], Load, [&at]() { return at.Text(); });
	}
	if (Trainset.assignment.has_value())
		serializer.LoadAssignment(*Trainset.assignment, Load.scratchpad);
	serializer.LoadEndTrainset(Load.scratchpad, place);
}

} // namespace

std::unique_ptr<Statement> ReadAtmoRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::Atmo>(Where, scenario_values::AtmoOf(Values), [](scenario_values::Atmo const &Atmo, Context &, Origin const &Place) {
		scenario_values::ApplyAtmo(Atmo, [&Place]() { return Place.Text(); });
	});
}

std::unique_ptr<Statement> ReadCameraRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::Camera>(Where, scenario_values::CameraOf(Values),
	                                        [](scenario_values::Camera const &Camera, Context &, Origin const &) { scenario_values::ApplyCamera(Camera); });
}

std::unique_ptr<Statement> ReadSkyRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::Sky>(Where, scenario_values::SkyOf(Values), [](scenario_values::Sky const &Sky, Context &, Origin const &) { scenario_values::ApplySky(Sky); });
}

std::unique_ptr<Statement> ReadTimeRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::Time>(Where, scenario_values::TimeOf(Values),
	                                      [](scenario_values::Time const &Time, Context &Load, Origin const &) { Load.serializer.LoadTime(Time, Load.scratchpad); });
}

std::unique_ptr<Statement> ReadLuaRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::Lua>(Where, scenario_values::LuaOf(Values), [](scenario_values::Lua const &Lua, Context &Load, Origin const &) { Load.serializer.LoadLua(Lua); });
}

std::unique_ptr<Statement> ReadFirstInitRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<bool>(Where, true, [](bool const &, Context &Load, Origin const &) { Load.serializer.LoadFirstInit(Load.scratchpad); });
}

std::unique_ptr<Statement> ReadConfigRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	std::vector<config_setting> settings;
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		auto &setting{settings.emplace_back()};
		setting.key = Values.Text();
		for (auto values{Values.Count()}; values > 0 && false == Values.Failed(); --values)
			setting.values.emplace_back(Values.Text());
	}
	return applied<std::vector<config_setting>>(Where, std::move(settings), [](std::vector<config_setting> const &Settings, Context &, Origin const &) {
		Global.ConfigParseScenery(Settings);
		// a scenery doesn't get to turn on what a test keeps off, as state_serializer::deserialize_config() has it
		if (Global.test.enabled)
			simulation::apply_test_mode_settings();
	});
}

std::unique_ptr<Statement> ReadOldRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	scenario_values::PassOldOf(Values);
	return std::make_unique<passed_statement>(Where);
}

std::unique_ptr<Statement> ReadTrainsetRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::TrainsetRecord>(Where, scenario_values::TrainsetOf(Values), &makeTrainset);
}

std::unique_ptr<Statement> ReadTrainsetEndRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<bool>(Where, true, [](bool const &, Context &Load, Origin const &Place) {
		Load.serializer.LoadEndTrainset(Load.scratchpad, [&Place]() { return Place.Text(); });
	});
}

std::unique_ptr<Statement> ReadVehicleRecord(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (false == taken(Form, Version))
		return nullptr;
	return applied<scenario_values::PlacedVehicle>(Where, scenario_values::VehicleOf(Values), [](scenario_values::PlacedVehicle const &Placed, Context &Load, Origin const &Place) {
		makeVehicle(Placed, Load, [&Place]() { return Place.Text(); });
	});
}

} // namespace world_load
