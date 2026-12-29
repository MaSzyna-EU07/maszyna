/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the steps of the selftest script for what's built along the roads (application/editormodeselftest.cpp runs the script)

#include "stdafx.h"
#include "application/editormoderoad.h"
#include "editor/editorFormat.hpp"
#include "editor/editorRoad.hpp"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Road.h"

#include <algorithm>
#include <format>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <string_view>

namespace
{

// where the shelter of a bay stands, empty for a bay without one
std::string shelter_text(TAnimModel const *Model)
{
	if (Model == nullptr)
		return {};
	std::string const file{Model->Model() != nullptr ? Model->Model()->NameGet() : "without a model"};
	return format(" %s at %.2f %.2f %.2f turned %.1f", file.c_str(), Model->location().x, Model->location().y, Model->location().z, Model->Angles().y);
}

// gives a setting of a bridge, told by its name in the script, another value
void set_bridge(road_bridge::entry &Bridge, std::string_view const Setting, double const Value)
{
	if (Setting == "from")
		Bridge.from = static_cast<float>(Value);
	else if (Setting == "to")
		Bridge.to = static_cast<float>(Value);
	else if (Setting == "spans")
		Bridge.spans = static_cast<int>(Value);
	else if (Setting == "depth")
		Bridge.depth = static_cast<float>(Value);
	else if (Setting == "girders")
		Bridge.type = (Value > 0.0 ? road_bridge::kind::girders : road_bridge::kind::slab);
	else if (Setting == "rails")
		Bridge.rails = static_cast<road_bridge::railing>(std::clamp(static_cast<int>(Value), 0, 2));
}

} // namespace

editor_selftest_result RoadTool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "busbay")
		selftestBusbay(Words);
	else if (Command == "roadbridge")
		selftestBridge(Words);
	else if (Command == "roadsign")
		selftestSign(Words);
	else
		return editor_selftest_result::unhandled;
	return editor_selftest_result::handled;
}

// reads <x> <y> <z> <action> and picks the road there. returns: nullptr if there's none
road_node *RoadTool::selftestRoad(std::istringstream &Words, std::string &Action)
{
	glm::dvec3 point{0.0};
	Words >> point.x >> point.y >> point.z >> Action;
	services.choose_work_area(WorkArea::roads);
	auto *road{editor_road::nearest(point, 1.0)};
	selectRoad(road);
	return road;
}

// busbay <x> <y> <z> <left|right|remove|at <m>|length <m>|depth <m>|shelter <model|none>|rename <name>|stop|nostop|status>: a bay for the buses of the road there
// added, or its last one changed; logs the bays of the road and where their shelters stand
void RoadTool::selftestBusbay(std::istringstream &Words)
{
	std::string action;
	auto const *road{selftestRoad(Words, action)};
	if (road == nullptr)
	{
		WriteLog("SELFTEST busbay: no road there");
		return;
	}
	auto const &bays{road->definition().busbays};
	if (action == "left" || action == "right")
		busbayAdd(action == "left");
	else if (std::string value; false == bays.empty() && Words >> value)
	{
		auto bay{bays.back()};
		if (action == "shelter")
			busbayShelter(bays.size() - 1, value == "none" ? std::string{} : value);
		else if (action == "rename")
			simulation::State.rename_model(busbayModel(bay), value);
		else if (std::map<std::string, float *, std::less<>> const fields{{"at", &bay.at}, {"length", &bay.length}, {"depth", &bay.depth}}; fields.contains(action))
		{
			*fields.at(action) = std::stof(value);
			busbayChange(bays.size() - 1, bay);
		}
	}
	else if (action == "remove" && false == bays.empty())
		busbayRemove(bays.size() - 1);
	else if ((action == "stop" || action == "nostop") && false == bays.empty())
	{
		auto bay{bays.back()};
		bay.stops = (action == "stop");
		busbayChange(bays.size() - 1, bay);
	}
	std::string text;
	for (auto const &bay : bays)
		text += " [" + road_busbay::format(bay) + shelter_text(busbayModel(bay)) + "]";
	WriteLog(std::format("SELFTEST busbay: {}{} paths {}+{} {}", road->name(), text, road->tracks().size(), road->links().size(), toolState.status));
}

// roadbridge <x> <y> <z> <add|remove|fit|from <m>|to <m>|spans <n>|depth <m>|girders <0|1>|rails <0..2>|lead <slope>|panel <slope>|
// status>: a bridge of the road there added, or its first one changed, or the terrain led to the road, or only the slope and the flat
// ground set in the panel; logs the bridges, what the panel says of them and what
// shapes the terrain to the roads
void RoadTool::selftestBridge(std::istringstream &Words)
{
	std::string action;
	double value{0.0};
	auto const *road{selftestRoad(Words, action)};
	Words >> value;
	if (road == nullptr)
	{
		WriteLog("SELFTEST roadbridge: no road there");
		return;
	}
	auto const &bridges{road->definition().bridges};
	if (action == "add")
		bridgeAdd();
	else if (action == "lead" || action == "panel")
	{
		toolState.bankgrade = static_cast<float>(value);
		if (action == "lead")
			leadSelected();
		else
			toolState.terrain_beside += 2.f;
	}
	else if (action == "remove" && false == bridges.empty())
		bridgeRemove(0);
	else if (action == "fit" && false == bridges.empty())
		bridgeFit(0);
	else if (action != "status" && false == bridges.empty())
	{
		auto bridge{bridges.front()};
		set_bridge(bridge, action, value);
		bridgeChange(0, bridge);
	}
	std::string text;
	for (auto const &bridge : bridges)
	{
		text += " [" + road_bridge::format(bridge) + "]";
		for (auto const &line : bridgeLook(*road, bridge))
			text += " {" + line + "}";
	}
	for (auto const &modifier : streamer.modifiers())
	{
		if (false == modifier.points.empty())
			text += std::format(" <{}: 1:{:.2f}, {} points, {:.2f} m to each side>", modifier.name, modifier.slope, modifier.points.size(), modifier.points.front().half_width);
	}
	WriteLog("SELFTEST roadbridge: " + road->name() + text + " " + toolState.status);
}

// roadsign <x> <y> <z> <left <code> <m>|right <code> <m>|code <code>|at <m>|over|turn|remove|status>: a sign put beside the road there, or
// its first one changed; logs the signs of the road
void RoadTool::selftestSign(std::istringstream &Words)
{
	std::string action;
	std::string value;
	auto const *road{selftestRoad(Words, action)};
	Words >> value;
	if (road == nullptr)
	{
		WriteLog("SELFTEST roadsign: no road there");
		return;
	}
	if (double at{0.0}; (action == "left" || action == "right") && Words >> at)
		signAdd(value, action == "left", at);
	else if (auto const signs{signsBeside()}; false == signs.empty())
	{
		auto const &sign{signs.front()};
		if (action == "code")
			signReplace(sign, value);
		else if (action == "at")
			signMove(sign, sign.onleft, std::stod(value));
		else if (action == "over")
			signMove(sign, false == sign.onleft, sign.at);
		else if (action == "turn")
			signTurn(sign);
		else if (action == "remove")
			services.delete_model(sign.model, false);
	}
	std::string text;
	for (auto const &sign : signsBeside())
		text += format(" [%s %s %s at %.1f: %.2f %.2f %.2f turned %.1f]", sign.model->name().c_str(), sign.code.c_str(), sign.onleft ? "left" : "right", sign.at, sign.model->location().x, sign.model->location().y, sign.model->location().z, sign.model->Angles().y);
	WriteLog("SELFTEST roadsign: " + road->name() + text + " " + toolState.status);
}
