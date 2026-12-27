/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/JunctionFurniture.h"
#include "world/JunctionLightsModel.h"

#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "scene/scenelayers.h"
#include "scene/scenenode.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "world/levelgeometry.h"

#include <array>
#include <cmath>
#include <format>
#include <string>
#include <string_view>

namespace junction_furniture
{

namespace
{

// [m] from the edge of the road to the posts, past a kerb
constexpr double besideRoad{0.8};
// [m] the back of a sign without a post of its own is this far in front of the axis of the post
constexpr double signBack{0.027};
// [m] how far the pieces are seen from
constexpr double drawRange{600.0};

glm::dvec3 acrossRoad(junction_node::arm_data const &arm)
{
	// to the left of the way out of the junction, which is where the traffic comes in
	return world_geometry::plan_level(arm.position, glm::dvec2{arm.direction.y, -arm.direction.x});
}

// the model of a piece made by the code, kept for the scenery to find; empty for a sign
std::string generatedModel(Piece const &piece)
{
	using enum Piece::Kind;
	std::string name;
	std::string text;
	switch (piece.kind)
	{
	case lights:
	{
		static std::array const made{LightsModel(false), LightsModel(true)};
		name = "generated/junction_lights";
		text = made[piece.left ? 1 : 0];
		break;
	}
	case sideLights:
	{
		static std::array const made{HeadModel(false, false), HeadModel(false, true)};
		name = "generated/junction_head";
		text = made[piece.left ? 1 : 0];
		break;
	}
	case laneLights:
	{
		static std::array const made{HeadModel(true, false), HeadModel(true, true)};
		name = "generated/junction_head_board";
		text = made[piece.left ? 1 : 0];
		break;
	}
	case mast:
	{
		// to a centimetre, so that lanes of the same width share a model
		auto const width{std::lround(piece.laneWidth * 100.0)};
		name = std::format("generated/junction_mast_{}_{}", piece.lanes, width);
		text = MastModel(piece.lanes, static_cast<double>(width) * 0.01);
		break;
	}
	default:
		return {};
	}
	if (piece.left)
	{
		name += "_left";
	}
	TModelsManager::KeepGenerated(name, text);
	return name + ".t3d none";
}

std::string_view signModel(Piece const &piece)
{
	using enum Piece::Kind;
	switch (piece.kind)
	{
	case mainRoad:
		return piece.onLights ? "znaki/tablica_d-1.t3d znaki/d-1" : "znaki/znak_d-1.t3d znaki/d-1";
	case giveWay:
		return piece.onLights ? "znaki/tablica_a-7.t3d znaki/a-7" : "znaki/znak_a-7.t3d znaki/a-7";
	default:
		return piece.onLights ? "znaki/tablica_b-20.t3d znaki/b-20" : "znaki/znak_b-20.t3d znaki/b-20";
	}
}

// the lights of a road more than one lane leads in by: the mast, a head on its pole and one over each lane
void addMast(std::vector<Piece> &pieces, Piece piece, junction_node::state const &state)
{
	auto const &arm{state.arms[piece.arm]};
	auto const across{acrossRoad(arm)};
	auto const out{world_geometry::plan_level(arm.position, arm.direction)};
	auto const foot{piece.position};
	piece.kind = Piece::Kind::mast;
	piece.lanes = arm.incoming;
	piece.laneWidth = arm.width;
	pieces.emplace_back(piece);
	piece.kind = Piece::Kind::sideLights;
	piece.left = state.left_only(piece.arm, arm.incoming);
	piece.position = foot + out * sideHeadFront + glm::dvec3{0.0, sideHeadBottom, 0.0};
	pieces.emplace_back(piece);
	piece.kind = Piece::Kind::laneLights;
	for (int lane = 0; lane < arm.incoming; ++lane)
	{
		// the lanes of the junction are counted from the middle of the road
		piece.left = state.left_only(piece.arm, arm.incoming - lane);
		piece.position = foot - across * LaneReach(lane, arm.width) + out * laneHeadFront + glm::dvec3{0.0, laneHeadBottom, 0.0};
		pieces.emplace_back(piece);
	}
}

} // namespace

bool HasLamps(Piece::Kind const Kind)
{
	using enum Piece::Kind;
	return Kind == lights || Kind == sideLights || Kind == laneLights;
}

std::vector<Piece> PiecesOf(junction_node::state const &State)
{
	std::vector<Piece> result;
	if (State.control == junction_node::traffic_control::none || State.arms.size() < 3)
	{
		return result;
	}
	for (std::size_t index = 0; index < State.arms.size(); ++index)
	{
		auto const &arm{State.arms[index]};
		if (arm.incoming < 1)
		{
			continue;
		}
		Piece piece;
		piece.arm = index;
		auto const lights{State.control == junction_node::traffic_control::lights};
		auto const mast{lights && arm.incoming > 1};
		piece.position = arm.position + acrossRoad(arm) * (0.5 * State.arm_width(index) + (mast ? besideMast : besideRoad));
		piece.heading = glm::degrees(std::atan2(arm.direction.x, arm.direction.y));
		if (mast)
		{
			addMast(result, piece, State);
		}
		else if (lights)
		{
			piece.left = State.left_only(index, 1);
			result.emplace_back(piece);
			piece.left = false;
		}
		if (arm.priority == junction_node::right_of_way::none)
		{
			continue;
		}
		if (lights)
		{
			piece.position += world_geometry::plan_level(arm.position, arm.direction) * ((mast ? mastSignFront : signFront) - signBack);
			piece.onLights = true;
		}
		if (arm.priority == junction_node::right_of_way::priority)
		{
			piece.kind = Piece::Kind::mainRoad;
		}
		else
		{
			piece.kind = arm.priority == junction_node::right_of_way::stop ? Piece::Kind::stop : Piece::Kind::giveWay;
		}
		result.emplace_back(piece);
	}
	return result;
}

std::vector<junction_node::furniture_data> Show(std::vector<Piece> const &Pieces)
{
	std::vector<junction_node::furniture_data> result;
	for (auto const &piece : Pieces)
	{
		auto model{generatedModel(piece)};
		if (model.empty())
		{
			model = signModel(piece);
		}
		auto const lamps{HasLamps(piece.kind)};
		auto const entry{std::format("node {} 0 none model 0 0 0 0 {} {} endmodel", drawRange, model, lamps ? "notransition" : "")};
		auto *instance{simulation::State.create_model(entry, "none", piece.position)};
		if (instance == nullptr)
		{
			continue;
		}
		// not a part of the scenery: no layer of it, not saved, not edited; the junction is
		scene::Layers.count(instance->layer(), scene::layer_item::model, -1);
		instance->layer(null_handle);
		instance->m_dirty = false;
		instance->m_generated = true;
		simulation::Region->erase(instance);
		instance->Angles(glm::vec3{0.f, static_cast<float>(piece.heading), 0.f});
		simulation::Region->insert(instance);
		result.push_back({instance, piece.arm, lamps, piece.left});
	}
	if (false == result.empty())
	{
		++scene::node_state_version;
	}
	return result;
}

void Hide(std::vector<junction_node::furniture_data> &Furniture)
{
	if (Furniture.empty())
	{
		return;
	}
	for (auto const &piece : Furniture)
	{
		simulation::State.delete_model(piece.instance);
	}
	Furniture.clear();
	++scene::node_state_version;
}

void Light(TAnimModel &Lights, junction_signals::Aspect const Aspect)
{
	using enum junction_signals::Aspect;
	Lights.LightSet(0, Aspect == red || Aspect == redYellow ? 1.f : 0.f);
	// 2: flashing, once a second
	auto const steadyYellow{Aspect == yellow || Aspect == redYellow ? 1.f : 0.f};
	Lights.LightSet(1, Aspect == flashingYellow ? 2.f : steadyYellow);
	Lights.LightSet(2, Aspect == green ? 1.f : 0.f);
}

} // namespace junction_furniture
