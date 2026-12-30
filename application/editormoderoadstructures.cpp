/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F4 Roads, the road profile window: the terrain led to a road, and the structures where the road runs under the formation of
// a track (editor/editorCrossing, editor/editorStructure)

#include "stdafx.h"
#include "application/editormoderoad.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorBridgePlan.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorCrossing.hpp"
#include "editor/editorStructure.hpp"
#include "scene/heightmapterrain.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Road.h"
#include "simulation/simulation.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <string_view>
#include <tuple>
#include "model/AnimModel.h"

namespace
{

// what the names of the models of the structures begin with. A name goes into the header of its node in the scenery, which is
// read word by word: with whitespace in it the node is read back as another one (the review of #721)
std::string_view constexpr structure_prefix{"structure_"};
static_assert(structure_prefix.find_first_of(" \t\r\n") == std::string_view::npos, "a model name is one word of a node header");
// what parts the key of a road from the rest of a name: file_safe() leaves no '-' in a key, so the models of road "3" don't
// begin with what those of road "3_1" begin with
char constexpr structureSeparator{'-'};

// the formations of tracks (the modifiers of the terrain not made by roads) which may reach the box
std::vector<heightmap::modifier const *> formations_near(std::vector<heightmap::modifier> const &Modifiers, glm::dvec2 const &Low, glm::dvec2 const &High)
{
	std::vector<heightmap::modifier const *> near_ones;
	for (auto const &modifier : Modifiers)
	{
		if (modifier.name.starts_with("road ") || modifier.points.size() < 2)
			continue;
		auto const [low, high]{modifier.bounds()};
		if (low.x <= High.x && high.x >= Low.x && low.y <= High.y && high.y >= Low.y)
			near_ones.push_back(&modifier);
	}
	return near_ones;
}

// whether the point of a road lies under the embankment of a track: within its formation and the slopes going down from it
// to the height of the road, the formation a metre or more over the road. There the ground is the track's: the road gets
// through it in a structure, not in a cutting
// Crown_only: under the top of the embankment, where the track lies, not under its slopes
bool under_formation(std::vector<heightmap::modifier const *> const &Formations, glm::dvec3 const &Point, bool const Crown_only = false)
{
	glm::dvec2 const place{Point.x, Point.z};
	for (auto const *modifier : Formations)
		for (std::size_t i = 0; i + 1 < modifier->points.size(); ++i)
		{
			auto const &from{modifier->points[i]};
			auto const &to{modifier->points[i + 1]};
			auto const leg{to.position - from.position};
			auto const length{glm::dot(leg, leg)};
			auto const share{length > 1e-9 ? std::clamp(glm::dot(place - from.position, leg) / length, 0.0, 1.0) : 0.0};
			auto const formation{glm::mix(from.formation, to.formation, share)};
			auto const over{formation - Point.y};
			if (over < 1.0)
				continue;
			auto const crown{glm::mix(from.half_width, to.half_width, share)};
			auto const reach{Crown_only ? crown : crown + over * std::max(0.5, modifier->slope)};
			if (glm::distance(place, from.position + leg * share) <= reach)
				return true;
		}
	return false;
}

// the structure of the kind and the settings chosen as it will be built, drawn beside the list of the kinds: made again when a
// setting changes, turned round by dragging it, its triangles drawn from the farthest
void structure_preview(crossing::options const &Options)
{
	static std::vector<crossing::shaded_triangle> triangles;
	static std::string made_for;
	static float yaw{-0.85f};
	static float pitch{0.42f};
	if (auto const key{format("%d %.2f %.2f %d %d %d", static_cast<int>(Options.type), Options.clearance, Options.width, Options.spans, Options.parapet, Options.fit ? 1 : 0)}; key != made_for)
	{
		triangles = crossing::preview(Options);
		made_for = key;
	}
	ImVec2 const size{340.0f, 250.0f};
	auto const corner{ImGui::GetCursorScreenPos()};
	ImGui::InvisibleButton("##structurepreview", size);
	if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f))
	{
		auto const delta{ImGui::GetIO().MouseDelta};
		yaw += delta.x * 0.01f;
		pitch = std::clamp(pitch + delta.y * 0.01f, 0.05f, 1.45f);
	}
	item_tooltip(STR_C("The kind as it is built with these settings on an embankment 7 m high; drag to turn it round"));
	auto *draw{ImGui::GetWindowDrawList()};
	draw->AddRectFilled(corner, ImVec2{corner.x + size.x, corner.y + size.y}, IM_COL32(170, 196, 222, 255));
	if (triangles.empty())
	{
		draw->AddText(ImVec2{corner.x + 10.0f, corner.y + 10.0f}, IM_COL32(40, 40, 40, 255), STR_C("Not built on a 7 m embankment with these settings"));
		return;
	}
	// a camera looking at the middle of the structure from Distance, turned by yaw round it and pitch over it
	double constexpr distance{48.0};
	glm::dvec3 const target{0.0, 3.0, 0.0};
	glm::dvec3 const eye{target + distance * glm::dvec3{std::cos(pitch) * std::sin(yaw), std::sin(pitch), std::cos(pitch) * std::cos(yaw)}};
	auto const forward{glm::normalize(target - eye)};
	auto const right{glm::normalize(glm::cross(forward, glm::dvec3{0.0, 1.0, 0.0}))};
	auto const up{glm::cross(right, forward)};
	auto const focal{0.9 * size.x};
	glm::dvec3 const light{glm::normalize(glm::dvec3{-0.4, 0.8, 0.45})};
	struct shown
	{
		std::array<ImVec2, 3> points;
		double depth;
		ImU32 colour;
	};
	std::vector<shown> drawn;
	drawn.reserve(triangles.size());
	for (auto const &triangle : triangles)
	{
		shown one{};
		bool visible{true};
		double depth{0.0};
		for (int i = 0; i < 3; ++i)
		{
			auto const v{triangle.corners[i] - eye};
			auto const z{glm::dot(v, forward)};
			if (z < 1.0)
			{
				visible = false;
				break;
			}
			depth += z;
			one.points[i] = ImVec2{static_cast<float>(corner.x + 0.5 * size.x + focal * glm::dot(v, right) / z), static_cast<float>(corner.y + 0.5 * size.y - focal * glm::dot(v, up) / z)};
		}
		if (false == visible)
			continue;
		auto normal{glm::cross(triangle.corners[1] - triangle.corners[0], triangle.corners[2] - triangle.corners[0])};
		if (glm::length(normal) < 1e-12)
			continue;
		normal = glm::normalize(normal);
		auto const lit{0.45 + 0.55 * std::abs(glm::dot(normal, light))};
		auto const c{glm::clamp(triangle.colour * lit, 0.0, 1.0) * 255.0};
		one.colour = IM_COL32(static_cast<int>(c.r), static_cast<int>(c.g), static_cast<int>(c.b), 255);
		one.depth = depth;
		drawn.push_back(one);
	}
	std::ranges::sort(drawn, [](shown const &A, shown const &B) { return A.depth > B.depth; });
	draw->PushClipRect(corner, ImVec2{corner.x + size.x, corner.y + size.y}, true);
	for (auto const &one : drawn)
		draw->AddTriangleFilled(one.points[0], one.points[1], one.points[2], one.colour);
	draw->PopClipRect();
}

} // namespace

namespace
{

// the name the modifiers and the models of a road go by. An unnamed road (of a scenery written by hand; the editor names every
// road it makes) is known by where it starts, to a decimetre: a reload keeps that, an address in the memory doesn't
std::string road_key(road_node const &Road)
{
	if (false == Road.name().empty())
		return "road " + Road.name();
	// by both ends, as several unnamed pieces often start at the centre of one junction (the review of #721)
	auto const start{Road.definition().point(0.0)};
	auto const end{Road.definition().point(1.0)};
	return std::format("road at {:.0f} {:.0f} {:.0f} to {:.0f} {:.0f} {:.0f}", start.x * 10.0, start.y * 10.0, start.z * 10.0, end.x * 10.0,
	                   end.y * 10.0, end.z * 10.0);
}

// the modifiers the roads shape the terrain with: each road's own, and the parts of it (" #n")
std::vector<std::string> modifiers_of(std::span<road_node *const> const Pieces, std::vector<heightmap::modifier> const &Modifiers)
{
	std::vector<std::string> names;
	for (auto const *road : Pieces)
	{
		auto const key{road_key(*road)};
		auto const part{key + " #"};
		for (auto const &modifier : Modifiers)
			if (modifier.name == key || modifier.name.starts_with(part))
				names.push_back(modifier.name);
	}
	return names;
}

// the width of what's built past the roadway: the kerbs and what lies beside it, the wider of the two sides
double built_beside(road_node::state const &State)
{
	double built{0.0};
	for (int side = 0; side < 2; ++side)
	{
		auto const &data{State.sides[side]};
		auto const extra{(State.kerbs[side] ? State.kerbwidth : 0.f) + (data.type != road_node::side_type::none ? data.width : 0.f)};
		built = std::max(built, static_cast<double>(extra));
	}
	return built;
}

// how much flat ground past the edges of the road the modifier was made with, by its first point; Otherwise if it's of none of the pieces
float beside_of(heightmap::modifier const &Modifier, std::span<road_node *const> const Pieces, float const Otherwise)
{
	for (auto *const &road : Pieces)
	{
		if (Modifier.points.empty() || modifiers_of(std::span{&road, 1}, {Modifier}).empty())
			continue;
		auto const &state{road->definition()};
		auto const &first{Modifier.points.front()};
		auto const t{editor_road::nearest_parameter(state, glm::dvec3{first.position.x, first.formation, first.position.y})};
		auto const station{editor_road::station(state, t)};
		auto const bays{road->bays()};
		auto const paved{0.5 * (state.span(t) + road_busbay::push(bays, true, station) + road_busbay::push(bays, false, station)) + built_beside(state)};
		return static_cast<float>(std::clamp(first.half_width - paved, 0.0, 20.0));
	}
	return Otherwise;
}

// the points the road is followed by: one every 2 m of its plan
int steps_along(road_node::state const &State)
{
	glm::dvec3 previous{State.point(0.0)};
	double length{0.0};
	for (int i = 1; i <= 32; ++i)
	{
		auto const point{State.point(i / 32.0)};
		length += glm::length(glm::dvec2{point.x - previous.x, point.z - previous.z});
		previous = point;
	}
	return std::clamp(static_cast<int>(std::ceil(length / 2.0)), 2, 2000);
}

// how far along the axis each of these points is
std::vector<double> stations_along(road_node::state const &State, int const Steps)
{
	std::vector stations{0.0};
	auto previous{State.point(0.0)};
	for (int i = 1; i <= Steps; ++i)
	{
		auto const point{State.point(i / static_cast<double>(Steps))};
		stations.push_back(stations.back() + glm::distance(previous, point));
		previous = point;
	}
	return stations;
}

// the way to the left of the road seen from above, 0 where it has no direction
glm::dvec2 aside_of(road_node::state const &State, double const T)
{
	auto const tangent{State.tangent(T)};
	glm::dvec2 const across{tangent.z, -tangent.x};
	return glm::length(across) > 1e-9 ? glm::normalize(across) : glm::dvec2{0.0};
}

// the two edges of the road with what's built beside it, and the box of its axis
struct road_edges
{
	std::vector<glm::dvec2> left;
	std::vector<glm::dvec2> right;
	glm::dvec2 low{0.0};
	glm::dvec2 high{0.0};
};

// Bays: the bays for the buses along the road, the edges go around them; Stations: of stations_along(), needed with bays alone
road_edges edges_of(road_node::state const &State, int const Steps, double const Built, std::vector<road_busbay::span> const &Bays, std::vector<double> const &Stations)
{
	road_edges edges;
	edges.low = glm::dvec2{State.point(0.0).x, State.point(0.0).z};
	edges.high = edges.low;
	for (int i = 0; i <= Steps; ++i)
	{
		auto const t{i / static_cast<double>(Steps)};
		auto const point{State.point(t)};
		edges.low = glm::min(edges.low, glm::dvec2{point.x, point.z});
		edges.high = glm::max(edges.high, glm::dvec2{point.x, point.z});
		auto const tangent{State.tangent(t)};
		if (glm::dvec2 across{tangent.z, -tangent.x}; glm::length(across) > 1e-9)
		{
			across = glm::normalize(across);
			auto const reach{0.5 * State.span(t) + Built + 0.25};
			auto const station{Bays.empty() ? 0.0 : Stations[i]};
			edges.left.push_back(glm::dvec2{point.x, point.z} + across * (reach + road_busbay::push(Bays, true, station)));
			edges.right.push_back(glm::dvec2{point.x, point.z} - across * (reach + road_busbay::push(Bays, false, station)));
		}
	}
	return edges;
}

// a stretch under the embankment reaching a structure's opening is the way out of it: the cutting goes on up to the opening, so
// no bank of the embankment is left across the road between the ends of the wings and the cutting
void open_ways_out(std::vector<char> &Under, std::vector<char> const &Holed, std::vector<heightmap::modifier const *> const &Formations, road_node::state const &State)
{
	auto const steps{static_cast<int>(Under.size()) - 1};
	int i{0};
	while (i <= steps)
	{
		if (Under[i] == 0)
		{
			++i;
			continue;
		}
		auto j{i};
		while (j <= steps && Under[j] != 0)
			++j;
		// an opening at one end only: between the faces of a buried structure (an opening at both ends) the embankment stays
		// over it
		auto const before{i > 0 && Holed[i - 1] != 0};
		auto const after{j <= steps && Holed[j] != 0};
		// and never under the top of the embankment: a stretch from a structure's opening going on under the track is the
		// structure itself (its other opening missed between two points of the road, a short wing on a skew one)
		auto crosses{false};
		auto k{i};
		while (k < j && false == crosses)
		{
			crosses = under_formation(Formations, State.point(k / static_cast<double>(steps)), true);
			++k;
		}
		if (before != after && false == crosses)
			std::fill(Under.begin() + i, Under.begin() + j, 0);
		i = j;
	}
}

// the outlines of the road seen from above, but for its bridges: the grass grows under them. Stations: of stations_along()
std::vector<std::vector<glm::dvec2>> outlines_of(road_edges const &Edges, road_node::state const &State, std::vector<double> const &Stations)
{
	auto const outline = [&Edges](std::size_t const First, std::size_t const Last) {
		std::vector<glm::dvec2> result;
		for (auto idx = First; idx <= Last; ++idx)
			result.push_back(Edges.left[idx]);
		for (auto idx = Last + 1; idx-- > First;)
			result.push_back(Edges.right[idx]);
		return result;
	};
	// a road with a place where it has no direction has fewer points of its edges than stations
	if (State.bridges.empty() || Stations.size() != Edges.left.size())
		return {outline(0, Edges.left.size() - 1)};
	std::vector<std::vector<glm::dvec2>> outlines;
	for (auto const &[from, to] : road_bridge::stretches(State.bridges, Stations.back(), false))
	{
		auto const first{static_cast<std::size_t>(std::distance(Stations.begin(), std::ranges::lower_bound(Stations, from)))};
		auto const last{static_cast<std::size_t>(std::distance(Stations.begin(), std::ranges::upper_bound(Stations, to)))};
		if (last > first + 1)
			outlines.push_back(outline(first, last - 1));
	}
	return outlines;
}

// the bridge a place along the road is on, past the walls of its abutments; nullptr if it's on none
road_bridge::entry const *bridge_at(road_node::state const &State, double const Length, double const Station)
{
	auto constexpr wall{0.5 * road_bridge::abutment_depth};
	for (auto const &bridge : State.bridges)
	{
		// one which goes on past an end of the piece has no wall there
		auto const from{bridge.from + (bridge.from > 0.f ? wall : -1.0)};
		auto const to{road_bridge::end_of(bridge, Length) + (bridge.to >= 0.f ? -wall : 1.0)};
		if (Station > from && Station < to)
			return &bridge;
	}
	return nullptr;
}

// the curve parameter a place along the road is at. Stations: of stations_along()
double parameter_at(std::vector<double> const &Stations, double const Station)
{
	auto const next{std::ranges::lower_bound(Stations, Station)};
	if (next == Stations.begin())
		return 0.0;
	if (next == Stations.end())
		return 1.0;
	auto const idx{std::distance(Stations.begin(), next)};
	auto const before{*std::prev(next)};
	return (static_cast<double>(idx) - 1.0 + (Station - before) / std::max(1e-9, *next - before)) / static_cast<double>(Stations.size() - 1);
}

// the modifier of a road gathered point by point and cut into parts where a stretch is left alone (a structure's opening, the
// embankment of a track): each part ends square there
struct modifier_parts
{
	heightmap::modifier modifier;
	std::vector<heightmap::modifier> &out;
	int part{0};

	void flush(bool const Into)
	{
		if (modifier.points.size() >= 2)
		{
			auto piece{modifier};
			piece.name = part == 0 ? modifier.name : std::format("{} #{}", modifier.name, part);
			piece.open_end = Into;
			out.push_back(std::move(piece));
			++part;
		}
		modifier.points.clear();
		modifier.open_start = Into;
	}
};

} // namespace

std::vector<road_node *> RoadTool::roadsChosen() const
{
	auto const &tool{toolState};
	std::vector<road_node *> pieces;
	if (tool.every_road)
	{
		for (auto *road : simulation::Roads.sequence())
			if (road != nullptr)
				pieces.push_back(road);
	}
	else if (tool.selected != nullptr)
		pieces = editor_road::chain(*tool.selected);
	return pieces;
}

void RoadTool::addModifiers(road_node const &Road, bridge_plan::Decks const &Bridges, std::vector<heightmap::modifier> &Out, std::size_t &UnderTracks)
{
	auto const &tool{toolState};
	auto const &state{Road.definition()};
	modifier_parts parts{{}, Out};
	auto &modifier{parts.modifier};
	modifier.name = road_key(Road);
	modifier.slope = std::clamp(static_cast<double>(tool.bankgrade), 0.25, 10.0);
	modifier.reach = 40.0;
	modifier.rounding = 1.0;
	services.shape_naturally(modifier);
	// past the roadway: the kerbs and what lies beside it, then the bench of flat earth set, so the grade line of the ground is
	// wider than the road and its edges don't hang over the slope
	auto const built{built_beside(state)};
	auto const beside{built + std::clamp(static_cast<double>(tool.terrain_beside), 0.0, 20.0)};
	auto const steps{steps_along(state)};
	auto const busbays{Road.bays()};
	auto const stations{busbays.empty() && state.bridges.empty() ? std::vector<double>{} : stations_along(state, steps)};
	auto const edges{edges_of(state, steps, built, busbays, stations)};
	// the grass of the terrain goes from under the surface and what's built beside it
	if (tool.terrain_grass && edges.left.size() >= 2)
	{
		for (auto const &outline : outlines_of(edges, state, stations))
			streamer.grass(outline, 0, true);
	}
	auto const formations{formations_near(streamer.modifiers(), edges.low - glm::dvec2{80.0}, edges.high + glm::dvec2{80.0})};
	// where along the road the ground is cut out (a structure's opening) and where it's the embankment of a track
	std::vector<char> holed(static_cast<std::size_t>(steps) + 1, 0);
	std::vector<char> under(static_cast<std::size_t>(steps) + 1, 0);
	for (int i = 0; i <= steps; ++i)
	{
		auto const point{state.point(i / static_cast<double>(steps))};
		auto const *chunk{streamer.terrain_at(point.x, point.z)};
		holed[i] = chunk != nullptr && chunk->data().hole_at(point.x, point.z) ? 1 : 0;
		// on a bridge the ground is left alone as well
		if (Bridges.Carrying(point))
			holed[i] = 1;
		under[i] = holed[i] == 0 && under_formation(formations, point) ? 1 : 0;
	}
	open_ways_out(under, holed, formations, state);
	auto const lead_to = [&modifier, &state, &busbays, beside](double const T, double const Station) {
		auto const point{state.point(T)};
		// along a bay for the buses the ground is levelled on that side alone, so the middle of it is moved there by a half of the bay
		auto const left{road_busbay::push(busbays, true, Station)};
		auto const right{road_busbay::push(busbays, false, Station)};
		glm::dvec2 middle{point.x, point.z};
		if (left != right)
			middle += aside_of(state, T) * (0.5 * (left - right));
		// just under the surface, so the ground doesn't show through the road
		modifier.points.push_back({middle, point.y - 0.05, 0.5 * (state.span(T) + left + right) + beside});
	};
	road_bridge::entry const *over{nullptr}; // the bridge the road is on
	auto beneath{false};
	for (int i = 0; i <= steps; ++i)
	{
		// a structure's opening is left alone
		if (holed[i] != 0)
		{
			parts.flush(true);
			continue;
		}
		// under the embankment of a track the ground stays the track's, also between the faces of a structure built there: the
		// cutting of the road ends square at the foot of the embankment
		if (under[i] != 0)
		{
			if (false == beneath)
				++UnderTracks;
			beneath = true;
			parts.flush(true);
			continue;
		}
		beneath = false;
		if (state.bridges.empty())
		{
			lead_to(i / static_cast<double>(steps), stations.empty() ? 0.0 : stations[i]);
			continue;
		}
		// under a bridge the ground stays as it is, between the walls of its abutments: what's led to the road ends at them, square
		auto const station{stations[i]};
		auto const *bridge{bridge_at(state, stations.back(), station)};
		if (bridge != over && over != nullptr && over->to >= 0.f)
		{
			auto const wall{road_bridge::end_of(*over, stations.back()) - 0.5 * road_bridge::abutment_depth};
			lead_to(parameter_at(stations, wall), wall);
		}
		if (bridge != over && bridge != nullptr)
		{
			if (bridge->from > 0.f)
			{
				auto const wall{bridge->from + 0.5 * road_bridge::abutment_depth};
				lead_to(parameter_at(stations, wall), wall);
			}
			parts.flush(true);
		}
		over = bridge;
		if (bridge == nullptr)
			lead_to(i / static_cast<double>(steps), station);
	}
	parts.flush(false);
}

void RoadTool::shapeTerrain(bool const Remove)
{
	auto &tool{toolState};
	auto const pieces{roadsChosen()};
	if (pieces.empty())
	{
		tool.status = STR_C("Select a road, or tick all the roads");
		return;
	}
	services.terrain_history_step();
	if (Remove)
	{
		auto const removed{streamer.remove_modifiers(modifiers_of(pieces, streamer.modifiers()))};
		services.terrain_history_step();
		services.forget_ground();
		tool.status = format(STR_C("The terrain let go of the roads: %zu modifiers taken away. Ctrl+Z takes it back"), removed);
		return;
	}
	std::vector<heightmap::modifier> modifiers;
	std::size_t under_tracks{0}; // stretches left alone under the embankments of tracks
	// a road removed shapes nothing, what it shaped before goes with the rest below
	auto const bridges{BridgeDecks()};
	for (auto const *road : pieces)
		if (false == road->m_editorremoved)
			addModifiers(*road, bridges, modifiers, under_tracks);
	// the parts of before go first: the structures may be elsewhere now
	if (auto const old{modifiers_of(pieces, streamer.modifiers())}; false == old.empty())
		streamer.remove_modifiers(old);
	auto const count{modifiers.size()};
	streamer.modifiers(std::move(modifiers));
	services.terrain_history_step();
	services.forget_ground();
	tool.status = format(STR_C("The terrain shaped to the roads, pieces: %zu, slopes 1:%.2f. Ctrl+Z takes it back"), count, static_cast<double>(tool.bankgrade));
	if (under_tracks > 0)
		tool.status += "\n" + format(STR_C("Left alone under the embankments of tracks at %zu places: the road gets through there in a structure (below)"), under_tracks);
}

namespace
{

// a road crossing the formation of a track: where, the ways of both, the formation and its slopes there
struct track_crossing
{
	glm::dvec3 at; // on the axis of the road
	glm::dvec2 road; // its way seen from above, unit
	double grade{0.0}; // of the road along that way
	glm::dvec2 track; // the way of the track, unit
	double formation{0.0}; // height of the formation of the track there
	double half_width{3.5}; // of the formation
	double slope{1.5}; // run of its slopes for a metre of height
	double width{7.0}; // of the road with what's beside it
	std::vector<double> axes{0.0}; // of the tracks on the formation, from At across the track
	std::string name; // of the modifier of the track
};

glm::dvec2 flat2(glm::dvec3 const &V)
{
	return {V.x, V.z};
}

double cross2(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// the crossings lying side by side with the first one not taken yet, it among them: gathered one after another, each near one
// gathered already: three tracks side by side are one group too
std::vector<std::size_t> side_by_side(std::vector<track_crossing> const &Crossings, std::size_t const First, std::vector<bool> &Taken)
{
	std::vector members{First};
	Taken[First] = true;
	// the ones found on the way are looked around too
	std::size_t m{0};
	while (m < members.size())
	{
		for (std::size_t j = 0; j < Crossings.size(); ++j)
		{
			if (Taken[j])
				continue;
			auto const &a{Crossings[members[m]]};
			auto const &b{Crossings[j]};
			auto const parallel{std::abs(glm::dot(a.track, b.track)) > std::cos(glm::radians(12.0))};
			auto const close{glm::distance(flat2(a.at), flat2(b.at)) < 14.0};
			auto const level{std::abs(a.formation - b.formation) < 1.5};
			if (parallel && close && level)
			{
				members.push_back(j);
				Taken[j] = true;
			}
		}
		++m;
	}
	return members;
}

// the crossing standing for the whole group, the first of it moved and widened over the others
track_crossing merged_group(std::vector<track_crossing> const &Crossings, std::vector<std::size_t> const &Members)
{
	auto merged{Crossings[Members.front()]};
	if (Members.size() < 2)
		return merged;
	auto const across{glm::dvec2{-merged.track.y, merged.track.x}};
	auto const origin{flat2(merged.at)};
	double low{0.0};
	double high{0.0};
	std::vector<double> distances;
	for (auto const member : Members)
	{
		auto const d{glm::dot(flat2(Crossings[member].at) - origin, across)};
		distances.push_back(d);
		low = std::min(low, d);
		high = std::max(high, d);
		merged.formation = std::max(merged.formation, Crossings[member].formation);
	}
	// the middle on the road: the road crosses the line half way between the outer axes there
	auto const middle{0.5 * (low + high)};
	if (auto const way{glm::dot(merged.road, across)}; std::abs(way) > 1e-6)
	{
		auto const along{middle / way};
		merged.at += glm::dvec3{merged.road.x, merged.grade, merged.road.y} * along;
	}
	merged.axes.clear();
	for (auto const d : distances)
		merged.axes.push_back(d - middle);
	merged.half_width = 0.5 * (high - low) + Crossings[Members.front()].half_width;
	return merged;
}

// the crossings of the road with tracks lying side by side on one embankment (a modifier each) made one: the structure
// carries them all, its middle between the outer ones, the formation as wide as it is over all of them
std::vector<track_crossing> group_tracks(std::vector<track_crossing> const &Crossings)
{
	std::vector<track_crossing> result;
	std::vector<bool> taken(Crossings.size(), false);
	for (std::size_t i = 0; i < Crossings.size(); ++i)
	{
		if (taken[i])
			continue;
		result.push_back(merged_group(Crossings, side_by_side(Crossings, i, taken)));
	}
	return result;
}

// how far beside its axis what goes with the road reaches, the kerbs and the sides
double road_beside(road_node::state const &State)
{
	double beside{0.5};
	for (int side = 0; side < 2; ++side)
	{
		auto const &data{State.sides[side]};
		auto const extra{(State.kerbs[side] ? State.kerbwidth : 0.f) + (data.type != road_node::side_type::none ? data.width : 0.f)};
		beside = std::max(beside, 0.5 + static_cast<double>(extra));
	}
	return beside;
}

// the crossings of the stretch of the road from T0 to T1 with the tracks, added to Result where not there yet
void add_stretch_crossings(std::vector<track_crossing> &Result, road_node::state const &State, double const T0, double const T1, double const Beside,
                           std::vector<heightmap::modifier> const &Modifiers)
{
	auto const a{State.point(T0)};
	auto const b{State.point(T1)};
	auto const ra{flat2(a)};
	auto const rb{flat2(b)};
	auto const rd{rb - ra};
	if (glm::length(rd) < 1e-6)
		return;
	for (auto const &modifier : Modifiers)
	{
		if (modifier.name.rfind("road ", 0) == 0 || modifier.points.size() < 2)
			continue;
		for (std::size_t k = 0; k + 1 < modifier.points.size(); ++k)
		{
			auto const &p{modifier.points[k]};
			auto const &q{modifier.points[k + 1]};
			auto const td{q.position - p.position};
			auto const denominator{cross2(rd, td)};
			if (std::abs(denominator) < 1e-9)
				continue;
			auto const u{cross2(p.position - ra, td) / denominator}; // along the road
			auto const v{cross2(p.position - ra, rd) / denominator}; // along the track
			if (u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0)
				continue;
			track_crossing crossing;
			crossing.at = glm::mix(a, b, u);
			crossing.road = glm::normalize(rd);
			crossing.grade = (b.y - a.y) / glm::length(rd);
			crossing.track = glm::normalize(td);
			crossing.formation = p.formation + (q.formation - p.formation) * v;
			crossing.half_width = p.half_width + (q.half_width - p.half_width) * v;
			crossing.slope = std::max(0.5, modifier.slope);
			crossing.width = State.span(glm::mix(T0, T1, u)) + 2.0 * Beside;
			crossing.name = modifier.name;
			// the same crossing seen from two pieces, or two segments meeting at it
			if (std::ranges::none_of(Result, [&](track_crossing const &Other) { return glm::distance(flat2(Other.at), flat2(crossing.at)) < 1.0; }))
				Result.push_back(crossing);
		}
	}
}

std::vector<track_crossing> crossings_of(std::span<road_node *const> const Pieces, std::vector<heightmap::modifier> const &Modifiers)
{
	std::vector<track_crossing> result;
	for (auto const *road : Pieces)
	{
		auto const &state{road->definition()};
		auto const beside{road_beside(state)};
		int constexpr steps{64};
		for (int i = 0; i < steps; ++i)
		{
			auto const t0{i / static_cast<double>(steps)};
			auto const t1{(i + 1) / static_cast<double>(steps)};
			add_stretch_crossings(result, state, t0, t1, beside, Modifiers);
		}
	}
	return group_tracks(result);
}

} // namespace

namespace
{

// where the models of the structures of this scenery are written, and what they're called
struct structure_names
{
	std::string clean; // the key of the road as it may stand in the name of a file
	std::string prefix; // of the names of the models of the road
	std::string folder; // of the files, in the game folder
	std::string models; // the same as the model nodes give it, from models/
};

std::string file_safe(std::string Text)
{
	for (auto &letter : Text)
		if (false == std::isalnum(static_cast<unsigned char>(letter)))
			letter = '_';
	return Text;
}

} // namespace

// the folder is the scenery's own, so what's deleted from it is no other scenery's
std::string structures_folder()
{
	return "editor_structures/" + file_safe(std::filesystem::path{Global.SceneryFile}.stem().string()) + "/";
}

namespace
{

structure_names names_of(road_node const &Road)
{
	structure_names names;
	names.clean = file_safe(road_key(Road));
	names.prefix = std::string{structure_prefix} + names.clean + structureSeparator;
	names.models = structures_folder();
	names.folder = "models/" + names.models;
	return names;
}

// the piece of a road its structures are named by: the same whichever piece of it is shown in the profile window, as they're
// built for the whole road (the review of #721)
road_node const &namedPiece(std::span<road_node *const> const pieces, road_node const &shown)
{
	road_node const *named{&shown};
	auto key{road_key(shown)};
	for (auto const *piece : pieces)
		if (auto const pieceKey{road_key(*piece)}; pieceKey < key)
		{
			named = piece;
			key = pieceKey;
		}
	return *named;
}

// the outlines of the holes of a structure, kept in a file beside its model so they can be closed again
std::vector<std::vector<glm::dvec2>> read_holes(std::string const &Path)
{
	std::vector<std::vector<glm::dvec2>> holes;
	std::ifstream file{Path};
	std::string line;
	while (std::getline(file, line))
	{
		std::istringstream values{line};
		std::vector<glm::dvec2> outline;
		double x{0.0};
		double z{0.0};
		while (values >> x >> z)
			outline.emplace_back(x, z);
		if (outline.size() >= 3)
			holes.push_back(std::move(outline));
	}
	return holes;
}

// returns: false if they couldn't be written, told of in the log
bool write_holes(std::string const &Path, std::vector<std::vector<glm::dvec2>> const &Holes)
{
	std::ofstream file{Path};
	file.precision(3);
	file << std::fixed;
	for (auto const &outline : Holes)
	{
		for (auto const &p : outline)
			file << p.x << ' ' << p.y << ' ';
		file << '\n';
	}
	file.close();
	if (file.good())
		return true;
	ErrorLog("Editor: the outlines of the holes of a structure couldn't be written: " + Path);
	return false;
}

// the bytes of a file as a number, for a name which is the same for the same model
std::string content_name(std::string const &Path)
{
	std::ifstream file{Path, std::ios::binary};
	std::uint64_t hash{14695981039346656037ULL};
	char byte{0};
	while (file.get(byte))
	{
		hash ^= static_cast<unsigned char>(byte);
		hash *= 1099511628211ULL;
	}
	return std::format("{:016x}", hash);
}

// (the tool's settings are a private type of the editor, so they're taken as they come)
template <typename Settings>
crossing::options options_of(Settings const &Tool)
{
	crossing::options options;
	options.type = static_cast<crossing::kind>(std::clamp(Tool.structure_type, 0, static_cast<int>(crossing::kind::count) - 1));
	options.clearance = Tool.structure_clearance;
	options.width = Tool.structure_width;
	options.spans = Tool.structure_spans;
	options.fit = Tool.structure_fit;
	options.parapet = Tool.structure_parapet;
	options.tile = Tool.structure_tile;
	options.material = Tool.structure_material;
	options.steel = Tool.structure_steel;
	return options;
}

template <typename Settings>
crossing::site site_of(track_crossing const &Crossing, Settings const &Tool, terrain_streamer &Streamer)
{
	crossing::site site;
	site.at = Crossing.at;
	site.road = Crossing.road;
	site.grade = Crossing.grade;
	site.track = Crossing.track;
	site.formation = Crossing.formation;
	site.half_width = Crossing.half_width;
	site.slope = Crossing.slope;
	site.width = Crossing.width;
	site.axes = Crossing.axes;
	site.bench = 0.5 * Crossing.width + std::clamp(static_cast<double>(Tool.terrain_beside), 0.0, 20.0);
	site.bank = std::clamp(static_cast<double>(Tool.bankgrade), 0.25, 10.0);
	site.natural = [&Streamer](glm::dvec2 const &P, double &Height) {
		auto const *chunk{Streamer.terrain_at(P.x, P.y)};
		if (chunk == nullptr)
			return false;
		auto const &data{chunk->data()};
		Height = data.height_in(data.base.empty() ? data.heights : data.base, P.x, P.y);
		return true;
	};
	site.ground = [&Streamer](glm::dvec2 const &P, double &Height) { return Streamer.height_at(P.x, P.y, Height, true); };
	return site;
}

// why a structure wasn't built at a crossing
std::string refusal_of(track_crossing const &Crossing, crossing::result const &Made)
{
	if (Made.refused == crossing::refusal::along_track)
		return format(STR_C("%s: the road runs along the track there (under 20 degrees)"), Crossing.name.c_str());
	return format(STR_C("%s: not built. The formation is %.1f m over the road and this kind takes %.2f m of it under the formation, which leaves %.2f m of clearance; "
	                    "lower the road under the track by %.2f m, or choose a bridge with the track between its girders (it takes the least)"),
	              Crossing.name.c_str(), Crossing.formation - Crossing.at.y, Crossing.formation - Crossing.at.y - Made.room, Made.room, Made.short_by);
}

} // namespace

// the terrain shaped to the road of the selected piece taken away, for the ground to be what it is without it. returns: what shaped it
std::vector<heightmap::modifier> RoadTool::unleadSelected()
{
	auto const names{modifiers_of(editor_road::chain(*toolState.selected), streamer.modifiers())};
	std::vector<heightmap::modifier> taken;
	for (auto const &modifier : streamer.modifiers())
		if (std::ranges::find(names, modifier.name) != names.end())
			taken.push_back(modifier);
	if (taken.empty())
		return taken;
	services.terrain_history_step();
	streamer.remove_modifiers(names);
	services.terrain_history_step();
	services.forget_ground();
	return taken;
}

// the terrain shaped to the road again after unleadSelected(): the other pieces as they were, the selected one anew, with the slopes and
// the flat ground beside it which it had, whatever the panel is set to now
void RoadTool::leadBack(std::vector<heightmap::modifier> Taken)
{
	if (Taken.empty())
		return;
	auto &tool{toolState};
	auto const own{modifiers_of(std::vector<road_node *>{tool.selected}, Taken)};
	auto const mine = [&own](heightmap::modifier const &Modifier) { return std::ranges::find(own, Modifier.name) != own.end(); };
	// a piece which was on its bridge whole shaped nothing itself: the ones next to it tell how
	auto const like{std::ranges::find_if(Taken, mine)};
	auto const model{like != Taken.end() ? *like : Taken.front()};
	std::erase_if(Taken, mine);
	auto const chosen{std::pair{tool.terrain_beside, tool.terrain_grass}};
	tool.terrain_beside = beside_of(model, editor_road::chain(*tool.selected), tool.terrain_beside);
	tool.terrain_grass = false; // it was taken away as the road was led to first, or left on purpose
	std::vector<heightmap::modifier> made;
	std::size_t undertracks{0};
	addModifiers(*tool.selected, BridgeDecks(), made, undertracks);
	std::tie(tool.terrain_beside, tool.terrain_grass) = chosen;
	for (auto &modifier : made)
	{
		modifier.slope = model.slope;
		modifier.reach = model.reach;
		modifier.rounding = model.rounding;
		modifier.natural = model.natural;
		Taken.push_back(std::move(modifier));
	}
	services.terrain_history_step();
	streamer.modifiers(std::move(Taken));
	services.terrain_history_step();
	services.forget_ground();
}

void RoadTool::leadSelected()
{
	auto &tool{toolState};
	auto const every{tool.every_road};
	tool.every_road = false;
	shapeTerrain(false);
	tool.every_road = every;
}

std::size_t RoadTool::structuresRemove(std::vector<std::string> const &prefixes, std::string const &Folder)
{
	std::vector<TAnimModel *> old;
	for (auto *model : simulation::Instances.sequence())
		if (model != nullptr && std::ranges::any_of(prefixes, [model](std::string const &prefix) { return model->name().starts_with(prefix); }))
			old.push_back(model);
	if (old.empty())
		return 0;
	// the holes before the faces closed: the terrain's own step of the history takes that back
	for (auto const *model : old)
		for (auto const &outline : read_holes(Folder + model->name().substr(structure_prefix.size()) + ".holes"))
			streamer.cut_cells(outline, false);
	services.remove_models(old);
	return old.size();
}

TAnimModel *RoadTool::WriteStructure(std::string const &Folder, std::string const &Models, std::string const &Name, glm::dvec3 const &At, crossing::result const &Made, bool &HolesKept)
{
	std::error_code error;
	std::filesystem::create_directories(Folder, error);
	// written under the name its bytes give, so the same structure built again is the same file and nothing piles up
	auto const draft{Folder + Name + ".draft"};
	if (false == Made.mesh.write(draft, At))
		return nullptr;
	auto const base{Name + structureSeparator + content_name(draft)};
	std::filesystem::rename(draft, Folder + base + ".t3d", error);
	if (error)
	{
		std::filesystem::remove(draft, error);
		return nullptr;
	}
	// with the outlines of its holes beside it, so it can be taken away again
	HolesKept = write_holes(Folder + base + ".holes", Made.holes);
	auto *model{simulation::State.create_model("node 3000 0 none model 0 0 0 0 " + Models + base + ".t3d none endmodel", std::string{structure_prefix} + base, At)};
	if (model != nullptr)
		services.add_model(*model);
	return model;
}

void RoadTool::structureFilesCleanup()
{
	auto &tool{toolState};
	auto const folder{"models/" + structures_folder()};
	std::set<std::string, std::less<>> used;
	for (auto const *model : simulation::Instances.sequence())
		if (model != nullptr && model->name().starts_with(structure_prefix))
			used.insert(model->name().substr(structure_prefix.size()));
	// one put back by Ctrl+Z or Ctrl+Y is read from its file again
	for (auto const &name : services.history_names())
		if (name.starts_with(structure_prefix))
			used.insert(name.substr(structure_prefix.size()));
	std::size_t deleted{0};
	std::error_code error;
	std::vector<std::filesystem::path> unused;
	for (auto const &entry : std::filesystem::directory_iterator{folder, error})
	{
		auto const extension{entry.path().extension().string()};
		if ((extension == ".t3d" || extension == ".e3d" || extension == ".holes" || extension == ".deck" || extension == ".draft") && false == used.contains(entry.path().stem().string()))
			unused.push_back(entry.path());
	}
	for (auto const &path : unused)
		if (std::filesystem::remove(path, error))
			++deleted;
	tool.status = format(STR_C("Unused files of structures deleted: %zu (%s)"), deleted, folder.c_str());
}

namespace
{

// the reasons why crossings weren't built, one under another after what the note says already
void add_reasons(std::string &Note, std::vector<std::string> const &Reasons)
{
	for (auto const &reason : Reasons)
		Note += (Note.empty() ? "" : "\n") + reason;
}

// what the tool says once the structures are built: how many of how many, the ones built lower, how many refused
std::string built_status(std::size_t const Crossings, std::size_t const Built, std::vector<std::string> const &Lowered, std::size_t const Refused)
{
	std::string status;
	if (Crossings == 0)
		status = STR_C("The road crosses no formation of a track (no modifier of the terrain along a track under it)");
	else
		status = format(STR_C("Structures under the tracks: %zu built of %zu crossings. Ctrl+Z takes all of it back"), Built, Crossings);
	for (auto const &reason : Lowered)
		status += "\n" + reason;
	if (Refused > 0)
		status += "\n" + format(STR_P("%zu crossing not built, the reason is over the button", "%zu crossings not built, the reasons are over the button", Refused), Refused);
	return status;
}

} // namespace

void RoadTool::buildStructures(bool const Remove)
{
	auto &tool{toolState};
	if (tool.selected == nullptr)
		return;
	auto const pieces{editor_road::chain(*tool.selected)};
	// the structures are built for the whole road: named by one piece of it, whichever is shown, and the ones of every piece go
	// before they're built again (made before under another piece, they'd stay beside the new ones)
	auto const names{names_of(namedPiece(pieces, *tool.selected))};
	std::vector<std::string> prefixes{names.prefix};
	for (auto const *piece : pieces)
		prefixes.push_back(names_of(*piece).prefix);
	// all that follows is one step for Ctrl+Z: the terrain, the models taken away and the models made
	auto const before{services.history_room(12)};
	services.terrain_history_step();
	// the terrain led to the road goes first: the ground looked at is the embankment of the track, not the cutting the road
	// made through it; it's led again at the end, stopping at the structures
	auto const old{modifiers_of(pieces, streamer.modifiers())};
	auto const led{false == old.empty()};
	if (led)
		streamer.remove_modifiers(old);
	// the structures of before go, the holes of them closed
	auto const removed{structuresRemove(prefixes, names.folder)};
	if (Remove)
	{
		services.terrain_history_step();
		services.forget_ground();
		if (led)
			leadSelected();
		services.history_join_since(before);
		tool.status = format(STR_C("Structures under the tracks taken away: %zu, their holes closed. Ctrl+Z brings them back"), removed);
		return;
	}
	// the road's cutting led first through the land up to the feet of the embankments (not into them): the structures are fitted
	// to the ground as it will be, their wings ending where its slopes come down to the road
	if (led)
	{
		services.forget_ground();
		leadSelected();
	}
	auto const crossings{crossings_of(pieces, streamer.modifiers())};
	auto const options{options_of(tool)};
	std::vector<std::string> lowered;
	std::vector<std::string> refused;
	struct made_one
	{
		std::size_t number;
		glm::dvec3 at;
		std::string name;
		crossing::result made;
	};
	std::vector<made_one> made_ones;
	tool.structure_note.clear();
	// the ground raised over the structures is a touch-up over the formations of the tracks, kept over them
	auto const touchup{streamer.touch_up()};
	streamer.touch_up(true);
	for (std::size_t number = 0; number < crossings.size(); ++number)
	{
		auto const &c{crossings[number]};
		auto made{crossing::build(site_of(c, tool, streamer), options)};
		if (false == made.built)
		{
			refused.push_back(refusal_of(c, made));
			continue;
		}
		if (made.lowered)
			lowered.push_back(format(STR_C("%s: built with a clearance of %.2f m, the formation is too low over the road for %.2f m"), c.name.c_str(), made.clearance, options.clearance));
		// the holes by whole cells of the grid, the ground over the structure raised; the model is written once the road has led the
		// terrain to it again, with the ground of those cells round the holes in it, on the terrain's last heights
		for (auto const &outline : made.holes)
			streamer.cut_cells(outline, true);
		for (auto const &area : made.raise)
			raiseTerrain(area.outline, area.height);
		made_ones.emplace_back(number, c.at, c.name, std::move(made));
	}
	streamer.touch_up(touchup);
	services.terrain_history_step();
	services.forget_ground();
	// only this road led again, stopping at the holes before the faces
	if (led)
		leadSelected();
	std::vector<TAnimModel *> models;
	std::vector<std::string> unkept;
	for (auto &one : made_ones)
	{
		groundOfStructure(one.made);
		auto kept{true};
		auto *model{WriteStructure(names.folder, names.models, std::format("{}{}{}", names.clean, structureSeparator, one.number), one.at, one.made, kept)};
		if (model == nullptr)
		{
			refused.push_back(format(STR_C("%s: the model couldn't be written in %s"), one.name.c_str(), names.folder.c_str()));
			continue;
		}
		if (false == kept)
			unkept.push_back(format(STR_C("%s: the outlines of its holes couldn't be written in %s, so they won't be closed when it's taken away"), one.name.c_str(), names.folder.c_str()));
		models.push_back(model);
	}
	auto const built{models.size()};
	services.push_models_snapshot(models);
	services.history_join_since(before);
	add_reasons(tool.structure_note, refused);
	add_reasons(tool.structure_note, unkept);
	tool.status = built_status(crossings.size(), built, lowered, refused.size());
}

namespace
{

// the material covering most of the chunk; the first of the palette where the chunk isn't there or the material isn't in it
heightmap::layer_def dominant_layer(std::vector<heightmap::layer_def> const &Palette, editor_terrain const *Chunk)
{
	heightmap::layer_def layer{Palette.empty() ? heightmap::layer_def{"grass", 0.f} : Palette.front()};
	if (Chunk == nullptr)
		return layer;
	auto const &data{Chunk->data()};
	if (auto const index{data.layers[data.dominant_slot()]}; index != heightmap::no_layer && index < Palette.size())
		layer = Palette[index];
	return layer;
}

// the largest of the cells cut out and the material covering the most of them
struct cells_measure
{
	double largest_cell{0.0};
	std::string most_material;
};

cells_measure measure_cells(std::map<std::string, std::vector<crossing::ground_cell>, std::less<>> const &ByMaterial)
{
	cells_measure measure;
	std::size_t most_cells{0};
	for (auto const &[material, cells] : ByMaterial)
	{
		for (auto const &cell : cells)
			measure.largest_cell = std::max(measure.largest_cell, cell.size);
		if (cells.size() > most_cells)
		{
			most_cells = cells.size();
			measure.most_material = material;
		}
	}
	return measure;
}

// the earth heaped along the structure, a part of the model of its own
void add_earth(crossing::result &Made, std::vector<glm::dvec3> const &Earth, std::string const &Material, double const Tile)
{
	auto &part{Made.mesh.add("obsypka", Material)};
	structure::builder const heap{&part, Tile};
	for (std::size_t i = 0; i + 2 < Earth.size(); i += 3)
		heap.triangle(Earth[i], Earth[i + 1], Earth[i + 2], glm::dvec3{0.0, 1.0, 0.0});
}

// one word: the model's text splits the names of its parts on spaces
std::string ground_part_name(std::string const &Material)
{
	std::string name{"grunt_" + Material};
	for (auto &c : name)
		if (false == std::isalnum(static_cast<unsigned char>(c)) && c != '_')
			c = '_';
	return name;
}

// the ground of the cells of one material round the holes, a part of the model
void add_ground(crossing::result &Made, std::string const &Material, std::map<std::string, heightmap::layer_def, std::less<>> &LayerOf,
                std::vector<crossing::ground_cell> const &Cells)
{
	auto const triangles{crossing::ground_outside(Cells, Made.holes)};
	if (triangles.empty())
		return;
	auto const &layer{LayerOf[Material]};
	auto &part{Made.mesh.add(ground_part_name(Material), Material)};
	structure::builder const ground{&part, 8.0};
	// textured as the terrain is: metres from the corner of its pack along x and -z, turned and scaled as the palette says
	auto const size{layer.size > 0.f ? static_cast<double>(layer.size) : 8.0};
	auto const turn{glm::radians(static_cast<double>(layer.rotation))};
	auto const c{std::cos(turn)};
	auto const s{std::sin(turn)};
	for (std::size_t i = 0; i + 2 < triangles.size(); i += 3)
	{
		auto const before{part.points.size()};
		ground.triangle(triangles[i], triangles[i + 1], triangles[i + 2], glm::dvec3{0.0, 1.0, 0.0});
		for (auto j = before; j < part.points.size(); ++j)
		{
			auto const &p{part.points[j]};
			auto const pack{heightmap::pack_corner(heightmap::pack_of(heightmap::chunk_at(p.x, p.z)))};
			glm::dvec2 const coord{p.x - pack.x, -(p.z - pack.y)};
			part.uvs[j] = glm::vec2{static_cast<float>((c * coord.x + s * coord.y) / size), static_cast<float>((-s * coord.x + c * coord.y) / size)};
		}
	}
}

} // namespace

void RoadTool::groundOfStructure(crossing::result &Made)
{
	// the cells cut out under the holes, each once, by the material covering most of its chunk
	std::map<std::string, std::vector<crossing::ground_cell>, std::less<>> by_material;
	std::map<std::string, heightmap::layer_def, std::less<>> layer_of;
	std::set<std::tuple<int, int, long long, long long>> seen;
	auto const &palette{streamer.manifest().layers};
	for (auto const &outline : Made.holes)
		for (auto const &cell : streamer.cells_under(outline))
		{
			if (auto const key{std::make_tuple(cell.chunk.first, cell.chunk.second, std::llround(cell.low.x * 100.0), std::llround(cell.low.y * 100.0))}; false == seen.insert(key).second)
				continue;
			auto const layer{dominant_layer(palette, streamer.chunk(cell.chunk))};
			by_material[layer.material].emplace_back(cell.low, cell.size, cell.heights);
			layer_of[layer.material] = layer;
		}
	// the earth heaped along the structure (obsypka) over the edges of the cut: as wide as a cell's diagonal and more, so it
	// covers every cell cut out round the holes; the terrain's own material where no texture is chosen for it
	auto const [largest_cell, most_material]{measure_cells(by_material)};
	if (false == Made.skirts.empty())
	{
		auto const earth_material{toolState.structure_earth.empty() ? most_material : toolState.structure_earth};
		auto const reach{1.42 * std::max(largest_cell, 0.5) + 0.6};
		auto const ground = [this](glm::dvec2 const &P) {
			double height{0.0};
			streamer.height_at(P.x, P.y, height, true);
			return height;
		};
		auto const earth{crossing::skirt(Made.skirts, ground, reach)};
		if (false == earth.empty() && false == earth_material.empty())
			add_earth(Made, earth, earth_material, std::clamp(static_cast<double>(toolState.structure_tile), 0.25, 50.0));
	}
	for (auto const &[material, cells] : by_material)
		add_ground(Made, material, layer_of, cells);
}

void RoadTool::raiseTerrain(std::vector<glm::dvec2> const &Outline, double const Height)
{
	if (Outline.size() < 3)
		return;
	glm::dvec2 low{Outline.front()};
	glm::dvec2 high{Outline.front()};
	for (auto const &p : Outline)
	{
		low = glm::min(low, p);
		high = glm::max(high, p);
	}
	auto const inside = [&Outline](double const X, double const Z) {
		bool in{false};
		for (std::size_t i = 0, j = Outline.size() - 1; i < Outline.size(); j = i++)
		{
			auto const &a{Outline[i]};
			auto const &b{Outline[j]};
			if ((a.y > Z) != (b.y > Z) && X < (b.x - a.x) * (Z - a.y) / (b.y - a.y) + a.x)
				in = !in;
		}
		return in;
	};
	auto const target{static_cast<float>(Height)};
	streamer.reshape(low, high, [&inside, &target](double const X, double const Z, float &Ground) {
		if (Ground >= target || false == inside(X, Z))
			return false;
		Ground = target;
		return true;
	});
}

namespace
{

// the texture in the file, from the folder of the textures on, if one of the words is in its name
std::optional<std::string> texture_named(std::filesystem::directory_entry const &Entry, std::vector<char const *> const &Words, std::error_code &error)
{
	if (false == Entry.is_regular_file(error))
		return std::nullopt;
	if (auto const extension{Entry.path().extension().string()}; extension != ".dds" && extension != ".png" && extension != ".jpg" && extension != ".tga" && extension != ".mat")
		return std::nullopt;
	auto lower{Entry.path().stem().string()};
	std::ranges::transform(lower, lower.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
	if (std::ranges::none_of(Words, [&](char const *Word) { return lower.find(Word) != std::string::npos; }))
		return std::nullopt;
	return std::filesystem::relative(Entry.path(), "textures", error).replace_extension().generic_string();
}

} // namespace

void RoadTool::structureTexturesSearch(bool const Earth)
{
	auto &tool{toolState};
	auto &found{Earth ? tool.earth_textures : tool.structure_textures};
	found.clear();
	std::vector<char const *> const walls{"beton", "concrete", "cegl", "cegł", "brick", "kamien", "kamień", "stone", "mur", "wall", "wiadukt", "most", "tunel", "przyczol"};
	std::vector<char const *> const earths{"ziemi", "ziemia", "zwir", "żwir", "kamien", "kamień", "grunt", "gravel", "soil", "dirt", "earth", "stone", "tluczen", "tłucz", "piach", "piasek", "sand"};
	auto const &words{Earth ? earths : walls};
	std::error_code error;
	std::filesystem::recursive_directory_iterator it{"textures", std::filesystem::directory_options::skip_permission_denied, error};
	std::filesystem::recursive_directory_iterator const end;
	while (it != end && false == static_cast<bool>(error) && found.size() < 400)
	{
		if (auto const texture{texture_named(*it, words, error)}; texture.has_value() && std::ranges::find(found, *texture) == found.end())
			found.push_back(*texture);
		it.increment(error);
	}
	std::ranges::sort(found);
	tool.status = format(Earth ? STR_C("Textures of earth found: %zu") : STR_C("Textures of walls found: %zu"), found.size());
}


void RoadTool::renderStructurePreview(crossing::options const &Options)
{
	structure_preview(Options);
}

namespace
{

// a line of text edited in place
void text_field(char const *Label, std::string &Text)
{
	std::array<char, 256> buffer{};
	Text.copy(buffer.data(), buffer.size() - 1);
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::InputText(Label, buffer.data(), buffer.size()))
		Text = buffer.data();
}

// one of the textures found chosen from a list beside the field
void texture_choice(char const *Id, std::vector<std::string> const &Found, std::string &Chosen)
{
	ImGui::SameLine();
	if (false == ImGui::BeginCombo(Id, nullptr, ImGuiComboFlags_NoPreview))
		return;
	if (Found.empty())
		ImGui::TextDisabled("%s", STR_C("Look for them first"));
	for (auto const &entry : Found)
		if (ImGui::Selectable(entry.c_str(), entry == Chosen))
			Chosen = entry;
	ImGui::EndCombo();
}

} // namespace

void RoadTool::onProfile(road_node *Road, std::function<void()> const &What)
{
	auto *const before{toolState.selected};
	toolState.selected = Road;
	What();
	toolState.selected = before;
	profileSample();
}

void RoadTool::renderTerrainOptions(road_node *Road)
{
	auto &tool{toolState};
	ImGui::SeparatorText(STR_C("Terrain##roadprofile"));
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Bank slope 1:n"), &tool.bankgrade, 0.25f, 0.5f, "%.2f"))
		tool.bankgrade = std::clamp(tool.bankgrade, 0.25f, 10.0f);
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputFloat(STR_C("Flat ground past the road (m)##roadterrain"), &tool.terrain_beside, 0.25f, 1.0f, "%.2f"))
		tool.terrain_beside = std::clamp(tool.terrain_beside, 0.0f, 20.0f);
	item_tooltip(STR_C("The ground is levelled wider than the road by this much either side, then the slopes begin: the edges of the road don't hang over them"));
	ImGui::Checkbox(STR_C("Take the grass from under the road##roadterrain"), &tool.terrain_grass);
	item_tooltip(STR_C("The grass grown on the terrain is taken away under the surface of the road and what's built beside it, so it doesn't stand out of the asphalt"));
	ImGui::Checkbox(STR_C("All the roads of the scenery##roadterrain"), &tool.every_road);
	if (ImGui::Button(STR_C("Lead the terrain to the road")))
		onProfile(Road, [this]() { shapeTerrain(false); });
	item_tooltip(STR_C("The terrain made flat under the roadway and its sides, with slopes of the grade set for the banks (1:n) down or up to the ground around, "
	                   "rough as the natural slopes of the track bed are set. It follows the road when it's led again. Ctrl+Z takes it back"));
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Let go##roadterrain")))
		onProfile(Road, [this]() { shapeTerrain(true); });
	item_tooltip(STR_C("The terrain no longer shaped by the road (of the selected one, or of all of them). The grass taken from under the road isn't grown again; Ctrl+Z brings it back"));
}

void RoadTool::renderStructureKind()
{
	auto &tool{toolState};
	std::array<char const *, 8> const types{STR_C("Pipe of corrugated steel"),
	                                        STR_C("Box culvert (reinforced concrete)"),
	                                        STR_C("Masonry arch (stone, brick)"),
	                                        STR_C("Frame viaduct (reinforced concrete)"),
	                                        STR_C("Slab of encased steel beams on abutments"),
	                                        STR_C("Deck plate girders, the track over them"),
	                                        STR_C("Through plate girders, the track between them"),
	                                        STR_C("Through truss, the track between the trusses")};
	std::array<float, 8> const clearances{3.5f, 3.5f, 4.7f, 4.7f, 4.7f, 4.7f, 4.7f, 4.7f};
	ImGui::SetNextItemWidth(260.0f);
	if (ImGui::Combo(STR_C("Kind##structure"), &tool.structure_type, types.data(), static_cast<int>(types.size())))
		tool.structure_clearance = clearances[static_cast<std::size_t>(std::clamp(tool.structure_type, 0, 7))];
	// how much of the height over the road the kind takes under the formation: the bridges with the track between the girders the least
	auto const span{tool.structure_width > 0.5f ? static_cast<double>(tool.structure_width) : 8.0};
	ImGui::TextDisabled(STR_C("Takes %.2f m under the formation over the clearance"), crossing::depth_under(static_cast<crossing::kind>(std::clamp(tool.structure_type, 0, 7)), span));
	item_tooltip(STR_C("Where the road crosses the formation of a track (its modifier of the terrain). Under the embankment (a pipe, a box culvert, an arch, "
	                   "a frame, a slab): faces where the slopes come down to them, wings along the slopes, the ground over them raised to cover them. "
	                   "Bridges (deck or through plate girders, a truss): the embankment cut away between the abutments, the deck on bearings. "
	                   "Every edge of the cut ground lies inside a wall or a wing, the opening has a floor of its own"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputFloat(STR_C("Clearance over the road (m)##structure"), &tool.structure_clearance, 0.1f, 0.5f, "%.2f");
	tool.structure_clearance = std::clamp(tool.structure_clearance, 1.5f, 12.0f);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputFloat(STR_C("Width of the opening (m)##structure"), &tool.structure_width, 0.5f, 1.0f, tool.structure_width > 0.5f ? "%.1f" : STR_C("as the road"));
	tool.structure_width = std::max(0.0f, tool.structure_width);
	item_tooltip(STR_C("Between the walls; 0: the road with its shoulders and kerbs, half a metre more"));
	ImGui::Checkbox(STR_C("As high as fits where the clearance doesn't##structure"), &tool.structure_fit);
	item_tooltip(STR_C("Where the formation of the track isn't high enough over the road for the clearance set, the structure is built with the clearance there's room for (2.5 m at least) and says so, instead of being refused"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderInt(STR_C("Spans##structure"), &tool.structure_spans, 1, 6);
	item_tooltip(STR_C("More than one: piers stand between the spans, the width set shared by the spans and the piers; set the width for what's crossed, a road and a river beside it. A span narrower than 2 m isn't made"));
	std::array<char const *, 4> const parapets{STR_C("As the kind has it##parapet"), STR_C("Nothing##parapet"), STR_C("Railing (steel)##parapet"), STR_C("Wall##parapet")};
	ImGui::SetNextItemWidth(160.0f);
	ImGui::Combo(STR_C("On top of the faces##structure"), &tool.structure_parapet, parapets.data(), static_cast<int>(parapets.size()));
	item_tooltip(STR_C("What stands over each face along the track: an arch has a wall of its masonry, a viaduct and a span of girders a railing of steel, a culvert nothing"));
}

void RoadTool::RenderStructureTextures()
{
	auto &tool{toolState};
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputFloat(STR_C("Texture repeats every (m)##structure"), &tool.structure_tile, 0.25f, 1.0f, "%.2f");
	tool.structure_tile = std::clamp(tool.structure_tile, 0.25f, 50.0f);
	item_tooltip(STR_C("Lower lays the texture denser on the walls, higher stretches it"));
	text_field(STR_C("Texture##structure"), tool.structure_material);
	texture_choice("##structuretextures", tool.structure_textures, tool.structure_material);
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Look for textures##structure")))
		structureTexturesSearch(false);
	item_tooltip(STR_C("Textures under textures/ with concrete, brick, stone or wall in the name; one texture covers the whole structure"));
	text_field(STR_C("Texture of the steel##structure"), tool.structure_steel);
	item_tooltip(STR_C("Of the girders, the railings and the tube; empty: a plain dark colour with no texture"));
	text_field(STR_C("Texture of the earth##structure"), tool.structure_earth);
	texture_choice("##structureearths", tool.earth_textures, tool.structure_earth);
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Look for textures##earth")))
		structureTexturesSearch(true);
	item_tooltip(STR_C("The earth heaped along the wings and the cornices, over the edges where the terrain is cut, down into the terrain round about; "
	                   "textures with earth, gravel, stone or soil in the name. Empty: the material of the terrain there"));
}

void RoadTool::renderStructureOptions(road_node *Road)
{
	auto const &tool{toolState};
	ImGui::SeparatorText(STR_C("Structure under the track##roadprofile"));
	ImGui::BeginGroup();
	renderStructureKind();
	RenderStructureTextures();
	ImGui::EndGroup();
	ImGui::SameLine();
	crossing::options shown;
	shown.type = static_cast<crossing::kind>(std::clamp(tool.structure_type, 0, static_cast<int>(crossing::kind::count) - 1));
	shown.clearance = tool.structure_clearance;
	shown.width = tool.structure_width;
	shown.spans = tool.structure_spans;
	shown.fit = tool.structure_fit;
	shown.parapet = tool.structure_parapet;
	renderStructurePreview(shown);
	if (ImGui::Button(STR_C("Build the structures under the tracks")))
		onProfile(Road, [this]() { buildStructures(false); });
	item_tooltip(STR_C("At every crossing of this road with the formation of a track, where the road runs under it at the height set in the profile. "
	                   "The structures of the road built before are taken away first. Ctrl+Z takes all of it back, the models and the terrain"));
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Take them away##structure")))
		onProfile(Road, [this]() { buildStructures(true); });
	item_tooltip(STR_C("The structures of this road taken away and the holes before their faces closed. The cells of the terrain round them are closed whole, holes cut there by hand too. Ctrl+Z brings them back"));
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete unused files##structure")))
		structureFilesCleanup();
	item_tooltip(STR_C("Deletes the model files of structures in the folder of this scenery which no model in it uses any more. "
	                   "The files of the structures Ctrl+Z or Ctrl+Y can still bring back stay"));
	if (false == tool.structure_note.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.3f, 1.0f)), "%s", tool.structure_note.c_str());
}
