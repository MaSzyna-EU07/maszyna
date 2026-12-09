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
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorCrossing.hpp"
#include "editor/editorStructure.hpp"
#include "scene/heightmapterrain.h"
#include "utilities/translation.h"
#include "world/Road.h"
#include "simulation/simulation.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <tuple>
#include "model/AnimModel.h"

namespace
{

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
	auto const key{format("%d %.2f %.2f %d %d %d", static_cast<int>(Options.type), Options.clearance, Options.width, Options.spans, Options.parapet, Options.fit ? 1 : 0)};
	if (key != made_for)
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
	std::sort(drawn.begin(), drawn.end(), [](shown const &A, shown const &B) { return A.depth > B.depth; });
	draw->PushClipRect(corner, ImVec2{corner.x + size.x, corner.y + size.y}, true);
	for (auto const &one : drawn)
		draw->AddTriangleFilled(one.points[0], one.points[1], one.points[2], one.colour);
	draw->PopClipRect();
}

} // namespace

void editor_mode::road_terrain(bool const Remove)
{
	auto &tool{m_roadtool};
	std::vector<road_node *> pieces;
	if (tool.every_road)
	{
		for (auto *road : simulation::Roads.sequence())
			if (road != nullptr)
				pieces.push_back(road);
	}
	else if (tool.selected != nullptr)
		pieces = editor_road::chain(*tool.selected);
	if (pieces.empty())
	{
		tool.status = STR_C("Select a road, or tick all the roads");
		return;
	}
	auto const name_of = [](road_node const *Road) { return "road " + (Road->name().empty() ? std::to_string(reinterpret_cast<std::uintptr_t>(Road)) : Road->name()); };
	terrain_history_step();
	if (Remove)
	{
		std::vector<std::string> names;
		for (auto const *road : pieces)
		{
			names.push_back(name_of(road));
			for (auto const &modifier : m_streamer.modifiers())
				if (modifier.name.rfind(name_of(road) + " #", 0) == 0)
					names.push_back(modifier.name);
		}
		auto const removed{m_streamer.remove_modifiers(names)};
		terrain_history_step();
		forget_ground();
		tool.status = format(STR_C("The terrain let go of the roads: %zu modifiers taken away. Ctrl+Z takes it back"), removed);
		return;
	}
	std::vector<heightmap::modifier> modifiers;
	std::size_t under_tracks{0}; // stretches left alone under the embankments of tracks
	auto const bench{std::clamp(static_cast<double>(tool.terrain_beside), 0.0, 20.0)};
	for (auto const *road : pieces)
	{
		auto const &state{road->definition()};
		heightmap::modifier modifier;
		modifier.name = name_of(road);
		modifier.slope = std::clamp(static_cast<double>(tool.bankgrade), 0.25, 10.0);
		modifier.reach = 40.0;
		modifier.rounding = 1.0;
		modifier.natural = m_natural;
		// past the roadway: the kerbs and what lies beside it, then the bench of flat earth set, so the grade line of the ground
		// is wider than the road and its edges don't hang over the slope
		double built{0.0};
		for (int side = 0; side < 2; ++side)
		{
			auto const &data{state.sides[side]};
			auto const extra{(state.kerbs[side] ? state.kerbwidth : 0.f) + (data.type != road_node::side_type::none ? data.width : 0.f)};
			built = std::max(built, static_cast<double>(extra));
		}
		auto const beside{built + bench};
		glm::dvec3 previous{state.point(0.0)};
		double length{0.0};
		for (int i = 1; i <= 32; ++i)
		{
			auto const point{state.point(i / 32.0)};
			length += glm::length(glm::dvec2{point.x - previous.x, point.z - previous.z});
			previous = point;
		}
		auto const steps{std::clamp(static_cast<int>(std::ceil(length / 2.0)), 2, 2000)};
		// a stretch in a tunnel (a hole in the ground over the road) is left alone: the modifier is cut in two there, the
		// embankment over the road stays; each part ends square at the portal
		int part{0};
		auto const flush = [&](bool const Into) {
			if (modifier.points.size() >= 2)
			{
				auto piece{modifier};
				piece.name = part == 0 ? modifier.name : modifier.name + " #" + std::to_string(part);
				piece.open_end = Into;
				modifiers.push_back(std::move(piece));
				++part;
			}
			modifier.points.clear();
			modifier.open_start = Into;
		};
		glm::dvec2 low{state.point(0.0).x, state.point(0.0).z};
		auto high{low};
		std::vector<glm::dvec2> left;
		std::vector<glm::dvec2> right;
		for (int i = 0; i <= steps; ++i)
		{
			auto const t{i / static_cast<double>(steps)};
			auto const point{state.point(t)};
			low = glm::min(low, glm::dvec2{point.x, point.z});
			high = glm::max(high, glm::dvec2{point.x, point.z});
			auto const tangent{state.tangent(t)};
			if (glm::dvec2 across{tangent.z, -tangent.x}; glm::length(across) > 1e-9)
			{
				across = glm::normalize(across) * (0.5 * state.span(t) + built + 0.25);
				left.push_back(glm::dvec2{point.x, point.z} + across);
				right.push_back(glm::dvec2{point.x, point.z} - across);
			}
		}
		// the grass of the terrain goes from under the surface and what's built beside it
		if (tool.terrain_grass && left.size() >= 2)
		{
			auto outline{left};
			outline.insert(outline.end(), right.rbegin(), right.rend());
			m_streamer.grass(outline, 0, true);
		}
		auto const formations{formations_near(m_streamer.modifiers(), low - glm::dvec2{80.0}, high + glm::dvec2{80.0})};
		// where along the road the ground is cut out (a structure's opening) and where it's the embankment of a track
		std::vector<char> holed(static_cast<std::size_t>(steps) + 1, 0), under(static_cast<std::size_t>(steps) + 1, 0);
		for (int i = 0; i <= steps; ++i)
		{
			auto const point{state.point(i / static_cast<double>(steps))};
			auto const *chunk{m_streamer.terrain_at(point.x, point.z)};
			holed[i] = chunk != nullptr && chunk->data().hole_at(point.x, point.z) ? 1 : 0;
			under[i] = holed[i] == 0 && under_formation(formations, point) ? 1 : 0;
		}
		// a stretch under the embankment reaching a structure's opening is the way out of it: the cutting goes on up to the
		// opening, so no bank of the embankment is left across the road between the ends of the wings and the cutting
		for (int i = 0; i <= steps;)
		{
			if (under[i] == 0)
			{
				++i;
				continue;
			}
			auto j{i};
			while (j <= steps && under[j] != 0)
				++j;
			// an opening at one end only: between the faces of a buried structure (an opening at both ends) the embankment
			// stays over it
			auto const before{i > 0 && holed[i - 1] != 0};
			auto const after{j <= steps && holed[j] != 0};
			// and never under the top of the embankment: a stretch from a structure's opening going on under the track is the
			// structure itself (its other opening missed between two points of the road, a short wing on a skew one)
			auto crosses{false};
			for (auto k = i; k < j && false == crosses; ++k)
				crosses = under_formation(formations, state.point(k / static_cast<double>(steps)), true);
			auto const reaches{before != after && false == crosses};
			if (reaches)
				std::fill(under.begin() + i, under.begin() + j, 0);
			i = j;
		}
		auto beneath{false};
		for (int i = 0; i <= steps; ++i)
		{
			auto const t{i / static_cast<double>(steps)};
			auto const point{state.point(t)};
			if (holed[i] != 0)
			{
				flush(true);
				continue;
			}
			// under the embankment of a track the ground stays the track's, also between the faces of a structure built there:
			// the cutting of the road ends square at the foot of the embankment
			if (under[i] != 0)
			{
				if (false == beneath)
					++under_tracks;
				beneath = true;
				flush(true);
				continue;
			}
			beneath = false;
			// just under the surface, so the ground doesn't show through the road
			modifier.points.push_back({{point.x, point.z}, point.y - 0.05, 0.5 * state.span(t) + beside});
		}
		flush(false);
	}
	{
		// the parts of before go first: the tunnels may be elsewhere now
		std::vector<std::string> old;
		for (auto const *road : pieces)
			for (auto const &modifier : m_streamer.modifiers())
				if (modifier.name == name_of(road) || modifier.name.rfind(name_of(road) + " #", 0) == 0)
					old.push_back(modifier.name);
		if (false == old.empty())
			m_streamer.remove_modifiers(old);
	}
	auto const count{modifiers.size()};
	m_streamer.modifiers(std::move(modifiers));
	terrain_history_step();
	forget_ground();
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
		std::vector<std::size_t> members{i};
		taken[i] = true;
		// gathered one after another, each near one gathered already: three tracks side by side are one group too
		for (std::size_t m = 0; m < members.size(); ++m)
			for (std::size_t j = 0; j < Crossings.size(); ++j)
			{
				if (taken[j])
					continue;
				auto const &a{Crossings[members[m]]};
				auto const &b{Crossings[j]};
				auto const parallel{std::abs(glm::dot(a.track, b.track)) > std::cos(glm::radians(12.0))};
				auto const close{glm::distance(flat2(a.at), flat2(b.at)) < 14.0};
				auto const level{std::abs(a.formation - b.formation) < 1.5};
				if (parallel && close && level)
				{
					members.push_back(j);
					taken[j] = true;
				}
			}
		auto merged{Crossings[i]};
		if (members.size() > 1)
		{
			auto const across{glm::dvec2{-merged.track.y, merged.track.x}};
			auto const origin{flat2(merged.at)};
			double low{0.0};
			double high{0.0};
			std::vector<double> distances;
			for (auto const member : members)
			{
				auto const d{glm::dot(flat2(Crossings[member].at) - origin, across)};
				distances.push_back(d);
				low = std::min(low, d);
				high = std::max(high, d);
				merged.formation = std::max(merged.formation, Crossings[member].formation);
			}
			// the middle on the road: the road crosses the line half way between the outer axes there
			auto const middle{0.5 * (low + high)};
			auto const way{glm::dot(merged.road, across)};
			if (std::abs(way) > 1e-6)
			{
				auto const along{middle / way};
				merged.at += glm::dvec3{merged.road.x, merged.grade, merged.road.y} * along;
			}
			merged.axes.clear();
			for (auto const d : distances)
				merged.axes.push_back(d - middle);
			merged.half_width = 0.5 * (high - low) + Crossings[i].half_width;
		}
		result.push_back(merged);
	}
	return result;
}

std::vector<track_crossing> crossings_of(std::vector<road_node *> const &Pieces, std::vector<heightmap::modifier> const &Modifiers)
{
	std::vector<track_crossing> result;
	for (auto const *road : Pieces)
	{
		auto const &state{road->definition()};
		double beside{0.5};
		for (int side = 0; side < 2; ++side)
		{
			auto const &data{state.sides[side]};
			auto const extra{(state.kerbs[side] ? state.kerbwidth : 0.f) + (data.type != road_node::side_type::none ? data.width : 0.f)};
			beside = std::max(beside, 0.5 + static_cast<double>(extra));
		}
		int constexpr steps{64};
		for (int i = 0; i < steps; ++i)
		{
			auto const t0{i / static_cast<double>(steps)};
			auto const t1{(i + 1) / static_cast<double>(steps)};
			auto const a{state.point(t0)};
			auto const b{state.point(t1)};
			auto const ra{flat2(a)};
			auto const rb{flat2(b)};
			auto const rd{rb - ra};
			if (glm::length(rd) < 1e-6)
				continue;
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
					crossing.width = state.span(glm::mix(t0, t1, u)) + 2.0 * beside;
					crossing.name = modifier.name;
					// the same crossing seen from two pieces, or two segments meeting at it
					if (std::none_of(result.begin(), result.end(), [&](track_crossing const &Other) { return glm::distance(flat2(Other.at), flat2(crossing.at)) < 1.0; }))
						result.push_back(crossing);
				}
			}
		}
	}
	return group_tracks(result);
}

} // namespace

void editor_mode::road_structures(bool const Remove)
{
	auto &tool{m_roadtool};
	if (tool.selected == nullptr)
		return;
	auto const pieces{editor_road::chain(*tool.selected)};
	auto const name_of = [](road_node const *Road) { return "road " + (Road->name().empty() ? std::to_string(reinterpret_cast<std::uintptr_t>(Road)) : Road->name()); };
	std::string clean{name_of(tool.selected)};
	for (auto &c : clean)
		if (false == std::isalnum(static_cast<unsigned char>(c)))
			c = '_';
	auto const prefix{"obiekt " + clean + "_"};
	std::string const folder{"models/kabina_obiekty/"};
	terrain_history_step();
	// the terrain led to the road goes first: the ground looked at is the embankment of the track, not the cutting the road
	// made through it; it's led again at the end, stopping at the structures
	bool led{false};
	{
		std::vector<std::string> old;
		for (auto const *road : pieces)
			for (auto const &modifier : m_streamer.modifiers())
				if (modifier.name == name_of(road) || modifier.name.rfind(name_of(road) + " #", 0) == 0)
					old.push_back(modifier.name);
		if (false == old.empty())
		{
			m_streamer.remove_modifiers(old);
			led = true;
		}
	}
	// the tunnels of the earlier versions of the editor (cut where the ground was over the road, "tunel road ..."): their models
	// go, and the holes along the road are closed
	{
		std::vector<TAnimModel *> old;
		for (auto *model : simulation::Instances.sequence())
			if (model != nullptr && model->name().rfind("tunel " + name_of(tool.selected).substr(0, 5), 0) == 0)
				for (auto const *road : pieces)
					if (model->name().rfind("tunel " + name_of(road) + " ", 0) == 0)
					{
						old.push_back(model);
						break;
					}
		if (false == old.empty())
		{
			for (auto *model : old)
			{
				if (m_node == model)
				{
					m_node = nullptr;
					ui()->set_node(nullptr);
				}
				erase_model(model);
			}
			for (auto const *road : pieces)
			{
				auto const &state{road->definition()};
				int constexpr steps{64};
				std::vector<glm::dvec2> left, right;
				for (int i = 0; i <= steps; ++i)
				{
					auto const t{i / static_cast<double>(steps)};
					auto const point{state.point(t)};
					auto const tangent{state.tangent(t)};
					glm::dvec2 across{tangent.z, -tangent.x};
					if (glm::length(across) < 1e-9)
						continue;
					across = glm::normalize(across) * (0.5 * state.span(t) + 6.0);
					left.push_back(glm::dvec2{point.x, point.z} + across);
					right.push_back(glm::dvec2{point.x, point.z} - across);
				}
				std::vector<glm::dvec2> outline{left};
				outline.insert(outline.end(), right.rbegin(), right.rend());
				if (outline.size() >= 3)
					m_streamer.cut(outline, false);
			}
		}
	}
	// the structures of before go, the holes of them closed
	std::size_t removed{0};
	{
		std::vector<TAnimModel *> old;
		for (auto *model : simulation::Instances.sequence())
			if (model != nullptr && model->name().rfind(prefix, 0) == 0)
				old.push_back(model);
		for (auto *model : old)
		{
			auto const base{model->name().substr(std::string{"obiekt "}.size())};
			std::ifstream holes{folder + base + ".dziura"};
			std::string line;
			while (std::getline(holes, line))
			{
				std::istringstream values{line};
				std::vector<glm::dvec2> outline;
				double x;
				double z;
				while (values >> x >> z)
					outline.emplace_back(x, z);
				if (outline.size() >= 3)
				{
					// cut by whole cells since nr 172, by the outline before: closing the cells closes either
					m_streamer.cut_cells(outline, false);
					m_streamer.cut(outline, false);
				}
			}
			if (m_node == model)
			{
				m_node = nullptr;
				ui()->set_node(nullptr);
			}
			erase_model(model);
			++removed;
		}
	}
	if (Remove)
	{
		terrain_history_step();
		forget_ground();
		if (led)
		{
			auto const every{tool.every_road};
			tool.every_road = false;
			road_terrain(false);
			tool.every_road = every;
		}
		tool.status = format(STR_C("Structures under the tracks taken away: %zu, their holes closed. Ctrl+Z brings the terrain back"), removed);
		return;
	}

	// the road's cutting led first through the land up to the feet of the embankments (not into them): the structures are fitted
	// to the ground as it will be, their wings ending where its slopes come down to the road
	if (led)
	{
		forget_ground();
		auto const every{tool.every_road};
		tool.every_road = false;
		road_terrain(false);
		tool.every_road = every;
	}
	auto const crossings{crossings_of(pieces, m_streamer.modifiers())};
	crossing::options options;
	options.type = static_cast<crossing::kind>(std::clamp(tool.structure_type, 0, static_cast<int>(crossing::kind::count) - 1));
	options.clearance = tool.structure_clearance;
	options.width = tool.structure_width;
	options.spans = tool.structure_spans;
	options.fit = tool.structure_fit;
	options.parapet = tool.structure_parapet;
	options.tile = tool.structure_tile;
	options.material = tool.structure_material;
	options.steel = tool.structure_steel;
	std::vector<std::string> lowered;
	std::vector<std::string> refused;
	std::size_t built{0};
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
	auto const touchup{m_streamer.touch_up()};
	m_streamer.touch_up(true);
	for (std::size_t number = 0; number < crossings.size(); ++number)
	{
		auto const &c{crossings[number]};
		crossing::site site;
		site.at = c.at;
		site.road = c.road;
		site.grade = c.grade;
		site.track = c.track;
		site.formation = c.formation;
		site.half_width = c.half_width;
		site.slope = c.slope;
		site.width = c.width;
		site.axes = c.axes;
		site.bench = 0.5 * c.width + std::clamp(static_cast<double>(tool.terrain_beside), 0.0, 20.0);
		site.bank = std::clamp(static_cast<double>(tool.bankgrade), 0.25, 10.0);
		site.natural = [this](glm::dvec2 const &P, double &Height) {
			auto const *chunk{m_streamer.terrain_at(P.x, P.y)};
			if (chunk == nullptr)
				return false;
			auto const &data{chunk->data()};
			Height = data.height_in(data.base.empty() ? data.heights : data.base, P.x, P.y);
			return true;
		};
		site.ground = [this](glm::dvec2 const &P, double &Height) { return m_streamer.height_at(P.x, P.y, Height, true); };
		auto made{crossing::build(site, options)};
		if (false == made.built)
		{
			if (made.refused == crossing::refusal::along_track)
				refused.push_back(format(STR_C("%s: the road runs along the track there (under 20 degrees)"), c.name.c_str()));
			else
				refused.push_back(format(STR_C("%s: not built. The formation is %.1f m over the road and this kind takes %.2f m of it under the formation, which leaves %.2f m of clearance; "
				                               "lower the road under the track by %.2f m, or choose a bridge with the track between its girders (it takes the least)"),
				                         c.name.c_str(), c.formation - c.at.y, c.formation - c.at.y - made.room, made.room, made.short_by));
			continue;
		}
		if (made.lowered)
			lowered.push_back(format(STR_C("%s: built with a clearance of %.2f m, the formation is too low over the road for %.2f m"), c.name.c_str(), made.clearance, options.clearance));
		// the holes by whole cells of the grid, the ground over the structure raised; the model is written once the road has led the
		// terrain to it again, with the ground of those cells round the holes in it, on the terrain's last heights
		for (auto const &outline : made.holes)
			m_streamer.cut_cells(outline, true);
		for (auto const &area : made.raise)
			raise_terrain(area.outline, area.height);
		made_ones.emplace_back(number, c.at, c.name, std::move(made));
	}
	m_streamer.touch_up(touchup);
	terrain_history_step();
	forget_ground();
	if (led)
	{
		// only this road led again, stopping at the holes before the faces
		auto const every{tool.every_road};
		tool.every_road = false;
		road_terrain(false);
		tool.every_road = every;
	}
	for (auto &one : made_ones)
	{
		ground_of_structure(one.made);
		// written with the outlines of its holes beside it, so it can be taken away again
		auto const stamp{std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count()};
		auto const base{clean + "_" + std::to_string(one.number) + "_" + std::to_string(stamp)};
		std::error_code error;
		std::filesystem::create_directories(folder, error);
		{
			std::ofstream file{folder + base + ".dziura"};
			file.precision(3);
			file << std::fixed;
			for (auto const &outline : one.made.holes)
			{
				for (auto const &p : outline)
					file << p.x << ' ' << p.y << ' ';
				file << '\n';
			}
		}
		if (false == one.made.mesh.write(folder + base + ".t3d", one.at))
		{
			refused.push_back(format(STR_C("%s: the model couldn't be written in %s"), one.name.c_str(), folder.c_str()));
			continue;
		}
		simulation::State.create_model("node 3000 0 none model 0 0 0 0 kabina_obiekty/" + base + ".t3d none endmodel", "obiekt " + base, one.at);
		++built;
	}
	if (false == refused.empty())
	{
		tool.structure_note.clear();
		for (auto const &reason : refused)
			tool.structure_note += (tool.structure_note.empty() ? "" : "\n") + reason;
	}
	if (crossings.empty())
		tool.status = STR_C("The road crosses no formation of a track (no modifier of the terrain along a track under it)");
	else
		tool.status = format(STR_C("Structures under the tracks: %zu built of %zu crossings. Ctrl+Z brings the terrain back, \"Take them away\" the models too"), built,
		                     crossings.size());
	for (auto const &reason : lowered)
		tool.status += "\n" + reason;
	if (false == refused.empty())
		tool.status += "\n" + format(STR_P("%zu crossing not built, the reason is over the button", "%zu crossings not built, the reasons are over the button", refused.size()), refused.size());
}

void editor_mode::ground_of_structure(crossing::result &Made)
{
	// the cells cut out under the holes, each once, by the material covering most of its chunk
	std::map<std::string, std::vector<crossing::ground_cell>> by_material;
	std::map<std::string, heightmap::layer_def> layer_of;
	std::set<std::tuple<int, int, long long, long long>> seen;
	auto const &palette{m_streamer.manifest().layers};
	for (auto const &outline : Made.holes)
		for (auto const &cell : m_streamer.cells_under(outline))
		{
			auto const key{std::make_tuple(cell.chunk.first, cell.chunk.second, std::llround(cell.low.x * 100.0), std::llround(cell.low.y * 100.0))};
			if (false == seen.insert(key).second)
				continue;
			heightmap::layer_def layer{palette.empty() ? heightmap::layer_def{"grass", 0.f} : palette.front()};
			if (auto const *chunk{m_streamer.chunk(cell.chunk)}; chunk != nullptr)
			{
				auto const &data{chunk->data()};
				auto const index{data.layers[data.dominant_slot()]};
				if (index != heightmap::no_layer && index < palette.size())
					layer = palette[index];
			}
			by_material[layer.material].emplace_back(cell.low, cell.size, cell.heights);
			layer_of[layer.material] = layer;
		}
	// the earth heaped along the structure (obsypka) over the edges of the cut: as wide as a cell's diagonal and more, so it
	// covers every cell cut out round the holes; the terrain's own material where no texture is chosen for it
	double largest_cell{0.0};
	std::string most_material;
	std::size_t most_cells{0};
	for (auto const &[material, cells] : by_material)
	{
		for (auto const &cell : cells)
			largest_cell = std::max(largest_cell, cell.size);
		if (cells.size() > most_cells)
		{
			most_cells = cells.size();
			most_material = material;
		}
	}
	if (false == Made.skirts.empty())
	{
		auto const earth_material{m_roadtool.structure_earth.empty() ? most_material : m_roadtool.structure_earth};
		auto const reach{1.42 * std::max(largest_cell, 0.5) + 0.6};
		auto const ground = [this](glm::dvec2 const &P) {
			double height{0.0};
			m_streamer.height_at(P.x, P.y, height, true);
			return height;
		};
		auto const earth{crossing::skirt(Made.skirts, ground, reach)};
		if (false == earth.empty() && false == earth_material.empty())
		{
			auto &part{Made.mesh.add("obsypka", earth_material)};
			structure::builder const heap{&part, std::clamp(static_cast<double>(m_roadtool.structure_tile), 0.25, 50.0)};
			for (std::size_t i = 0; i + 2 < earth.size(); i += 3)
				heap.triangle(earth[i], earth[i + 1], earth[i + 2], glm::dvec3{0.0, 1.0, 0.0});
		}
	}
	for (auto const &[material, cells] : by_material)
	{
		auto const triangles{crossing::ground_outside(cells, Made.holes)};
		if (triangles.empty())
			continue;
		auto const &layer{layer_of[material]};
		// one word: the model's text splits the names of its parts on spaces
		std::string name{"grunt_" + material};
		for (auto &c : name)
			if (false == std::isalnum(static_cast<unsigned char>(c)) && c != '_')
				c = '_';
		auto &part{Made.mesh.add(name, material)};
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
}

void editor_mode::raise_terrain(std::vector<glm::dvec2> const &Outline, double const Height)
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
	auto const inside = [&](double const X, double const Z) {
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
	m_streamer.reshape(low, high, [&](double const X, double const Z, float &Ground) {
		if (Ground >= target || false == inside(X, Z))
			return false;
		Ground = target;
		return true;
	});
}

void editor_mode::structure_textures_search(bool const Earth)
{
	auto &tool{m_roadtool};
	auto &found{Earth ? tool.earth_textures : tool.structure_textures};
	found.clear();
	std::vector<char const *> const walls{"beton", "concrete", "cegl", "cegł", "brick", "kamien", "kamień", "stone", "mur", "wall", "wiadukt", "most", "tunel", "przyczol"};
	std::vector<char const *> const earths{"ziemi", "ziemia", "zwir", "żwir", "kamien", "kamień", "grunt", "gravel", "soil", "dirt", "earth", "stone", "tluczen", "tłucz", "piach", "piasek", "sand"};
	auto const &words{Earth ? earths : walls};
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator it{"textures", std::filesystem::directory_options::skip_permission_denied, error}, end; it != end; it.increment(error))
	{
		if (error)
			break;
		if (false == it->is_regular_file(error))
			continue;
		auto const extension{it->path().extension().string()};
		if (extension != ".dds" && extension != ".png" && extension != ".jpg" && extension != ".tga" && extension != ".ktx" && extension != ".mat")
			continue;
		auto name{it->path().stem().string()};
		std::string lower{name};
		std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
		if (std::none_of(words.begin(), words.end(), [&](char const *Word) { return lower.find(Word) != std::string::npos; }))
			continue;
		auto relative{std::filesystem::relative(it->path(), "textures", error).replace_extension().generic_string()};
		if (std::find(found.begin(), found.end(), relative) == found.end())
			found.push_back(relative);
		if (found.size() >= 400)
			break;
	}
	std::sort(found.begin(), found.end());
	tool.status = format(Earth ? STR_C("Textures of earth found: %zu") : STR_C("Textures of walls found: %zu"), found.size());
}


void editor_mode::render_structure_preview(crossing::options const &Options)
{
	structure_preview(Options);
}
