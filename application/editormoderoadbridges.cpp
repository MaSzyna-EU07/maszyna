/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F4 Roads, the selected piece: the bridges carrying the road (world/RoadBridge.h)

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorRoad.hpp"
#include "simulation/simulation.h"
#include "utilities/translation.h"
#include "world/Road.h"
#include "world/Segment.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <ranges>
#include <string>
#include <utility>
#include <vector>

namespace
{

constexpr double least_drop{2.0}; // what's this far under the roadway is under the bridge, and not beside the road
constexpr double road_clearance{4.7};
constexpr double rail_clearance{5.6};
constexpr double high_enough{3.0}; // over the ground, for a bridge where there's nothing under the road
// what no support may stand in, to each side: of the axis of a track, and past all that's built along a road
constexpr double rail_room{3.0};
constexpr double road_room{1.0};
constexpr double abutment_room{road_bridge::abutment_depth + 0.25}; // from there to the end of a bridge

// a road or a track which goes under a road
struct crossed
{
	std::string name;
	bool rail{false};
	double from{0.0}; // the part of the road over it, no support can stand there
	double to{0.0};
	double drop{0.0}; // from the roadway to it, the least there is
};

// a point of what could be under the road, and how much room it needs to its sides
struct passing
{
	glm::dvec3 point;
	double room;
};

// gathers what's under a piece of a road, one stretch for all that lies side by side
class under_road
{
  public:
	// Wings: what's in the way of the wings of the abutments counts too, they get further to the sides than the deck
	under_road(road_node const &Road, bool const Wings)
	    : m_road{Road.definition()}, m_middle{Road.location()}, m_length{m_road.length()}, m_wings{Wings}
	{
	}
	// true if something within Reach of Point can be under the road
	bool within_reach(glm::dvec3 const &Point, double const Reach) const
	{
		return glm::distance(glm::dvec2{Point.x, Point.z}, glm::dvec2{m_middle.x, m_middle.z}) < 0.5 * m_length + m_road.span(0.0) + m_road.span(1.0) + Reach + 20.0;
	}
	void add(std::string const &Name, bool const Rail, passing const &Passing)
	{
		if (false == within_reach(Passing.point, 0.0))
			return;
		auto const t{editor_road::nearest_parameter(m_road, Passing.point)};
		auto const offset{Passing.point - m_road.point(t)};
		auto const tangent{glm::normalize(m_road.tangent(t))};
		// past an end of the piece the nearest point is that end, and the way to it goes along the road
		auto const along{std::abs(offset.x * tangent.x + offset.z * tangent.z)};
		auto const aside{std::abs(offset.x * tangent.z - offset.z * tangent.x)};
		if (-offset.y < least_drop || along > 1.0 || aside > 0.5 * m_road.span(t) + std::max(4.0, m_wings ? -offset.y * road_bridge::wing_slope : 0.0))
			return;
		auto const station{editor_road::station(m_road, t)};
		m_found.push_back({Name, Rail, station - Passing.room, station + Passing.room, -offset.y});
	}
	std::vector<crossed> found()
	{
		std::ranges::sort(m_found, {}, &crossed::from);
		std::vector<crossed> result;
		for (auto const &next : m_found)
		{
			auto const same = [&next](crossed const &Entry) { return Entry.rail == next.rail && next.from < Entry.to + 0.5; };
			if (auto const last{std::ranges::find_if(result, same)}; last != result.end())
			{
				last->to = std::max(last->to, next.to);
				if (next.drop < last->drop)
				{
					last->drop = next.drop;
					last->name = next.name;
				}
				continue;
			}
			result.push_back(next);
		}
		return result;
	}

  private:
	road_node::state const &m_road;
	glm::dvec3 m_middle;
	double m_length;
	bool m_wings;
	std::vector<crossed> m_found;
};

void add_roads(under_road &Under, road_node const &Road)
{
	for (auto const *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other == &Road || other->m_editorremoved)
			continue;
		auto const &state{other->definition()};
		auto const length{state.length()};
		if (false == Under.within_reach(other->location(), 0.5 * length))
			continue;
		auto const bays{other->bays()};
		auto const steps{std::clamp(static_cast<int>(std::ceil(length)), 1, 2000)};
		for (int idx = 0; idx <= steps; ++idx)
		{
			auto const t{static_cast<double>(idx) / steps};
			auto const point{state.point(t)};
			if (false == Under.within_reach(point, 0.0))
				continue;
			// its sidewalks, shoulders and barriers too
			auto const station{editor_road::station(state, t)};
			Under.add(other->name(), false, {point, std::max(other->reach_beside(station, true, bays), other->reach_beside(station, false, bays)) + road_room});
		}
	}
}

void add_path(under_road &Under, std::string const &Name, TSegment const &Path)
{
	auto const length{Path.GetLength()};
	if (false == Under.within_reach(Path.FastGetPoint(0.5), length))
		return;
	auto const steps{std::clamp(static_cast<int>(std::ceil(length)), 1, 5000)};
	for (int idx = 0; idx <= steps; ++idx)
		Under.add(Name, true, {Path.FastGetPoint(static_cast<double>(idx) / steps), rail_room});
}

void add_tracks(under_road &Under)
{
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1 || track->CurrentSegment() == nullptr)
			continue;
		if (track->eType != tt_Switch || track->SwitchExtension == nullptr)
		{
			add_path(Under, track->name(), *track->CurrentSegment());
			continue;
		}
		// both ways of a switch, whichever it's set to
		for (auto const &path : track->SwitchExtension->Segments | std::views::take(2))
		{
			if (path != nullptr)
				add_path(Under, track->name(), *path);
		}
	}
}

std::vector<crossed> crossed_by(road_node const &Road, bool const Wings = false)
{
	under_road under{Road, Wings};
	add_roads(under, Road);
	add_tracks(under);
	return under.found();
}

std::vector<std::pair<double, double>> blocked_by(std::vector<crossed> const &Crossed)
{
	std::vector<std::pair<double, double>> blocked;
	for (auto const &entry : Crossed)
		blocked.emplace_back(entry.from - 0.5 * road_bridge::pier_depth, entry.to + 0.5 * road_bridge::pier_depth);
	return blocked;
}

// the part of a road which has to be on a bridge, for its abutments with their wings to be clear of what goes under it
std::pair<double, double> bridged_by(road_node const &Road, std::vector<crossed> const &Under)
{
	if (Under.empty())
		return {0.0, 0.0};
	std::pair result{Under.front().from, std::ranges::max(Under, {}, &crossed::to).to};
	for (auto const &entry : crossed_by(Road, true))
	{
		// what only goes beside the road isn't bridged
		auto const goesunder = [&entry](crossed const &Entry) { return Entry.rail == entry.rail && Entry.from < entry.to && Entry.to > entry.from; };
		if (std::ranges::none_of(Under, goesunder))
			continue;
		result.first = std::min(result.first, entry.from);
		result.second = std::max(result.second, entry.to);
	}
	return result;
}

// an eighteenth of the span is a usual depth of a deck, within reason
float usual_depth(double const Bridge, int const Spans)
{
	return std::round(static_cast<float>(std::clamp(Bridge / std::max(1, Spans) / 18.0, 0.6, 2.5)) * 10.f) / 10.f;
}

// true if a bay for the buses lies on any of the bridges of the piece
bool bay_on_bridge(road_node const &Road, std::vector<road_bridge::entry> const &Bridges)
{
	auto const length{Road.definition().length()};
	return std::ranges::any_of(Road.bays(), [&Bridges, length](road_busbay::span const &Bay) { return road_bridge::overlaps(Bridges, length, Bay.from, Bay.to()); });
}

} // namespace

// the bridges of the selected piece. like the barriers they're changed apart from its layout
void editor_mode::render_road_bridges()
{
	auto &tool{m_roadtool};
	if (tool.selected == nullptr || false == ImGui::CollapsingHeader(STR_C("Bridges##roadbridges")))
		return;
	if (ImGui::Button(STR_C("Add a bridge##roadbridge")))
		road_bridge_add();
	item_tooltip("A bridge under this piece of the road: over the roads and tracks which go under it, or where it's the highest over the ground.\nRaise the road first, by its points. The supports go down to the ground and keep clear of what's under the bridge,\nand the terrain shaped to the road is let go of under it. Bridges of two pieces which meet are one bridge");
	// a change makes the bridges anew, so the list isn't gone through any further then
	auto const bridges{tool.selected->definition().bridges};
	for (std::size_t index = 0; index < bridges.size() && bridges == tool.selected->definition().bridges; ++index)
	{
		ImGui::PushID(static_cast<int>(index));
		render_road_bridge(index);
		ImGui::PopID();
	}
}

void editor_mode::render_road_bridge(std::size_t const Index)
{
	auto const &road{m_roadtool.selected->definition()};
	auto bridge{road.bridges[Index]};
	auto const title{format(STR_C("Bridge %d, from %.0f to %.0f m"), static_cast<int>(Index) + 1, bridge.from, road_bridge::end_of(bridge, road.length()))};
	// what's after ### keeps the row the same one as its text changes
	if (false == ImGui::TreeNodeEx((title + "###roadbridge").c_str(), ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth))
		return;
	for (auto const &note : road_bridge_notes(bridge))
		ImGui::TextWrapped("%s", note.c_str());
	if (render_road_bridge_fields(bridge))
		road_bridge_change(Index, bridge);
	else if (ImGui::Button(STR_C("Fit the supports##roadbridge")))
		road_bridge_fit(Index);
	else
	{
		item_tooltip("Chooses the number of spans anew, so no support stands on a road or a track under the bridge, and the depth of the deck for it");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Remove the bridge##roadbridge")))
			road_bridge_remove(Index);
	}
	ImGui::TreePop();
}

// returns: true if the bridge was changed
bool editor_mode::render_road_bridge_fields(road_bridge::entry &Bridge)
{
	auto const length{static_cast<float>(m_roadtool.selected->definition().length())};
	auto const shortest{static_cast<float>(road_bridge::shortest)};
	auto changed{false};
	if (number_field(STR_C("Starts at [m]##roadbridge"), Bridge.from, 1.0f, "%.1f"))
	{
		Bridge.from = std::clamp(Bridge.from, 0.f, std::max(0.f, (Bridge.to < 0.f ? length : Bridge.to) - shortest));
		changed = true;
	}
	if (auto to{Bridge.to < 0.f ? length : Bridge.to}; number_field(STR_C("Ends at [m]##roadbridge"), to, 1.0f, "%.1f"))
	{
		Bridge.to = (to >= length ? -1.f : std::max(Bridge.from + shortest, to));
		changed = true;
	}
	std::array<char const *, 2> const kinds{STR_C("Concrete slab##roadbridge"), STR_C("Steel girders##roadbridge")};
	auto kind{static_cast<int>(Bridge.type)};
	ImGui::SetNextItemWidth(160.0f);
	if (ImGui::Combo(STR_C("Kind##roadbridge"), &kind, kinds.data(), static_cast<int>(kinds.size())))
	{
		Bridge.type = static_cast<road_bridge::kind>(std::clamp(kind, 0, 1));
		changed = true;
	}
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::InputInt(STR_C("Spans##roadbridge"), &Bridge.spans, 1, 1, ImGuiInputTextFlags_EnterReturnsTrue))
		changed = true;
	if (number_field(STR_C("Depth of the deck [m]##roadbridge"), Bridge.depth, 0.1f, "%.2f"))
		changed = true;
	std::array<char const *, 3> const railings{STR_C("Nothing##roadbridge"), STR_C("Steel railing##roadbridge"), STR_C("Concrete wall##roadbridge")};
	auto railing{static_cast<int>(Bridge.rails)};
	ImGui::SetNextItemWidth(160.0f);
	if (ImGui::Combo(STR_C("On the edges##roadbridge"), &railing, railings.data(), static_cast<int>(railings.size())))
	{
		Bridge.rails = static_cast<road_bridge::railing>(std::clamp(railing, 0, 2));
		changed = true;
	}
	if (render_road_material("Concrete##roadbridge", Bridge.material))
		changed = true;
	return changed;
}

// what's under the bridge and how much room it has there, and what's wrong with the supports
std::vector<std::string> editor_mode::road_bridge_notes(road_bridge::entry const &Bridge)
{
	auto const &road{*m_roadtool.selected};
	return m_bridge_notes.lines(road, Bridge, ImGui::GetTime(), [this](road_node const &Road, road_bridge::entry const &Entry) { return road_bridge_look(Road, Entry); });
}

std::vector<std::string> editor_mode::road_bridge_look(road_node const &Road, road_bridge::entry const &Bridge) const
{
	std::vector<std::string> lines;
	auto const length{Road.definition().length()};
	auto const to{road_bridge::end_of(Bridge, length)};
	auto const supports{road_bridge::piers(Bridge, length)};
	for (auto const &entry : crossed_by(Road))
	{
		if (entry.to < Bridge.from || entry.from > to)
			continue;
		auto const clearance{entry.drop - Bridge.depth};
		auto const *const text{clearance < (entry.rail ? rail_clearance : road_clearance) ? STR_C("Over %s: %.2f m of clearance, too little") : STR_C("Over %s: %.2f m of clearance")};
		lines.emplace_back(format(text, entry.name.c_str(), clearance));
		auto const stands = [&entry](double const Station) { return Station > entry.from - 0.5 * road_bridge::pier_depth && Station < entry.to + 0.5 * road_bridge::pier_depth; };
		if (std::ranges::any_of(supports, stands))
			lines.emplace_back(format(STR_C("A support stands too close to %s"), entry.name.c_str()));
	}
	for (auto const &entry : crossed_by(Road, true))
	{
		auto const stands = [&entry](double const From, double const To) { return To > entry.from + 0.01 && From < entry.to - 0.01; };
		if ((Bridge.from > 0.f && stands(Bridge.from, Bridge.from + road_bridge::abutment_depth)) || (Bridge.to >= 0.f && stands(to - road_bridge::abutment_depth, to)))
			lines.emplace_back(format(STR_C("An abutment stands too close to %s"), entry.name.c_str()));
	}
	if (bay_on_bridge(Road, {Bridge}))
		lines.emplace_back(STR_C("A bus bay lies on the bridge"));
	return lines;
}

// how far the supports of the bridges go down: to the ground under them, as it is with the terrain not shaped to the road
void editor_mode::road_bridge_feet(road_node const &Road, road_bridge::entry &Bridge) const
{
	auto const &state{Road.definition()};
	auto const length{state.length()};
	auto const to{road_bridge::end_of(Bridge, length)};
	// the drop at a place along the road, the largest across it
	auto const drop = [this, &Road, &state](double const Station) {
		std::vector<glm::dvec3> points;
		glm::dvec3 outwards;
		for (auto const aside : {-Road.reach_beside(Station, false), 0.0, Road.reach_beside(Station, true)})
			points.emplace_back(state.beside(Station, aside, outwards));
		auto const ground{ground_heights(points, true)};
		auto result{0.0};
		for (std::size_t idx = 0; idx < points.size(); ++idx)
			result = std::max(result, points[idx].y - ground[idx]);
		return static_cast<float>(result + road_bridge::foundation);
	};
	auto const least{static_cast<float>(Bridge.depth + road_bridge::foundation)};
	Bridge.feet[0] = std::max(least, drop(Bridge.from));
	Bridge.feet[2] = std::max(least, drop(to));
	Bridge.feet[1] = std::max(Bridge.feet[0], Bridge.feet[2]);
	for (auto const station : road_bridge::piers(Bridge, length))
		Bridge.feet[1] = std::max(Bridge.feet[1], drop(station));
}

// makes a change of the bridges of the selected piece, one step for Ctrl+Z. Change: makes it, and tells false where it can't; the
// terrain isn't shaped to the road then, so the ground is what it is without it
void editor_mode::road_bridges_edit(std::function<bool(std::vector<road_bridge::entry> &)> const &Change)
{
	if (false == road_restyle_allowed())
		return;
	auto &tool{m_roadtool};
	auto *road{tool.selected};
	// a change which can't be made leaves the terrain alone too
	auto wanted{road->definition()};
	if (false == Change(wanted.bridges))
		return;
	wanted.normalize();
	if (bay_on_bridge(*road, wanted.bridges) && false == bay_on_bridge(*road, road->definition().bridges))
	{
		tool.status = STR_C("The bridge would get under a bus bay: a bay can't lie on a bridge");
		return;
	}
	auto const said{tool.status};
	auto const before{history_room(5)};
	// what only looks another way stands where it did, so the terrain and the supports stay as they are
	auto const standing = [](road_bridge::entry const &Left, road_bridge::entry const &Right) {
		return Left.from == Right.from && Left.to == Right.to && Left.spans == Right.spans && Left.depth == Right.depth;
	};
	auto const &present{road->definition().bridges};
	auto const lookonly{wanted.bridges != present && std::ranges::equal(wanted.bridges, present, standing)};
	auto const led{false == lookonly && road_unlead_selected()};
	auto state{road->definition()};
	state.bridges = wanted.bridges;
	if (false == lookonly)
	{
		for (auto &bridge : state.bridges)
			road_bridge_feet(*road, bridge);
	}
	editor_road::record record;
	record.look_only = true;
	record.roads.emplace_back(road, road->definition());
	editor_road::apply_look(std::vector<std::pair<road_node *, road_node::state>>{{road, state}});
	push_road_snapshot(std::move(record));
	tool.settings.bridges = road->definition().bridges;
	// shaping the terrain says what it did, which comes after what was asked for
	std::string shaped;
	if (led)
	{
		road_lead_selected();
		if (tool.status != said)
			shaped = "\n" + tool.status;
	}
	tool.status = said + shaped;
	history_join_since(before);
}

void editor_mode::road_bridge_add()
{
	road_bridges_edit([this](std::vector<road_bridge::entry> &Bridges) {
		auto &tool{m_roadtool};
		auto const &road{*tool.selected};
		auto const length{road.definition().length()};
		auto const under{crossed_by(road)};
		auto bridge{road_bridge_fresh(road, bridged_by(road, under))};
		auto const to{road_bridge::end_of(bridge, length)};
		if (road_bridge::overlaps(Bridges, length, bridge.from + 0.01, to - 0.01))
		{
			tool.status = STR_C("There's a bridge there already");
			return false;
		}
		auto const spans{road_bridge::fitting_spans(bridge, length, blocked_by(under))};
		bridge.spans = std::max(1, spans);
		bridge.depth = usual_depth(to - bridge.from, bridge.spans);
		Bridges.emplace_back(bridge);
		if (bridge.from <= 0.f || bridge.to < 0.f)
			tool.status = STR_C("Bridge added up to the end of the piece. Where the road goes on over something, add one to the next piece: they'll be one bridge");
		else if (under.empty())
			tool.status = STR_C("Bridge added, but no road or track goes under this piece: set where it starts and ends");
		else
			tool.status = STR_C("Bridge added, Ctrl+Z takes it back");
		return true;
	});
}

// the bridge a piece gets to begin with. Under: the part of it which is over something, empty for none
road_bridge::entry editor_mode::road_bridge_fresh(road_node const &Road, std::pair<double, double> Under) const
{
	auto const &state{Road.definition()};
	auto const length{state.length()};
	if (Under.second > Under.first)
	{
		Under.first -= abutment_room;
		Under.second += abutment_room;
	}
	else
	{
		// the longest stretch high over the ground
		auto const steps{std::clamp(static_cast<int>(std::ceil(length / 2.0)), 1, 2000)};
		std::vector<glm::dvec3> points;
		glm::dvec3 outwards;
		for (int idx = 0; idx <= steps; ++idx)
			points.emplace_back(state.beside(length * idx / steps, 0.0, outwards));
		auto const ground{ground_heights(points, true)};
		int start{-1};
		for (int idx = 0; idx <= steps; ++idx)
		{
			auto const high{points[idx].y - ground[idx] >= high_enough};
			if (high && start < 0)
				start = idx;
			if (high && length * (idx - start) / steps > Under.second - Under.first)
				Under = {length * start / steps, length * idx / steps};
			if (false == high)
				start = -1;
		}
		if (Under.second - Under.first < road_bridge::shortest)
			Under = {0.5 * length - 10.0, 0.5 * length + 10.0};
	}
	road_bridge::entry bridge;
	bridge.from = static_cast<float>(std::max(0.0, Under.first));
	bridge.to = (Under.second >= length ? -1.f : static_cast<float>(Under.second));
	std::vector fitted{bridge};
	road_bridge::normalize(fitted, length);
	return fitted.empty() ? road_bridge::entry{} : fitted.front();
}

void editor_mode::road_bridge_change(std::size_t const Index, road_bridge::entry const &Bridge)
{
	auto const &present{m_roadtool.selected->definition()};
	std::vector fitted{Bridge};
	road_bridge::normalize(fitted, present.length());
	if (fitted.empty() || fitted.front() == present.bridges[Index])
		return;
	auto others{present.bridges};
	others.erase(others.begin() + static_cast<std::ptrdiff_t>(Index));
	if (road_bridge::overlaps(others, present.length(), fitted.front().from + 0.01, road_bridge::end_of(fitted.front(), present.length()) - 0.01))
	{
		m_roadtool.status = STR_C("There's a bridge there already");
		return;
	}
	road_bridges_edit([this, Index, &fitted](std::vector<road_bridge::entry> &Bridges) {
		Bridges[Index] = fitted.front();
		m_roadtool.status = STR_C("Bridge changed, Ctrl+Z takes it back");
		return true;
	});
}

void editor_mode::road_bridge_fit(std::size_t const Index)
{
	road_bridges_edit([this, Index](std::vector<road_bridge::entry> &Bridges) {
		auto const &road{*m_roadtool.selected};
		auto const length{road.definition().length()};
		auto &bridge{Bridges[Index]};
		auto const spans{road_bridge::fitting_spans(bridge, length, blocked_by(crossed_by(road)))};
		bridge.spans = std::max(1, spans);
		bridge.depth = usual_depth(road_bridge::end_of(bridge, length) - bridge.from, bridge.spans);
		m_roadtool.status = (spans > 0 ? STR_C("The supports of the bridge fitted, Ctrl+Z takes it back") : STR_C("There's no place for the supports clear of what's under the bridge: a single span was left"));
		return true;
	});
}

void editor_mode::road_bridge_remove(std::size_t const Index)
{
	road_bridges_edit([this, Index](std::vector<road_bridge::entry> &Bridges) {
		Bridges.erase(Bridges.begin() + static_cast<std::ptrdiff_t>(Index));
		m_roadtool.status = STR_C("Bridge removed, Ctrl+Z brings it back");
		return true;
	});
}
