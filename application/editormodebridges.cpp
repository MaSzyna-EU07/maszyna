/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormoderoad.h"
#include "application/editormodeshared.h"
#include "application/editormodeterrainmodel.h"
#include "application/editoruilayer.h"
#include "editor/editorBridgePlan.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrackPoints.hpp"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/functionref.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

// GeoTools, Insert from the map: the bridges put in the scenery as models of structures (application/editormoderoadstructures), and
// the ground led to the roads and the tracks kept from under them

namespace
{

std::string_view constexpr bridgePrefix{"structure_bridge_"};
double constexpr pointStep{0.5}; // m between the points of the roads and the tracks looked at, close enough for one at each end of a deck
double constexpr underSurface{0.03}; // m the deck lies under the surface of a road and over the formation of a track
double constexpr shortestBridge{2.0}; // m
double constexpr bedFrom{3.0}; // m, a bed under a bridge keeps from the roads and the tracks under it

// a road or a track where it comes over a bridge or under it
struct Way
{
	glm::dvec3 at{0.0}; // the height the deck under it has
	double half{0.0};
	bool rails{false};
};

struct Box
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};

	void add(glm::dvec2 const &Point)
	{
		low = glm::min(low, Point);
		high = glm::max(high, Point);
	}
	bool meets(Box const &Other, double const Wider) const
	{
		return low.x < Other.high.x + Wider && high.x > Other.low.x - Wider && low.y < Other.high.y + Wider && high.y > Other.low.y - Wider;
	}
};

Box boxOf(std::vector<glm::dvec2> const &Line)
{
	Box box;
	for (auto const &point : Line)
		box.add(point);
	return box;
}

bool reaches(Box const &Of, std::vector<Box> const &Bridges)
{
	double constexpr wider{25.0};
	return std::ranges::any_of(Bridges, [&Of](Box const &Bridge) { return Of.meets(Bridge, wider); });
}

void addRoads(std::vector<Box> const &Bridges, std::vector<Way> &Out)
{
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		auto const &state{road->definition()};
		Box box;
		for (int i = 0; i <= 8; ++i)
			box.add({state.point(i / 8.0).x, state.point(i / 8.0).z});
		if (false == reaches(box, Bridges))
			continue;
		auto const steps{std::max(1, static_cast<int>(std::ceil(state.length() / pointStep)))};
		for (int i = 0; i <= steps; ++i)
		{
			auto const share{static_cast<double>(i) / steps};
			Out.emplace_back(state.point(share) - glm::dvec3{0.0, underSurface, 0.0}, 0.5 * state.span(share), false);
		}
	}
}

std::vector<double> stationsOf(bridge_plan::Deck const &Deck)
{
	std::vector stations{0.0};
	for (std::size_t i = 1; i < Deck.line.size(); ++i)
		stations.push_back(stations.back() + glm::distance(glm::dvec2{Deck.line[i - 1].x, Deck.line[i - 1].z}, glm::dvec2{Deck.line[i].x, Deck.line[i].z}));
	return stations;
}

struct Carried
{
	Way way;
	double beside{0.0}; // m from the axis of the deck
};

// what goes over the deck at each of its points: of the ways there, no further than Wider past its sides, the ones on the top, the
// nearest to the axis first
std::vector<std::vector<Carried>> carriedBy(bridge_plan::Deck const &Deck, std::vector<Way> const &Ways, double const Wider)
{
	double constexpr storey{1.5}; // m, what's lower by more than this runs under the bridge
	auto const stations{stationsOf(Deck)};
	std::vector<std::vector<Carried>> found(stations.size());
	for (auto const &way : Ways)
		if (auto const spot{Deck.Over({way.at.x, way.at.z}, Wider)}; spot.has_value())
		{
			auto const nearest{std::ranges::min_element(stations, {}, [&spot](double const Station) { return std::abs(Station - spot->along); })};
			if (std::abs(*nearest - spot->along) <= pointStep)
				found[static_cast<std::size_t>(nearest - stations.begin())].emplace_back(way, spot->beside);
		}
	for (auto &ways : found)
	{
		auto top{std::numeric_limits<double>::lowest()};
		for (auto const &one : ways)
			top = std::max(top, one.way.at.y);
		std::erase_if(ways, [top](Carried const &One) { return One.way.at.y < top - storey; });
		std::ranges::sort(ways, {}, [](Carried const &One) { return std::abs(One.beside); });
	}
	return found;
}

// one value for each point of the deck from the ones known, the first and the last of them being so
std::vector<double> filledIn(std::vector<double> const &Stations, std::vector<std::optional<double>> const &Known)
{
	std::vector<double> values(Known.size(), 0.0);
	std::size_t before{0};
	for (std::size_t i = 0; i < Known.size(); ++i)
		if (Known[i].has_value())
		{
			for (auto gap{before + 1}; gap < i; ++gap)
				values[gap] = std::lerp(*Known[before], *Known[i], (Stations[gap] - Stations[before]) / (Stations[i] - Stations[before]));
			values[i] = *Known[i];
			before = i;
		}
	return values;
}

template <typename Value_>
std::vector<std::optional<double>> valuesOf(std::vector<std::vector<Carried>> const &Found, Value_ const &Value)
{
	std::vector<std::optional<double>> values;
	for (auto const &ways : Found)
		values.push_back(ways.empty() ? std::nullopt : std::optional<double>{Value(ways.front())});
	return values;
}

// the deck moved sideways onto the road or the track which runs beside the axis of the map, where the author laid it a little off;
// true: it was
bool moved(bridge_plan::Deck &Deck, std::vector<Way> const &Ways)
{
	double constexpr reach{10.0}; // m past the sides
	double constexpr askew{4.0}; // m, more than this from one end to the other and it isn't the one
	double constexpr over{0.5}; // m, what stands out by no more fits as it is
	auto const found{carriedBy(Deck, Ways, reach)};
	if (found.front().empty() || found.back().empty())
		return false;
	auto const &first{found.front().front()};
	auto const &last{found.back().front()};
	auto const fits = [&Deck](Carried const &One) { return std::abs(One.beside) + One.way.half <= Deck.half + over; };
	if (std::abs(first.beside - last.beside) > askew || (fits(first) && fits(last)))
		return false;
	auto const aside{filledIn(stationsOf(Deck), valuesOf(found, [](Carried const &One) { return One.beside; }))};
	auto line{Deck.line};
	for (std::size_t i = 0; i < line.size(); ++i)
	{
		auto const &before{Deck.line[i == 0 ? 0 : i - 1]};
		auto const &after{Deck.line[std::min(i + 1, line.size() - 1)]};
		auto const way{glm::normalize(glm::dvec2{after.x - before.x, after.z - before.z})};
		line[i] += glm::dvec3{-way.y, 0.0, way.x} * aside[i];
	}
	Deck.line = std::move(line);
	return true;
}

// the edges of what goes over the deck at each of its points, m from the axis; none where at one of them nothing does
std::vector<std::pair<double, double>> spansOf(std::vector<std::vector<Carried>> const &Found)
{
	std::vector<std::pair<double, double>> spans;
	for (auto const &ways : Found)
	{
		if (ways.empty())
			return {};
		std::pair span{std::numeric_limits<double>::max(), std::numeric_limits<double>::lowest()};
		for (auto const &one : ways)
		{
			span.first = std::min(span.first, one.beside - one.way.half);
			span.second = std::max(span.second, one.beside + one.way.half);
		}
		spans.push_back(span);
	}
	return spans;
}

// the deck level with the ground of its ends; false: there's none
bool onGround(bridge_plan::Deck &Deck, function_ref<bool(glm::dvec2 const &, double &)> const Ground)
{
	double constexpr past{1.0}; // m, the ground of the banks rather than of the slope under the bridge
	auto const count{Deck.line.size()};
	std::array<double, 2> heights{};
	for (std::size_t side = 0; side < 2; ++side)
	{
		auto const &end{side == 0 ? Deck.line.front() : Deck.line.back()};
		auto const &next{side == 0 ? Deck.line[1] : Deck.line[count - 2]};
		glm::dvec2 const place{end.x, end.z};
		auto const beyond{place + glm::normalize(place - glm::dvec2{next.x, next.z}) * past};
		if (false == Ground(place, heights[side]))
			return false;
		if (double height{0.0}; Ground(beyond, height))
			heights[side] = std::max(heights[side], height);
	}
	auto const stations{stationsOf(Deck)};
	for (std::size_t i = 0; i < count; ++i)
		Deck.line[i].y = std::lerp(heights[0], heights[1], stations[i] / stations.back()) + 0.05;
	return true;
}

// the deck of a bridge along the axis of the map, under what goes over it, or on the ground of its ends where nothing does; none
// where there's no ground. What goes over it runs along it from end to end, what only crosses it is under it
std::optional<bridge_plan::Deck> deckOf(MapImport::Bridge const &Of, std::vector<Way> const &Ways, function_ref<bool(glm::dvec2 const &, double &)> const Ground, bridge_plan::Carries &What)
{
	double constexpr step{2.0}; // m, near enough for the deck to follow the bends of a road
	double constexpr mostWider{2.0}; // m, the map isn't that far off
	bridge_plan::Deck deck;
	deck.half = 0.5 * Of.width;
	for (auto const &place : water_plan::Sampled(Of.line, step))
		deck.line.emplace_back(place.x, 0.0, place.y);
	std::vector<Way> ways;
	std::ranges::copy_if(Ways, std::back_inserter(ways), [&Of](Way const &One) { return Of.carries == MapImport::Bridge::Carries::unknown || One.rails == (Of.carries == MapImport::Bridge::Carries::tracks); });
	moved(deck, ways);
	bridge_plan::Fit(deck, spansOf(carriedBy(deck, ways, 0.0)));
	auto const found{carriedBy(deck, ways, 0.0)};
	if (found.front().empty() || found.back().empty())
		return onGround(deck, Ground) ? std::optional{deck} : std::nullopt;
	auto const heights{filledIn(stationsOf(deck), valuesOf(found, [](Carried const &One) { return One.way.at.y; }))};
	for (std::size_t i = 0; i < heights.size(); ++i)
		deck.line[i].y = heights[i];
	// wide enough for all that comes on at the ends
	auto widest{deck.half};
	for (auto const *end : {&found.front(), &found.back()})
		for (auto const &one : *end)
			widest = std::max(widest, std::abs(one.beside) + one.way.half + 0.3);
	deck.half = std::min(widest, deck.half + mostWider);
	What = found.front().front().way.rails ? bridge_plan::Carries::tracks : bridge_plan::Carries::road;
	return deck;
}

bool isBridge(TAnimModel const *Model)
{
	return Model != nullptr && Model->name().starts_with(bridgePrefix) && Model->Model() != nullptr;
}

// the file of what a bridge was made with
std::string deckFile(TAnimModel const &Of)
{
	auto path{Of.Model()->NameGet()};
	if (false == path.starts_with("models/"))
		path = "models/" + path;
	path += ".deck";
	// the name of a model is in lower case, its folder needn't be
	auto cased{FileCased(path)};
	return cased.empty() ? path : cased;
}

// whether a bridge is put up there already, though what goes over it may have been laid since and moved this one a little
bool sameBridge(bridge_plan::Deck const &One, bridge_plan::Deck const &Other)
{
	double constexpr storey{1.5}; // m
	auto const middle{One.At(0.5 * One.Length())};
	auto const spot{Other.Over({middle.x, middle.z})};
	return spot.has_value() && std::abs(spot->along - 0.5 * Other.Length()) < 1.0 + 0.1 * Other.Length() && std::abs(spot->top - middle.y) < storey;
}

// whether a pier may stand at a place: off the ways of the map under the bridge
bool clearOf(std::vector<MapImport::Bridge::Under> const &Ways, glm::dvec2 const &Place)
{
	double constexpr beside{1.5}; // m
	return std::ranges::none_of(Ways, [&Place](MapImport::Bridge::Under const &Way) { return geometry::distance_to_line(Place, Way.line) < 0.5 * Way.width + beside; });
}

// the places of the tracks about the bridges, which a deck lies under or over
void addTracks(TerrainModelTool const &Terrain, std::vector<Box> const &Bridges, std::vector<Way> &Out)
{
	auto const usual{Terrain.UsualBed()};
	std::vector<nmt_place> places;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0)
			continue;
		for (std::size_t path = 0; path < track->m_paths.size(); ++path)
		{
			Box box;
			for (auto const &point : track->m_paths[path].points)
				box.add({point.x, point.z});
			if (reaches(box, Bridges))
				Terrain.PathPlaces(track, path, pointStep, usual, 0.0, 0.3, places);
		}
	}
	std::ranges::transform(places, std::back_inserter(Out), [](nmt_place const &Place) { return Way{{Place.position.x, Place.formation + underSurface, Place.position.z}, Place.half_width, true}; });
}

// a bridge to be put up
struct Planned
{
	bridge_plan::Deck deck;
	bridge_plan::Carries carries{bridge_plan::Carries::road};
	glm::dvec3 at{0.0};
	std::string name;
	MapImport::Bridge const *source{nullptr};
	std::vector<bridge_plan::GroundPoint> ground;
};

// the bridges of the order which can be put up and aren't there yet, their decks added to the ones there; the rest are counted in Result
std::vector<Planned> plannedOf(std::vector<MapImport::Bridge> const &Bridges, std::vector<Way> const &Ways, function_ref<bool(glm::dvec2 const &, double &)> const Ground, std::vector<bridge_plan::Deck> &Decks,
                               MapImport::BridgesMade &Result)
{
	std::vector<Planned> planned;
	for (auto const &bridge : Bridges)
	{
		Planned plan{.carries = bridge.footbridge ? bridge_plan::Carries::path : bridge_plan::Carries::road};
		if (bridge.line.size() < 2 || boxOf(bridge.line).low == boxOf(bridge.line).high)
			continue;
		auto deck{deckOf(bridge, Ways, Ground, plan.carries)};
		if (false == deck.has_value() || deck->Length() < shortestBridge)
		{
			++Result.left;
			continue;
		}
		plan.source = &bridge;
		plan.at = deck->At(0.5 * deck->Length());
		// made before
		if (std::ranges::any_of(Decks, [&deck](bridge_plan::Deck const &Other) { return sameBridge(*deck, Other); }))
		{
			++Result.there;
			continue;
		}
		plan.name = std::format("bridge_{:.0f}_{:.0f}", std::abs(plan.at.x), std::abs(plan.at.z));
		plan.deck = std::move(*deck);
		Decks.push_back(plan.deck);
		planned.push_back(std::move(plan));
	}
	return planned;
}

// the width of a way a pier keeps from: a track is measured from its axis
float halfOf(Way const &Of)
{
	return static_cast<float>(Of.rails ? 0.0 : Of.half);
}

// the outline of the deck, along the one side and back along the other
std::vector<glm::dvec2> outlineOf(bridge_plan::Deck const &Deck)
{
	std::vector<glm::dvec2> outline;
	for (auto const side : {-1.0, 1.0})
		for (std::size_t i = 0; i < Deck.line.size(); ++i)
		{
			auto const index{side < 0.0 ? i : Deck.line.size() - 1 - i};
			auto const &before{Deck.line[index == 0 ? 0 : index - 1]};
			auto const &after{Deck.line[std::min(index + 1, Deck.line.size() - 1)]};
			auto const way{glm::normalize(glm::dvec2{after.x - before.x, after.z - before.z})};
			outline.push_back(glm::dvec2{Deck.line[index].x, Deck.line[index].z} + glm::dvec2{-way.y, way.x} * (side * Deck.half));
		}
	return outline;
}

} // namespace

bridge_plan::Decks BridgeDecks()
{
	std::vector<bridge_plan::Deck> decks;
	for (auto const *model : simulation::Instances.sequence())
	{
		if (false == isBridge(model))
			continue;
		std::ifstream file{deckFile(*model)};
		if (auto deck{bridge_plan::Read(file, model->location())}; deck.has_value())
			decks.push_back(std::move(*deck));
	}
	return bridge_plan::Decks{std::move(decks)};
}

std::vector<bridge_plan::Opening> editor_mode::bridges_selected() const
{
	std::vector<bridge_plan::Opening> bridges;
	for (auto const *node : selected_nodes())
		if (auto const *model{dynamic_cast<TAnimModel const *>(node)}; isBridge(model))
		{
			std::ifstream file{deckFile(*model)};
			if (auto opening{bridge_plan::ReadOpening(file)}; opening.has_value())
				bridges.push_back(std::move(*opening));
		}
	return bridges;
}

void editor_mode::close_under_bridge(bridge_plan::Opening const &Of)
{
	if (auto joined{bridge_plan::Joined(m_streamer.modifiers(), Of.deck)}; false == joined.empty())
		m_streamer.modifiers(std::move(joined));
	if (Of.ground.empty())
		return;
	auto const keyOf = [](double const X, double const Z) { return std::pair{std::llround(X * 100.0), std::llround(Z * 100.0)}; };
	std::map<std::pair<long long, long long>, bridge_plan::GroundPoint> ground;
	Box box;
	for (auto const &point : Of.ground)
	{
		ground.try_emplace(keyOf(point.at.x, point.at.y), point);
		box.add(point.at);
	}
	auto const touchup{m_streamer.touch_up()};
	m_streamer.touch_up(false);
	m_streamer.reshape(box.low - 0.01, box.high + 0.01, [&ground, &keyOf](double const X, double const Z, float &Height) {
		float constexpr same{0.01f}; // m, what was shaped since stays
		auto const found{ground.find(keyOf(X, Z))};
		if (found == ground.end() || std::abs(Height - found->second.after) > same)
			return false;
		Height = found->second.before;
		return true;
	});
	m_streamer.touch_up(touchup);
}

// the ground let go of what goes over the bridge, taken down from in it, and the beds of the waters dug on under it
std::vector<bridge_plan::GroundPoint> editor_mode::open_under_bridge(bridge_plan::Deck const &Deck, double const Thickness, float const WaterDepth, bridge_plan::Decks const &All, track_points const &InTheWay)
{
	std::vector<heightmap::modifier> parted;
	std::vector<std::string> gone;
	auto const &modifiers{m_streamer.modifiers()};
	auto const taken = [&modifiers, &parted](std::string const &Name) {
		auto const named = [&Name](heightmap::modifier const &Other) { return Other.name == Name; };
		return std::ranges::any_of(modifiers, named) || std::ranges::any_of(parted, named);
	};
	for (auto const &modifier : modifiers)
		if (auto parts{bridge_plan::Parted(modifier, Deck, taken)}; parts.has_value())
		{
			if (parts->empty())
				gone.push_back(modifier.name);
			std::ranges::move(*parts, std::back_inserter(parted));
		}
	m_streamer.remove_modifiers(gone);
	m_streamer.modifiers(std::move(parted));
	Box box;
	for (auto const &point : Deck.line)
		box.add({point.x, point.z});
	double constexpr beside{8.0}; // m past the sides of the bridge: the ground the waters left by a track or a road
	auto const reach{Deck.half + beside};
	std::vector<heightmap::water_body> waters;
	std::ranges::copy_if(m_streamer.water(), std::back_inserter(waters), [&box, reach](heightmap::water_body const &Body) { return boxOf(Body.outline).meets(box, reach); });
	std::vector<bridge_plan::GroundPoint> ground;
	// no grass through the deck
	m_streamer.grass(outlineOf(Deck), 0, true);
	m_streamer.reshape(box.low - reach, box.high + reach, [&Deck, &All, &InTheWay, &waters, &ground, Thickness, WaterDepth](double const X, double const Z, float &Height) {
		glm::dvec2 const place{X, Z};
		auto const before{Height};
		auto changed{bridge_plan::Clear(Deck, Thickness, place, Height)};
		auto const bed{false == waters.empty() && All.Through(place) && InTheWay.distance(X, Z, bedFrom) >= bedFrom};
		if (auto const level{bed ? water_plan::LevelAt(waters, place) : std::nullopt}; level.has_value() && Height > *level - WaterDepth)
		{
			Height = static_cast<float>(*level - WaterDepth);
			changed = true;
		}
		if (changed)
			ground.emplace_back(place, before, Height);
		return changed;
	});
	return ground;
}

MapImport::BridgesMade editor_mode::bridges_from_map(MapImport::Bridges const &Order)
{
	MapImport::BridgesMade result;
	std::vector<Box> boxes;
	for (auto const &bridge : Order.bridges)
		boxes.push_back(boxOf(bridge.line));
	std::vector<Way> ways;
	addRoads(boxes, ways);
	addTracks(*terrainModel, boxes, ways);
	auto const ground = [this](glm::dvec2 const &Place, double &Height) { return m_streamer.height_at(Place.x, Place.y, Height, true); };
	auto decks{BridgeDecks().All()};
	auto planned{plannedOf(Order.bridges, ways, ground, decks, result)};
	if (planned.empty())
		return result;

	// what a pier can't stand on: the tracks and the roads which don't go over one of the bridges
	bridge_plan::Decks const all{decks};
	track_points rails;
	track_points roads;
	for (auto const &way : ways)
		if (false == all.Carrying(way.at))
			(way.rails ? rails : roads).add(way.at.x, way.at.z, halfOf(way));
	auto const open = [&rails, &roads](glm::dvec2 const &Place) {
		double constexpr fromRails{3.0};
		double constexpr fromRoads{1.0};
		return rails.distance(Place.x, Place.y, fromRails) >= fromRails && roads.distance(Place.x, Place.y, fromRoads) >= fromRoads;
	};
	track_points inTheWay;
	for (auto const &way : ways)
		if (all.InTheWay(way.at))
			inTheWay.add(way.at.x, way.at.z, halfOf(way));

	// the models and the terrain are one step for Ctrl+Z
	terrain_history_step();
	auto const before{history_room(4)};
	for (auto const &plan : planned)
	{
		std::vector<glm::dvec2> line;
		std::ranges::transform(plan.deck.line, std::back_inserter(line), [](glm::dvec3 const &Point) { return glm::dvec2{Point.x, Point.z}; });
		ground_under(line, plan.deck.half, Order.grid);
	}
	auto const touchup{m_streamer.touch_up()};
	m_streamer.touch_up(false);
	for (auto &plan : planned)
		plan.ground = open_under_bridge(plan.deck, bridge_plan::Thickness(plan.carries, plan.deck.Length()), Order.waterDepth, all, inTheWay);
	m_streamer.touch_up(touchup);
	terrain_history_step();
	forget_ground();

	auto const models{structures_folder()};
	auto const folder{"models/" + models};
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	for (auto const &plan : planned)
	{
		bridge_plan::Site site{.deck = plan.deck, .carries = plan.carries, .material = roadTool->StructureMaterial(), .steel = roadTool->StructureSteel(), .tile = roadTool->StructureTile()};
		site.ground = [&ground, &plan](glm::dvec2 const &Place) {
			auto height{plan.at.y};
			ground(Place, height);
			return height;
		};
		site.open = [&open, &plan](glm::dvec2 const &Place) { return open(Place) && clearOf(plan.source->under, Place); };
		crossing::result made;
		made.mesh = bridge_plan::Build(site).mesh;
		auto kept{true};
		auto *model{roadTool->WriteStructure(folder, models, plan.name, plan.at, made, kept)};
		if (model == nullptr)
		{
			++result.left;
			continue;
		}
		auto const path{folder + model->name().substr(std::string_view{"structure_"}.size()) + ".deck"};
		std::ofstream file{path};
		bridge_plan::Write(file, {plan.deck, plan.ground}, plan.at);
		file.close();
		if (false == file.good())
		{
			ErrorLog("Editor: the deck of a bridge couldn't be written: " + path);
			kept = false;
		}
		if (false == kept)
			++result.unkept;
		EditorSnapshot::array_copy copy;
		copy.model = model;
		copy.uuid = model->uuid;
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
	}
	result.made = step.copies.size();
	if (result.made > 0)
	{
		trim_history();
		m_history.push_back(std::move(step));
		g_redo.clear();
	}
	history_join_since(before);
	return result;
}
