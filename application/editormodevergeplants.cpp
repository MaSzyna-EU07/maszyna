/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// GeoTools, Green strips: the models of the zones. Where none may stand: near the rails and the roads and before the signals; the
// models planted as areas of the area fill (editor/editorFillStore), and those changed by hand kept when a strip is laid again

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editormodevergeline.h"
#include "application/editoruilayer.h"
#include "editor/editorTrackPoints.hpp"
#include "model/AnimModel.h"
#include "utilities/translation.h"
#include "utilities/transparenthash.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <memory>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{

using namespace verge_line;

double constexpr railEdge{0.79}; // m from the axis of a track to the outer edge of its rail: half of 1435 mm and the head of 72 mm
double constexpr pointStep{1.0}; // m between the points the distance to a track is told from
double constexpr crownRoom{1.5}; // m, half the width of a bush at the line of sight to a signal
double constexpr eyeStep{10.0}; // m between the places a signal is looked at from
std::size_t constexpr mostPlants{20000}; // of a strip, as of an area filled

using Models = std::unordered_map<std::string, TAnimModel *, transparent_string_hash, std::equal_to<>>; // by their names

// the way the trains come to the signal by the path of its track, from the signal back
std::vector<glm::dvec2> wayBack(standing_signal const &signal, std::size_t const path, double const wanted)
{
	auto points{PointsAlong(*signal.track, path)};
	if (signal.facing > 0)
		std::ranges::reverse(points);
	auto const nearest{std::ranges::min_element(points, {}, [&signal](glm::dvec2 const &point) { return glm::distance(point, PlanOf(signal.position)); })};
	// two points at least, for the way they lead
	auto const first{std::min<std::ptrdiff_t>(nearest - points.begin(), std::ssize(points) - 2)};
	points.erase(points.begin(), points.begin() + first);
	WalkOn(signal.track, points, wanted);
	return points;
}

// nearby: only of the signals by it, none: of all
std::vector<verge::Sight> sightsOf(std::vector<standing_signal> const &signals, NearLine const *nearby)
{
	std::vector<verge::Sight> sights;
	for (auto const &signal : signals)
	{
		if (signal.track == nullptr || signal.facing == 0 || (nearby != nullptr && false == nearby->Holds(PlanOf(signal.position))))
			continue;
		auto const wanted{verge::SightWanted(signal.kind)};
		verge::Sight sight{.signal = PlanOf(signal.position)};
		for (std::size_t path = 0; path < signal.track->m_paths.size(); ++path)
		{
			auto const way{MeasuredAxis(wayBack(signal, path, wanted))};
			for (double station = 0.0; station <= std::min(wanted, way.Size() > 0 ? way.station.back() : 0.0); station += eyeStep) // NOSONAR: a double, the places needn't be exact
				sight.eyes.push_back(verge::PointAt(way, station));
		}
		sights.push_back(std::move(sight));
	}
	return sights;
}

struct Nearness
{
	track_points rails;
	track_points roads;
	std::vector<verge::Sight> sights;
	double fromRails{0.0}; // m from the axes
	double fromRoads{0.0};

	bool operator()(glm::dvec2 const &place) const
	{
		return rails.distance(place.x, place.y, fromRails) < fromRails || (fromRoads > 0.0 && roads.distance(place.x, place.y, fromRoads) < fromRoads) || verge::InSight(sights, place, crownRoom);
	}
};

// the area with only its models changed or removed by hand left in it; byHand: their places, with the m round them where nothing new
// is planted
fill_store::area onlyByHand(fill_store::area area, Models const &standing, std::vector<std::pair<glm::dvec2, double>> &byHand)
{
	auto const pose = [&area, &standing](std::size_t const number) -> std::optional<fill_store::Pose> {
		auto const model{standing.find(fill_store::model_name(area.id, number))};
		if (model == standing.end())
			return std::nullopt;
		return fill_store::Pose{model->second->location(), model->second->Angles(), model->second->Scale()};
	};
	auto left{fill_store::ChangedByHand(area.outline, area.plants, area.scale_min != 1.0f || area.scale_max != 1.0f, pose)};
	auto const spacing{static_cast<double>(area.spacing)};
	for (std::size_t i = 0; i < left.plants.size(); ++i)
	{
		byHand.emplace_back(PlanOf(left.outline[i]), std::max(0.25, 0.5 * spacing));
		if (auto const stands{pose(left.plants[i].number)})
			byHand.emplace_back(PlanOf(stands->position), std::max(0.25, spacing));
	}
	area.outline = std::move(left.outline);
	area.plants = std::move(left.plants);
	return area;
}

// the area of the strip; none when it isn't there any more, or the id is one of another area by now
fill_store::area const *areaOf(std::string_view const strip, std::string const &id)
{
	auto const *known{id.empty() ? nullptr : fill_store::find(id)};
	return known != nullptr && known->strip == strip ? known : nullptr;
}

// how each model just planted stands, to tell later whether it was changed; those which couldn't be put are left out
void takeDown(fill_store::area &area, Models const &standing, std::size_t const from)
{
	auto kept{from};
	for (auto i{from}; i < area.plants.size(); ++i)
	{
		auto const model{standing.find(fill_store::model_name(area.id, area.plants[i].number))};
		if (model == standing.end())
			continue;
		area.plants[kept] = area.plants[i];
		area.plants[kept].yaw = model->second->Angles().y;
		area.plants[kept].scale = model->second->Scale().x;
		area.outline[kept] = model->second->location();
		++kept;
	}
	area.plants.resize(kept);
	area.outline.resize(kept);
}

Models byName(std::vector<TAnimModel *> const &models)
{
	Models named;
	for (auto *model : models)
		named.try_emplace(model->name(), model);
	return named;
}

std::string trimmed(std::string_view const text)
{
	auto const first{text.find_first_not_of(" \t\r")};
	return first == std::string_view::npos ? std::string{} : std::string{text.substr(first, text.find_last_not_of(" \t\r") - first + 1)};
}

} // namespace

VergeTool::Taken editor_mode::verge_too_near(VergeTool::Line const &Line, VergeRoom const &Room)
{
	auto nearness{std::make_shared<Nearness>()};
	NearLine const nearby{Line.axis};
	auto const away = [&nearby](glm::dvec3 const &Point) { return false == nearby.Holds(PlanOf(Point)); };
	nearness->rails.gather(1, pointStep, away);
	nearness->roads.gather(2, pointStep, away);
	// the nearest point may lie half a step along the track from the place
	auto const alongTrack = [](double const Aside) { return std::hypot(Aside, 0.5 * pointStep); };
	nearness->fromRails = alongTrack(railEdge + std::max(0.0, Room.rails));
	nearness->fromRoads = Room.roads > 0.0 ? alongTrack(Room.roads) : 0.0;
	if (Room.signals)
	{
		std::vector<standing_signal> signals;
		standing_signals(signals, true);
		nearness->sights = sightsOf(signals, &nearby);
	}
	return [nearness = std::move(nearness)](glm::dvec2 const &Place) { return (*nearness)(Place); };
}

model_set_ref editor_mode::verge_set(VergeCover::Models const &Models) const
{
	model_set_ref set{.kind = static_cast<model_set_ref::source>(std::clamp(Models.source, 0, 2)), .id = Models.set};
	if (set.kind != model_set_ref::source::nodebank || Models.group.empty())
		return set;
	// the groups are known by their numbers, which change with the node bank: the name tells the right one
	auto const groups{ui()->nodebank().group_names()};
	if (set.id >= 0 && set.id < std::ssize(groups) && trimmed(groups[static_cast<std::size_t>(set.id)]) == trimmed(Models.group))
		return set;
	auto const named{std::ranges::find(groups, trimmed(Models.group), trimmed)};
	set.id = named != groups.end() ? static_cast<int>(named - groups.begin()) : -1;
	return set;
}

std::vector<std::string> editor_mode::verge_templates(VergeCover::Models const &Models) const
{
	std::vector<std::string> templates;
	auto const set{verge_set(Models)};
	if (set.kind == model_set_ref::source::manual || set.id < 0)
		return templates;
	for (auto const *entry : ui()->nodebank().set_entries(set))
		if (false == entry->empty())
			templates.push_back(*entry);
	return templates;
}

fill_store::area editor_mode::verge_clear_plants(std::string const &Id, bool const Keep, std::vector<std::pair<glm::dvec2, double>> &ByHand)
{
	auto const known{*fill_store::find(Id)};
	auto const standing{byName(fill_area_models(Id))};
	auto left{known};
	left.plants.clear();
	left.outline.clear();
	if (Keep)
		left = onlyByHand(known, standing, ByHand);
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> stay;
	for (auto const &plant : left.plants)
		stay.insert(fill_store::model_name(Id, plant.number));
	for (auto const &[name, model] : standing)
	{
		if (stay.contains(name))
			continue;
		if (m_node == model)
		{
			m_node = nullptr;
			ui()->set_node(nullptr);
		}
		erase_model(model);
	}
	return left;
}

std::size_t editor_mode::verge_add_plants(fill_store::area &Area, std::vector<verge::Plant> const &Plants, std::size_t const Drawn)
{
	std::size_t number{0};
	for (auto const &plant : Area.plants)
		number = std::max(number, plant.number + 1);
	auto const from{Area.plants.size()};
	for (auto const &plant : Plants)
	{
		double height{0.0};
		if (false == m_streamer.height_at(plant.at.x, plant.at.y, height, true))
			continue;
		Area.outline.emplace_back(plant.at.x, height, plant.at.y);
		auto &added{Area.plants.emplace_back()};
		added.number = number++;
		added.model = std::min(static_cast<std::size_t>(plant.pick * static_cast<double>(Drawn)), std::max<std::size_t>(Drawn, 1) - 1);
		added.turn = plant.turn;
		added.size = plant.size;
	}
	std::size_t target{0};
	std::size_t unsupported{0};
	place_fill_area(Area, target, unsupported);
	takeDown(Area, byName(fill_area_models(Area.id)), from);
	return Area.plants.size() - from;
}

editor_mode::verge_planted editor_mode::verge_plant(verge_planting const &Order, std::vector<std::string> &Areas)
{
	struct Zone
	{
		std::optional<fill_store::area> before;
		fill_store::area after;
		std::vector<EditorSnapshot::fill_model> models; // as they stood
	};
	std::vector<Zone> zones(std::max(Areas.size(), Order.covers.size()));
	std::vector<std::pair<glm::dvec2, double>> byHand;
	verge_planted result{.most = mostPlants};
	// first the models as they were planted are taken away in all the zones, so what was changed by hand in one counts in the others
	for (std::size_t i = 0; i < Areas.size(); ++i)
	{
		auto const *known{areaOf(Order.strip, Areas[i])};
		if (known == nullptr)
			continue;
		zones[i].before = *known;
		zones[i].models = fill_models_now(known->id);
		zones[i].after = verge_clear_plants(Areas[i], Order.keep, byHand);
		result.left += zones[i].after.plants.size();
	}
	auto const free = [&byHand](glm::dvec2 const &Place) { return std::ranges::none_of(byHand, [&Place](auto const &By) { return glm::distance(By.first, Place) < By.second; }); };
	Areas.assign(zones.size(), {});
	auto room{mostPlants};
	for (std::size_t i = 0; i < zones.size(); ++i)
	{
		auto &[before, area, models]{zones[i]};
		std::vector<verge::Plant> plants;
		auto const drawn{i < Order.covers.size() ? verge_dress(area, Order.covers[i]) : 0};
		if (drawn > 0)
			std::ranges::copy_if(Order.plants, std::back_inserter(plants), [i, &free](verge::Plant const &Plant) { return Plant.zone == i && free(Plant.at); });
		if (plants.size() > room)
		{
			result.skipped += plants.size() - room;
			plants.resize(room);
		}
		if (false == before.has_value() && plants.empty())
			continue;
		if (false == before.has_value())
		{
			area.id = fill_store::next_id();
			area.strip = Order.strip;
			area.label = format(STR_C("%s, zone %zu"), Order.label.c_str(), i + 1);
			area.layer = scene::Layers.active();
			area.at_point = 1;
			area.models_as_ground = false;
		}
		room -= verge_add_plants(area, plants, drawn);
		auto const id{area.id};
		area.objects = static_cast<std::size_t>(std::ranges::count(area.plants, false, &fill_store::Plant::gone));
		std::optional<fill_store::area> after;
		if (area.plants.empty())
			fill_store::forget(id);
		else
		{
			fill_store::put(area);
			after = std::move(area);
			Areas[i] = id;
		}
		if (false == before.has_value() && false == after.has_value())
			continue;
		push_fill_step(id, std::move(before), std::move(after), std::move(models));
		m_history.back().joined = true;
		m_history.back().fill->laid = fill_models_now(id);
	}
	return result;
}

std::size_t editor_mode::verge_dress(fill_store::area &Area, VergeCover const &Cover) const
{
	auto const templates{verge_templates(Cover.models)};
	if (templates.empty() || Cover.shape.density <= 0.0)
		return 0;
	// the models changed by hand, all the area has left by now, stay the ones they are
	fill_store::ChangeTemplates(Area.templates, Area.plants, templates);
	Area.set_kind = Cover.models.source;
	Area.set_id = verge_set(Cover.models).id;
	Area.density = static_cast<float>(Cover.shape.density * 100.0); // to the hectare
	Area.spacing = static_cast<float>(Cover.shape.spacing);
	Area.scale_min = std::max(0.01f, std::min(Cover.models.scaleLeast, Cover.models.scaleMost));
	Area.scale_max = std::max(0.01f, std::max(Cover.models.scaleLeast, Cover.models.scaleMost));
	return templates.size();
}

std::string editor_mode::verge_check(std::string const &Id)
{
	auto const book{verge_book()};
	auto const *strip{book->Find(Id)};
	if (strip == nullptr)
		return "no strip " + Id;
	track_bed::Axis places;
	for (auto const &area : strip->plants)
		if (areaOf(Id, area) != nullptr)
			for (auto const *model : fill_area_models(area))
				places.points.push_back(PlanOf(model->location()));
	// told anew from the tracks themselves, with their points closer than those it was planted by
	NearLine const nearby{places};
	auto const away = [&nearby](glm::dvec3 const &Point) { return false == nearby.Holds(PlanOf(Point)); };
	track_points rails;
	track_points roads;
	rails.gather(1, 0.25, away);
	roads.gather(2, 0.25, away);
	std::vector<standing_signal> signals;
	standing_signals(signals, true);
	// the signals farther along the line may have to be seen past the models as well
	auto const sights{sightsOf(signals, nullptr)};
	double constexpr reach{100.0};
	auto nearestRail{reach + 1.0};
	auto nearestRoad{reach + 1.0};
	std::size_t hiding{0};
	for (auto const &at : places.points)
	{
		nearestRail = std::min(nearestRail, rails.distance(at.x, at.y, reach) - railEdge);
		nearestRoad = std::min(nearestRoad, roads.distance(at.x, at.y, reach));
		hiding += verge::InSight(sights, at, crownRoom) ? 1 : 0;
	}
	auto const read{std::ranges::count_if(signals, [](standing_signal const &Signal) { return Signal.track != nullptr && Signal.facing != 0; })};
	return std::format("models {} nearest rail {:.2f} nearest road {:.2f} signals {} with a track {} hidden by a model {}", places.points.size(), nearestRail, nearestRoad, signals.size(), read, hiding);
}
