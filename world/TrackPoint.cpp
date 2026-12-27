/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the points of the train protection on the tracks

#include "stdafx.h"
#include "world/TrackPoint.h"

#include "model/AnimModel.h"
#include "physics/components/atp.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/Event.h"
#include "world/EtcsBalise.h"
#include "world/MemCell.h"
#include "world/Segment.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "world/worldimport.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>

namespace
{

double constexpr kModelRange{400.0}; // [m] the model is drawn from, as rezonator.inc draws its own
double constexpr kWayReach{0.25}; // [m] either way of the point, for the way its track goes there

// a rail track a point can lie on: a plain one, switches and crossings have more than one path
bool usable(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && Track.eType == tt_Normal && false == Track.m_editorremoved && Track.CurrentSegment() != nullptr;
}

glm::dvec3 pointAt(TSegment const &Segment, double const Distance)
{
	glm::dvec3 point{0.0};
	glm::vec3 angles{0.f};
	Segment.RaPositionGet(Distance, point, angles);
	return point;
}

// the place of the path of a track nearest to a point
struct TrackPlace
{
	double offset{0.0}; // [m] from the start of the path
	double distance{std::numeric_limits<double>::max()}; // [m] of the point from the axis there
};

TrackPlace nearestPlace(TSegment const &Segment, glm::dvec3 const &Point)
{
	auto const length{Segment.GetLength()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(length)))};
	auto const step{length / steps};
	auto const distance_at = [&Segment, &Point](double const Offset) { return glm::distance(pointAt(Segment, Offset), Point); };
	auto best{0};
	auto bestdistance{distance_at(0.0)};
	for (int i = 1; i <= steps; ++i)
	{
		auto const distance{distance_at(i * step)};
		if (distance < bestdistance)
		{
			bestdistance = distance;
			best = i;
		}
	}
	// the nearest place lies within a step of the nearest sample: narrowed down to a millimetre or so
	auto low{std::max(0.0, (best - 1) * step)};
	auto high{std::min(length, (best + 1) * step)};
	for (int i = 0; i < 40; ++i)
	{
		if (false == (high - low > 1e-4))
			break;
		auto const left{low + (high - low) / 3.0};
		auto const right{high - (high - low) / 3.0};
		if (distance_at(left) < distance_at(right))
			high = right;
		else
			low = left;
	}
	auto const offset{0.5 * (low + high)};
	return {offset, distance_at(offset)};
}

// the rail track whose axis passes the nearest to the point, within Reach of it
TTrack *nearestTrack(glm::dvec3 const &Point, double const Reach, double &Offset)
{
	TTrack *result{nullptr};
	auto best{Reach};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == usable(*track))
			continue;
		// the path lies within its chord from the middle of its ends
		if (glm::distance(track->location(), Point) > 2.0 * track->radius() + Reach + 1.0)
			continue;
		auto const place{nearestPlace(*track->CurrentSegment(), Point)};
		if (place.distance > best)
			continue;
		best = place.distance;
		Offset = place.offset;
		result = track;
	}
	return result;
}

// [degrees] the heading of a way in the plan, as the editor gives the headings of the signals
double headingOf(glm::dvec3 const &Way)
{
	auto const degrees{std::atan2(Way.x, Way.z) * 180.0 / std::numbers::pi};
	return degrees < 0.0 ? degrees + 360.0 : degrees;
}

} // namespace

TrackPoint::TrackPoint(scene::node_data const &Nodedata) : basic_node(Nodedata) {}

void TrackPoint::ImportFrom(cParser &Input, glm::dvec3 const &Offset)
{
	std::vector<std::string> problems;
	auto read{ReadTrackPoint(Input, problems)};
	ImportFrom(std::move(read), problems, Offset);
}

void TrackPoint::ImportFrom(TrackPointDefinition Definition, std::vector<std::string> const &Problems, glm::dvec3 const &Offset)
{
	definition = std::move(Definition);
	// with world.planet the point goes onto the body, as the other points of the scenery do
	definition.position = world_geometry::scenery_point(definition.position + Offset);
	for (auto const &problem : Problems)
		ErrorLog(std::format("Bad scenario: track point \"{}\": {}", m_name, problem));
	location(definition.position);
}

void TrackPoint::Define(TrackPointDefinition const &Definition)
{
	definition = Definition;
	location(definition.position);
	m_area.radius = -1.f;
}

bool TrackPoint::Bind()
{
	Unbind();
	if (m_editorremoved)
		return false;
	TTrack *found{nullptr};
	auto along{0.0};
	if (false == definition.track.empty())
	{
		found = simulation::Paths.find(definition.track);
		if (found != nullptr && usable(*found))
			along = nearestPlace(*found->CurrentSegment(), definition.position).offset;
		else
			found = nullptr;
	}
	if (found == nullptr)
		found = nearestTrack(definition.position, kTrackPointReach, along);
	if (found == nullptr)
		return false;
	auto const &segment{*found->CurrentSegment()};
	auto const length{segment.GetLength()};
	track = found;
	offset = std::clamp(along, 0.0, length);
	place = pointAt(segment, offset);
	// level: across the vertical of the body there, the y of the world only on the plane
	auto const tangent{world_geometry::level_vector(place, pointAt(segment, std::min(length, offset + kWayReach)) - pointAt(segment, std::max(0.0, offset - kWayReach)))};
	way = glm::length(tangent) > 1e-9 ? glm::normalize(tangent) : glm::dvec3{0.0, 0.0, 1.0};
	location(place);
	if (false == definition.memcell.empty())
	{
		memcell = simulation::Memory.find(definition.memcell);
		if (memcell == nullptr)
			ErrorLog(std::format(R"(Bad scenario: track point "{}" can't find memcell "{}")", m_name, definition.memcell));
	}
	for (auto const *name : {&definition.event, &definition.eventAlong, &definition.eventAgainst})
		if (false == name->empty() && simulation::Events.FindEvent(*name) == nullptr)
			ErrorLog(std::format(R"(Bad scenario: track point "{}" can't find event "{}")", m_name, *name));
	return true;
}

void TrackPoint::Unbind()
{
	track = nullptr;
	memcell = nullptr;
}

glm::dvec3 TrackPoint::Facing() const
{
	return definition.facing == TrackPointFacing::against ? -way : way;
}

bool TrackPoint::ReadBy(bool const Along) const
{
	return track != nullptr && false == m_editorremoved && TrackPointReadBy(definition.facing, Along);
}

void TrackPoint::RunEvents(bool const Along, bool const Read, TDynamicObject const *Owner) const
{
	for (auto const &name : TrackPointEvents(definition, Along, Read))
		if (auto *found{simulation::Events.FindEvent(name)}; found != nullptr)
			simulation::Events.AddToQuery(found, Owner);
}

std::string TrackPoint::Variant() const
{
	return memcell != nullptr ? ToLower(memcell->Text()) : std::string{};
}

physics::AtpTelegram TrackPoint::Telegram(bool const Along) const
{
	auto telegram{TrackPointTelegram(definition, m_name, Along)};
	if (memcell != nullptr)
	{
		telegram.switched = true;
		telegram.cellText = memcell->Text();
		telegram.cellValue1 = memcell->Value1();
		telegram.cellValue2 = memcell->Value2();
	}
	return telegram;
}

void TrackPoint::Show()
{
	Hide();
	if (definition.model.has_value())
		showModel(*definition.model);
}

void TrackPoint::Preview(TrackPointModel const &Look)
{
	Hide();
	showModel(Look);
}

void TrackPoint::showModel(TrackPointModel const &Look)
{
	if (m_editorremoved || track == nullptr || Look.file.empty() || simulation::Region == nullptr || false == simulation::TrackPoints.ModelsReady())
		return;
	auto const &look{Look};
	// on a curved body (world.planet) the models stand in the local axes at the point: the heading is taken in them, and they are the
	// basis of the models
	auto const &body{world_geometry::current_body()};
	auto const axes{world_geometry::local_frame(body, place)};
	// the frame of the model is turned as a signal facing the trains is, the way the editor turns rezonator.inc
	auto frame{headingOf(body.curved() ? axes * Facing() : Facing()) + 180.0};
	if (frame >= 360.0)
		frame -= 360.0;
	auto const entry{std::format("node {} 0 none model 0 0 0 0 {} {} endmodel", kModelRange, look.file, look.skin.empty() ? std::string{"none"} : look.skin)};
	// a balise group has a model for each of its balises, the way the trains it faces run from the point on
	auto const count{definition.system == physics::AtpSystem::etcs ? EtcsBaliseCount(definition).count : 1};
	auto const ahead{glm::dot(Facing(), way) >= 0.0 ? 1.0 : -1.0};
	auto const &segment{*track->CurrentSegment()};
	for (int i = 0; i < count; ++i)
	{
		auto const along{std::clamp(offset + ahead * kEtcsBaliseSpacing * i, 0.0, segment.GetLength())};
		auto const shift{glm::rotateY(look.offset, glm::radians(frame))};
		auto const at{pointAt(segment, along) + (body.curved() ? glm::transpose(axes) * shift : shift)};
		auto *instance{simulation::State.create_model(entry, "none", at)};
		if (instance == nullptr)
			continue;
		// not a part of the scenery: no layer of it, not saved, not edited; the point is
		scene::Layers.count(instance->layer(), scene::layer_item::model, -1);
		instance->layer(null_handle);
		instance->m_dirty = false;
		instance->m_generated = true;
		simulation::Region->erase(instance);
		instance->Angles(glm::vec3{static_cast<float>(look.rotation.x), static_cast<float>(frame + look.rotation.y), static_cast<float>(look.rotation.z)});
		instance->Scale(glm::vec3{look.scale});
		if (body.curved())
			instance->basis(glm::transpose(axes));
		simulation::Region->insert(instance);
		models.push_back(instance);
	}
	++scene::node_state_version;
}

bool TrackPoint::Shows(scene::basic_node const *Node) const
{
	return Node != nullptr && std::ranges::find(models, Node) != models.end();
}

void TrackPoint::FollowCell() const
{
	if (memcell == nullptr)
		return;
	auto const shown{false == physics::Atp::Hidden(memcell->Text())};
	for (auto *instance : models)
		instance->visible(shown);
}

void TrackPoint::Hide()
{
	if (models.empty())
		return;
	for (auto *instance : models)
		simulation::State.delete_model(instance);
	models.clear();
	++scene::node_state_version;
}

float TrackPoint::radius_() const
{
	return 1.f;
}

// serialize() subclass details, sends content of the subclass to provided stream
void TrackPoint::serialize_(std::ostream &Output) const
{
	// the points aren't kept in the binary terrain file, they're read from the scenery each time
	static_cast<void>(Output);
}

// deserialize() subclass details, restores content of the subclass from provided stream
void TrackPoint::deserialize_(std::istream &Input)
{
	static_cast<void>(Input);
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void TrackPoint::export_as_text_(std::ostream &Output) const
{
	Output << TrackPointText(definition) << "\n";
}

void TrackPointTable::Bind()
{
	for (auto *point : m_items)
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		if (false == point->Bind())
		{
			auto const &position{point->Definition().position};
			ErrorLog(std::format("Bad scenario: track point \"{}\" at {:.2f} {:.2f} {:.2f} lies on no rail track{}", point->name(), position.x, position.y, position.z,
			                     point->Definition().track.empty() ? std::string{} : std::format(" (it names \"{}\")", point->Definition().track)));
		}
	}
	Reindex();
}

void TrackPointTable::CreateModels()
{
	modelsPlaced = true;
	for (auto *point : m_items)
		if (point != nullptr)
			point->Show();
}

void TrackPointTable::FollowCells() const
{
	for (auto const *point : m_items)
		if (point != nullptr)
			point->FollowCell();
}

void TrackPointTable::Reindex()
{
	index.clear();
	for (auto *point : m_items)
		if (point != nullptr && false == point->m_editorremoved && point->Track() != nullptr)
			index[point->Track()].push_back(point);
	for (auto &[track, points] : index)
		std::ranges::sort(points, {}, &TrackPoint::Offset);
}

std::vector<TrackPoint *> const *TrackPointTable::On(TTrack const *Track) const
{
	auto const found{index.find(Track)};
	return found != index.end() ? &found->second : nullptr;
}

TrackPoint *TrackPointTable::OfModel(scene::basic_node const *Node) const
{
	if (Node == nullptr)
		return nullptr;
	auto const found{std::ranges::find_if(m_items, [Node](TrackPoint const *Point) { return Point != nullptr && Point->Shows(Node); })};
	return found != m_items.end() ? *found : nullptr;
}
