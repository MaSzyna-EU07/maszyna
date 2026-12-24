/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the track side of the ETCS made up from the route set ahead of the train

#include "stdafx.h"
#include "vehicle/etcstrackside.h"

#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "world/EtcsBalise.h"
#include "world/TrackPoint.h"

#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Segment.h"
#include "world/Track.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <string>
#include <typeinfo>
#include <vector>

namespace etcstrackside
{

namespace
{


// the path of a track a walk is on: the walks start only on a track with a segment (walkable()) and step on only onto one with it
// (stepOn())
TSegment const &segmentOf(TTrack const &Track, int const Path)
{
	if (Path >= 0 && Path < 2 && Track.eType == tt_Switch && Track.SwitchExtension != nullptr && Track.SwitchExtension->Segments[Path] != nullptr)
		return *Track.SwitchExtension->Segments[Path];
	return *Track.CurrentSegment();
}

// a place a walk along the route can start from: on a track with a segment. no segment, no route
bool walkable(RoutePlace const &Place)
{
	return Place.track != nullptr && Place.track->CurrentSegment() != nullptr;
}

glm::dvec3 pointOn(TSegment const &Segment, double const Offset)
{
	glm::dvec3 point{0.0};
	glm::vec3 angles{0.f};
	Segment.RaPositionGet(Offset, point, angles);
	return point;
}

// [m] along the path, of its place nearest to the point
double offsetOn(TSegment const &Segment, glm::dvec3 const &Point)
{
	auto const length{Segment.GetLength()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(length)))};
	auto best{0.0};
	auto nearest{glm::distance(pointOn(Segment, 0.0), Point)};
	for (int i = 1; i <= steps; ++i)
	{
		auto const offset{length * i / steps};
		if (auto const distance{glm::distance(pointOn(Segment, offset), Point)}; distance < nearest)
		{
			nearest = distance;
			best = offset;
		}
	}
	return best;
}

// the place onto the track joined at the end it runs to, along the route set. returns: false where it ends
bool stepOn(RoutePlace &At)
{
	auto direction{static_cast<double>(At.way)};
	auto *next{At.track->Connected(At.way, direction, At.track->eType == tt_Switch ? At.path : -1)};
	if (next == nullptr || next->eType == tt_Cross || next->CurrentSegment() == nullptr)
		return false;
	auto path{-1};
	if (auto const *extension{next->SwitchExtension.get()}; next->eType == tt_Switch && direction < 0.0 && extension != nullptr)
	{
		// run onto from the frog: the path it came off
		auto const &nexts{extension->pNexts};
		if (auto const found{std::ranges::find(nexts, At.track)}; found != std::end(nexts))
			path = static_cast<int>(found - std::begin(nexts));
	}
	auto const *previous{At.track};
	At.track = next;
	At.path = path;
	At.way = direction > 0.0 ? 1 : -1;
	At.offset = At.way > 0 ? 0.0 : segmentOf(*next, path).GetLength();
	static_cast<void>(previous);
	return true;
}

// [m] a place so near an end of its track is at that end
double constexpr kEndTolerance{0.5};
// the most tracks a walk along the route goes over: a ring of tracks of no length can't hold it up
int constexpr kMostTracks{10000};

// a walk along the route a metre at a time, for the samples of NearestOnRoute()
struct SampleWalk
{
	RoutePlace at; // on the track walked, the way walked
	double entered{0.0}; // [m] walked to where the walk came onto that track
	double from{0.0}; // [m] along its path, where the walk came onto it

	// onto the track the route is on Distance [m] from the start of the walk: false where the tracks end
	bool reach(double const Distance)
	{
		// a ring of tracks of no length can't hold the walk up
		for (int tracks = 0; tracks < 64; ++tracks)
		{
			auto const length{segmentOf(*at.track, at.path).GetLength()};
			auto const room{std::max(at.way > 0 ? length - from : from, 0.0)};
			if (Distance - entered <= room)
				return true;
			entered += room;
			if (false == stepOn(at))
				return false;
			from = at.offset;
		}
		return false;
	}

	// the place Distance [m] from the start of the walk, on the track reached
	RoutePlace placeAt(double const Distance) const { return {at.track, at.path, from + at.way * (Distance - entered), at.way}; }
};

// the points of the route every metre from the place, as far as Reach, ahead or back, and where each lies, the way the train runs
void sampleRoute(RoutePlace const &At, bool const Ahead, double const Reach, std::vector<RouteSample> &Samples, std::vector<RoutePlace> &Places)
{
	SampleWalk walk{At, 0.0, At.offset};
	if (false == Ahead)
		walk.at.way = -At.way;
	for (int metre = 1; metre <= static_cast<int>(Reach); ++metre)
	{
		auto const distance{static_cast<double>(metre)};
		if (false == walk.reach(distance))
			return;
		auto place{walk.placeAt(distance)};
		Samples.emplace_back(Ahead ? distance : -distance, pointOn(segmentOf(*place.track, place.path), place.offset));
		if (false == Ahead)
			place.way = -place.way;
		Places.push_back(place);
	}
}

// the crossing warning disc a balise group belongs to, read from its memory cell (<disc>_sem_mem of the templates of the discs)
// as its encoder reads the disc, wherever the scenery has the event the trains read it by: [m] from the place, near it
std::optional<RouteEvent> boundDisc(std::string const &Disc, RoutePlace const &Place)
{
	auto const *cell{simulation::Memory.find(Disc + "_sem_mem")};
	if (cell == nullptr)
		return std::nullopt;
	auto routeEvent{RouteEventOf(cell->Command(), cell->Value1(), cell->Value2(), 0.0)};
	if (false == routeEvent.has_value() || routeEvent->kind != RouteEvent::Kind::crossingDisc)
		return std::nullopt;
	// [m] along the route ahead to where it runs nearest to the cell
	auto const stretches{RouteStretches(Place, 2.0 * kSignalNear)};
	std::optional<double> along;
	auto nearest{std::numeric_limits<double>::max()};
	for (auto const &stretch : stretches)
	{
		auto const at{RouteDistance(stretches, stretch.track, cell->location())};
		auto const point{at.has_value() ? RoutePoint(stretches, *at) : std::nullopt};
		if (point.has_value() && glm::distance(*point, cell->location()) < nearest)
		{
			nearest = glm::distance(*point, cell->location());
			along = at;
		}
	}
	if (false == along.has_value() || *along >= kSignalNear)
		return std::nullopt;
	routeEvent->at = *along;
	return routeEvent;
}

// the event of the track read: itself, or for a crossing warning disc of the older templates (top.inc, tsosp.inc of the scenery
// folder), whose multiple event on the track sets off the getvalues of its cell and its lamps, that getvalues, as the encoder of the
// disc reads the disc (Ir-1b § 2 ust. 8)
basic_event const *readEvent(basic_event const &Event)
{
	auto const *multiple{dynamic_cast<multi_event const *>(&Event)};
	if (multiple == nullptr)
		return &Event;
	for (auto const *child : multiple->children())
	{
		if (child == nullptr || typeid(*child) != typeid(getvalues_event))
			continue;
		if (auto const command{child->input_command()}; command == TCommandType::cm_SetProximityVelocity || command == TCommandType::cm_PointVelocity)
			return child;
	}
	return &Event;
}

// the events of the track for the way the train runs, ahead of where it is, by their place: the signals and the speeds
std::vector<RouteEvent> eventsOf(RoutePlace const &At, double const To, double const Walked)
{
	std::vector<RouteEvent> events;
	auto const &list{At.way > 0 ? At.track->m_events2 : At.track->m_events1};
	auto const &segment{segmentOf(*At.track, At.path)};
	auto const low{std::min(At.offset, To)};
	auto const high{std::max(At.offset, To)};
	for (auto const &[name, linked] : list)
	{
		if (linked == nullptr)
			continue;
		auto const *trackEvent{readEvent(*linked)};
		auto routeEvent{RouteEventOf(trackEvent->input_command(), trackEvent->input_value(1), trackEvent->input_value(2), 0.0)};
		if (false == routeEvent.has_value())
			continue;
		// SetProximityVelocity put by a sign (W 9, W 14) announces a limit; only that of a memory cell is a crossing warning disc,
		// as only a getvalues event is a signal for the AI
		if (trackEvent->input_command() == TCommandType::cm_SetProximityVelocity && typeid(*trackEvent) != typeid(getvalues_event))
			continue;
		// a signal is where its memory cell is, by the route: past the end of the track of its event, if it stands beyond it
		auto const at{offsetOn(segment, trackEvent->input_location())};
		if (at < low - kEndTolerance || at > high + kEndTolerance)
			continue;
		auto const nearest{NearestOnRoute({At.track, At.path, at, At.way}, trackEvent->input_location())};
		auto const place{Walked + std::abs(at - At.offset) + nearest.shift};
		// one whose cell stands behind the start of the walk is passed already
		if (place < -kEndTolerance)
			continue;
		routeEvent->at = std::max(place, 0.0);
		events.push_back(*routeEvent);
	}
	std::ranges::sort(events, {}, &RouteEvent::at);
	return events;
}

// the stop markers of level 2 on the track for the way the train runs, ahead of where it is
void markersOf(RouteFacts &Facts, RoutePlace const &At, double const To, double const Walked)
{
	auto const *points{simulation::TrackPoints.On(At.track)};
	if (points == nullptr)
		return;
	auto const low{std::min(At.offset, To)};
	auto const high{std::max(At.offset, To)};
	for (auto const *point : *points)
	{
		if (auto const &definition{point->Definition()}; definition.system != physics::AtpSystem::etcs || definition.kind != kEtcsMarkerKind || false == point->ReadBy(At.way > 0))
			continue;
		if (point->Offset() < low - 0.5 || point->Offset() > high + 0.5)
			continue;
		Facts.events.emplace_back(Walked + std::abs(point->Offset() - At.offset), RouteEvent::Kind::marker, 0.0, 0.0);
	}
}

// the stretch of a track the route runs along taken into the facts
void alongTrack(RouteFacts &Facts, RoutePlace const &At, double const To, double const Walked)
{
	auto const *track{At.track};
	auto const velocity{track->VelocityGet()};
	Facts.trackSpeeds.emplace_back(Walked, velocity > 0.0 ? velocity : 0.0);
	// run onto from the frog along the path it came off, from the blades along the one it is set to
	if (auto const path{At.path >= 0 ? At.path : track->GetSwitchState()}; track->eType == tt_Switch && path > 0)
		Facts.divergingSwitches.push_back(Walked);
	auto const &segment{segmentOf(*track, At.path)};
	if (auto const run{std::abs(To - At.offset)}; run > 1.0)
	{
		// in whole per mille, as the track tells it: a new gradient only where it changes. the rise along the vertical of the body, which y
		// of the world is only on the plane
		auto const rise{world_geometry::height_above_body(pointOn(segment, To)) - world_geometry::height_above_body(pointOn(segment, At.offset))};
		auto const gradient{std::round(rise / run * 1000.0)};
		if (Facts.gradients.empty() || Facts.gradients.back().gradient != gradient)
			Facts.gradients.push_back({Walked, gradient});
	}
	auto const events{eventsOf(At, To, Walked)};
	Facts.events.insert(Facts.events.end(), events.begin(), events.end());
	markersOf(Facts, At, To, Walked);
	// a vehicle on a track ahead; the one the head is on holds the train itself
	if (Walked > 0.0 && false == track->IsEmpty())
		Facts.events.emplace_back(Walked, RouteEvent::Kind::occupied, 0.0, 0.0);
	std::ranges::stable_sort(Facts.events, {}, &RouteEvent::at);
}

// the events of the tracks behind the place whose memory cells stand ahead of it: a signal standing past the end of the track of
// its event, read by a balise group or a train already past that end
void eventsBehind(RouteFacts &Facts, RoutePlace const &Start)
{
	auto back{Start};
	back.way = -Start.way;
	// [m] from the place back to the end of the track it is on
	auto behind{Start.way > 0 ? Start.offset : segmentOf(*Start.track, Start.path).GetLength() - Start.offset};
	for (int tracks = 0; tracks < kMostTracks; ++tracks)
	{
		if (false == (behind < kSignalSearch) || false == stepOn(back))
			break;
		auto const length{segmentOf(*back.track, back.path).GetLength()};
		// the track behind, walked the way the train runs: from its end farther from the place to the one nearer
		RoutePlace const along{back.track, back.path, back.way > 0 ? length : 0.0, -back.way};
		auto const events{eventsOf(along, back.offset, -(behind + length))};
		Facts.events.insert(Facts.events.end(), events.begin(), events.end());
		behind += length;
	}
	std::ranges::stable_sort(Facts.events, {}, &RouteEvent::at);
}

// a signal at stop beyond the one of the group was found, or for the radio block centre an occupied track: nothing past it is told
bool endedBeyondGroup(RouteFacts const &Facts, bool const Radio)
{
	return std::ranges::any_of(Facts.events, [Radio](RouteEvent const &Event) {
		return (Event.AtStop() && false == Event.LetsOn() && Event.at >= kSignalNear) || (Radio && Event.kind == RouteEvent::Kind::occupied);
	});
}

RouteFacts walkRoute(RouteRequest const &Request)
{
	RouteFacts facts;
	if (false == walkable(Request.place))
		return facts;
	auto at{Request.place};
	auto walked{0.0};
	eventsBehind(facts, at);
	for (int tracks = 0; tracks < kMostTracks && at.track != nullptr; ++tracks)
	{
		auto const length{segmentOf(*at.track, at.path).GetLength()};
		auto const room{at.way > 0 ? length - at.offset : at.offset};
		auto const run{std::clamp(Request.reach - walked, 0.0, std::max(room, 0.0))};
		auto const to{at.offset + at.way * run};
		alongTrack(facts, at, to, walked);
		walked += run;
		at.offset = to;
		if (endedBeyondGroup(facts, Request.radio) || walked >= Request.reach - 1e-6 || false == stepOn(at))
			break;
	}
	facts.length = walked;
	return facts;
}

// a stretch [from, from + length] of the balise group made one from the head of the train, which is Ahead of the group: false
// for one already behind the head
bool fromHead(double &Start, double &Length, double const Ahead)
{
	auto const end{Start + Length};
	Start = std::max(Start - Ahead, 0.0);
	Length = std::max(end - Ahead - Start, 0.0);
	return end - Ahead >= 0.0;
}

// what the group announces over the track ahead: the track conditions, the temporary restrictions and those revoked, the mode
// areas, a text
void addAnnouncements(EtcsBaliseContent const &Content, double const Ahead, physics::EtcsMessage &Message)
{
	for (auto condition : Content.conditions)
		if (fromHead(condition.start, condition.length, Ahead))
			Message.conditions.push_back(condition);
	for (auto restriction : Content.restrictions)
		if (fromHead(restriction.start, restriction.length, Ahead))
			Message.restrictions.push_back(restriction);
	for (auto area : Content.modeAreas)
		if (fromHead(area.start, area.length, Ahead))
			Message.modeAreas.push_back(area);
	Message.revokedRestrictions = Content.revokedRestrictions;
	for (auto crossing : Content.levelCrossings)
		if (crossing.isProtected || fromHead(crossing.start, crossing.length, Ahead))
			Message.levelCrossings.push_back(crossing);
	Message.text = Content.text;
}

} // namespace

namespace
{

// a search for a route over a track, with the stretches of the route tried so far
struct ViaSearch
{
	std::string via; // the name of the track, in lower case
	double reach{0.0};
	std::size_t budget{4096}; // of the stretches looked at, so a web of switches doesn't hold the editor up
	std::vector<RouteStretch> stretches;

	bool over(TTrack const &Track) const { return ToLower(Track.name()) == via; }

	// the walk on from the place, Walked [m] from its start; Passed: the track was run over already. returns: true once the route
	// found runs over the track
	bool walk(RoutePlace At, double Walked, bool Passed)
	{
		while (At.track != nullptr && budget > 0)
		{
			--budget;
			auto const length{segmentOf(*At.track, At.path).GetLength()};
			auto const room{At.way > 0 ? length - At.offset : At.offset};
			auto const run{std::clamp(reach - Walked, 0.0, std::max(room, 0.0))};
			auto const to{At.offset + At.way * run};
			stretches.emplace_back(At.track, At.path, At.offset, to, Walked);
			Passed = Passed || over(*At.track);
			Walked += run;
			At.offset = to;
			if (Walked >= reach - 1e-6)
				return Passed;
			if (false == Passed && branches(At))
				return branch(At, Walked);
			if (false == stepOn(At))
				return Passed;
		}
		return Passed;
	}

	// the track joined ahead is a switch run onto from its blades
	static bool branches(RoutePlace const &At)
	{
		auto direction{static_cast<double>(At.way)};
		auto const *next{At.track->Connected(At.way, direction, At.track->eType == tt_Switch ? At.path : -1)};
		return next != nullptr && next->eType == tt_Switch && direction > 0.0 && next->SwitchExtension != nullptr;
	}

	// each path of the switch ahead tried. returns: true once one of them leads over the track
	bool branch(RoutePlace const &At, double const Walked)
	{
		auto direction{static_cast<double>(At.way)};
		auto *next{At.track->Connected(At.way, direction, At.track->eType == tt_Switch ? At.path : -1)};
		auto const kept{stretches.size()};
		for (auto const path : {0, 1})
		{
			if (next->SwitchExtension->Segments[path] == nullptr)
				continue;
			if (walk({next, path, 0.0, 1}, Walked, false))
				return true;
			stretches.resize(kept);
		}
		return false;
	}
};

// the variants of the route of a balise group in force: those of the tracks the route set ahead runs over
std::vector<std::string> routeVariants(TrackPointDefinition const &Balise, RouteRequest const &Request)
{
	std::vector<std::string> variants;
	std::vector<RouteStretch> route;
	for (auto const &variant : EtcsBaliseVariants(Balise))
	{
		auto const track{EtcsRouteVariantTrack(variant)};
		if (track.empty())
			continue;
		if (route.empty())
			route = RouteStretches(Request.place, Request.reach);
		if (RouteRunsOver(route, track))
			variants.push_back(variant);
	}
	return variants;
}

} // namespace

std::optional<std::vector<RouteStretch>> RouteVia(RoutePlace const &Place, std::string_view const Via, double const Reach)
{
	if (false == walkable(Place) || Via.empty())
		return std::nullopt;
	ViaSearch search;
	search.via = ToLower(std::string{Via});
	search.reach = Reach;
	if (false == search.walk(Place, 0.0, false))
		return std::nullopt;
	return std::move(search.stretches);
}

bool RouteRunsOver(std::vector<RouteStretch> const &Stretches, std::string_view const Track)
{
	auto const name{ToLower(std::string{Track})};
	return std::ranges::any_of(Stretches, [&name](RouteStretch const &Stretch) { return Stretch.track != nullptr && ToLower(Stretch.track->name()) == name; });
}

std::vector<RouteStretch> RouteStretches(RoutePlace const &Place, double const Reach)
{
	std::vector<RouteStretch> stretches;
	if (false == walkable(Place))
		return stretches;
	auto at{Place};
	auto walked{0.0};
	// a ring of tracks runs on only as far as the reach, a track of no length can't hold it up for long
	std::size_t constexpr mostStretches{10000};
	while (at.track != nullptr && stretches.size() < mostStretches)
	{
		auto const length{segmentOf(*at.track, at.path).GetLength()};
		auto const room{at.way > 0 ? length - at.offset : at.offset};
		auto const run{std::clamp(Reach - walked, 0.0, std::max(room, 0.0))};
		auto const to{at.offset + at.way * run};
		stretches.emplace_back(at.track, at.path, at.offset, to, walked);
		walked += run;
		at.offset = to;
		if (walked >= Reach - 1e-6 || false == stepOn(at))
			break;
	}
	return stretches;
}

double RouteLength(std::vector<RouteStretch> const &Stretches)
{
	if (Stretches.empty())
		return 0.0;
	auto const &last{Stretches.back()};
	return last.start + std::abs(last.to - last.from);
}

std::optional<glm::dvec3> RoutePoint(std::vector<RouteStretch> const &Stretches, double const Distance)
{
	for (auto const &stretch : Stretches)
	{
		auto const run{std::abs(stretch.to - stretch.from)};
		if (Distance < stretch.start - 1e-6 || Distance > stretch.start + run + 1e-6)
			continue;
		auto const way{stretch.to >= stretch.from ? 1.0 : -1.0};
		return pointOn(segmentOf(*stretch.track, stretch.path), stretch.from + way * std::clamp(Distance - stretch.start, 0.0, run));
	}
	return std::nullopt;
}

std::optional<double> RouteDistance(std::vector<RouteStretch> const &Stretches, TTrack const *Track, glm::dvec3 const &Point)
{
	for (auto const &stretch : Stretches)
	{
		if (stretch.track != Track)
			continue;
		auto const offset{offsetOn(segmentOf(*stretch.track, stretch.path), Point)};
		if (offset < std::min(stretch.from, stretch.to) - 0.5 || offset > std::max(stretch.from, stretch.to) + 0.5)
			continue;
		return stretch.start + std::abs(offset - stretch.from);
	}
	return std::nullopt;
}

std::optional<double> GroupSignalAtStop(RoutePlace const &Place)
{
	if (Place.track == nullptr)
		return std::nullopt;
	RouteRequest request;
	request.place = Place;
	request.reach = kSignalNear;
	request.group = true;
	return OwnSignalAtStop(walkRoute(request));
}

RouteNearest NearestOnRoute(RoutePlace const &At, glm::dvec3 const &Point, double const Reach)
{
	if (false == walkable(At))
		return {At, 0.0};
	auto const length{segmentOf(*At.track, At.path).GetLength()};
	auto const atStart{At.offset < kEndTolerance};
	auto const atEnd{At.offset > length - kEndTolerance};
	auto const endAhead{At.way > 0 ? atEnd : atStart};
	auto const endBehind{At.way > 0 ? atStart : atEnd};
	if (false == endAhead && false == endBehind)
		return {At, 0.0};
	std::vector<RouteSample> samples;
	std::vector<RoutePlace> places;
	if (endBehind)
	{
		sampleRoute(At, false, Reach, samples, places);
		std::ranges::reverse(samples);
		std::ranges::reverse(places);
	}
	auto const origin{samples.size()};
	samples.emplace_back(0.0, pointOn(segmentOf(*At.track, At.path), At.offset));
	places.push_back(At);
	if (endAhead)
		sampleRoute(At, true, Reach, samples, places);
	auto const nearest{NearestSample(samples, origin, Point)};
	if (nearest >= samples.size())
		return {At, 0.0};
	return {places[nearest], samples[nearest].along};
}

physics::EtcsMessage RouteAhead(RouteRequest const &Request)
{
	if (Request.place.track == nullptr)
		return {};
	return RouteMessage(walkRoute(Request), Request);
}

physics::EtcsMessage BaliseMessage(TrackPointDefinition const &Balise, RouteRequest const &Request, std::string_view const Variant)
{
	// the variant of the cell, then those of the tracks the route set runs over
	std::vector<std::string> variants;
	if (false == Variant.empty())
		variants.emplace_back(Variant);
	for (auto &variant : routeVariants(Balise, Request))
		variants.push_back(std::move(variant));
	auto content{ReadEtcsBalise(Balise, variants)};
	physics::EtcsMessage message;
	// at a signal: the authority of the route ahead; a train in the national system takes it before the border of level 1
	if (content.authority)
	{
		auto request{Request};
		request.releaseSpeed = content.releaseSpeed;
		request.overlap = content.overlap;
		request.group = true;
		message = RouteAhead(request);
	}
	// the crossing of the crossing warning disc, as the encoder reads the disc: numbered by the place of the group
	if (content.crossingDisc)
	{
		// the disc the group belongs to, else the first one along the route ahead of it
		RouteFacts facts;
		if (auto const disc{Balise.signal.empty() ? std::nullopt : boundDisc(Balise.signal, Request.place)}; disc.has_value())
			facts.events.push_back(*disc);
		else
		{
			auto request{Request};
			request.reach = kSignalNear;
			facts = walkRoute(request);
		}
		auto const id{static_cast<int>(std::hash<long long>{}(std::llround(Balise.position.x * 10.0) * 1000003LL + std::llround(Balise.position.z * 10.0)) & 0x3fffffff) + 1};
		if (auto crossing{OwnCrossingDisc(facts, id)}; crossing.has_value())
		{
			// the place given for the crossing, where the cell of the disc doesn't tell it
			if (content.crossingStart >= 0.0)
			{
				crossing->start = content.crossingStart;
				crossing->length = content.crossingLength;
			}
			content.levelCrossings.push_back(*crossing);
		}
	}
	addAnnouncements(content, Request.ahead, message);
	// danger for shunting: the aspect of the signal of the group, or stop at the border of a shunting area
	if (content.shunting == EtcsBaliseShunting::stop)
		message.stopIfInShunting = true;
	else if (content.shunting == EtcsBaliseShunting::signal)
	{
		auto request{Request};
		request.reach = kSignalNear;
		message.stopIfInShunting = OwnShuntingStop(walkRoute(request)).value_or(false);
	}
	auto const &order{content.levelOrder};
	if (false == order.has_value())
		return message;
	physics::EtcsLevelTransition transition;
	transition.level = order->level;
	transition.alternatives = order->alternatives;
	transition.at = std::max(order->distance - Request.ahead, 0.0);
	if (order->Orders(physics::EtcsLevel::level2))
		transition.rbc = std::to_string(order->rbc);
	transition.acknowledgeWindow = order->acknowledge;
	message.levelTransition = transition;
	return message;
}

} // namespace etcstrackside
