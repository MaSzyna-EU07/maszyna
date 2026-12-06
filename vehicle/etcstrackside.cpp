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
#include "world/EtcsBalise.h"

#include "world/Event.h"
#include "world/Segment.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

namespace etcstrackside
{

namespace
{

double constexpr kUnlimited{500.0}; // [km/h] a speed no train reaches: no limit
double constexpr kSignalNear{100.0}; // [m] a signal so near the balise group is the one it belongs to

TSegment const *segmentOf(TTrack const &Track, int const Path)
{
	if (Path >= 0 && Path < 2 && Track.eType == tt_Switch && Track.SwitchExtension != nullptr && Track.SwitchExtension->Segments[Path] != nullptr)
		return Track.SwitchExtension->Segments[Path].get();
	return Track.CurrentSegment().get();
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
	if (next->eType == tt_Switch && direction < 0.0 && next->SwitchExtension != nullptr)
	{
		// run onto from the frog: the path it came off
		auto const &nexts{next->SwitchExtension->pNexts};
		if (auto const *found{std::ranges::find(nexts, At.track)}; found != std::end(nexts))
			path = static_cast<int>(found - std::begin(nexts));
	}
	auto const *previous{At.track};
	At.track = next;
	At.path = path;
	At.way = direction > 0.0 ? 1 : -1;
	At.offset = At.way > 0 ? 0.0 : segmentOf(*next, path)->GetLength();
	static_cast<void>(previous);
	return true;
}

// a speed in force from a place of the route, of one of its layers
struct Step
{
	double at;
	double speed;
};

double speedAt(std::vector<Step> const &Layer, double const At)
{
	auto speed{kUnlimited};
	for (auto const &step : Layer)
	{
		if (step.at > At)
			break;
		speed = step.speed;
	}
	return speed;
}

// an event of the route which tells the speed: a signal or a speed limit
struct RouteEvent
{
	double at;
	TCommandType command;
	double value1;
	double value2;
};

// what is found along the route
struct Route
{
	std::vector<Step> trackSpeeds;
	std::vector<Step> eventSpeeds;
	std::vector<Step> signalSpeeds;
	std::vector<physics::EtcsGradientStep> gradients;
	double end{0.0}; // [m] of the authority
	bool ended{false};
	bool stopsAtSignal{false};
	double firstSignal{-1.0}; // [m] of the first signal ahead
	bool firstSignalStop{false};
	int signals{0};
};

// the events of the track for the way the train runs, ahead of where it is, by their place
std::vector<RouteEvent> eventsOf(RoutePlace const &At, double const To, double const Walked)
{
	std::vector<RouteEvent> events;
	auto const &list{At.way > 0 ? At.track->m_events2 : At.track->m_events1};
	auto const &segment{*segmentOf(*At.track, At.path)};
	auto const low{std::min(At.offset, To)};
	auto const high{std::max(At.offset, To)};
	for (auto const &entry : list)
	{
		auto const *event{entry.second};
		if (event == nullptr)
			continue;
		auto const command{event->input_command()};
		if (command != TCommandType::cm_SetVelocity && command != TCommandType::cm_SectionVelocity && command != TCommandType::cm_RoadVelocity)
			continue;
		// a signal is where its memory cell is, by the track
		auto const at{offsetOn(segment, event->input_location())};
		if (at < low - 0.5 || at > high + 0.5)
			continue;
		events.push_back({Walked + std::abs(at - At.offset), command, event->input_value(1), event->input_value(2)});
	}
	std::ranges::sort(events, {}, &RouteEvent::at);
	return events;
}

// an event taken into the route. returns: false once the authority ends at it
bool take(Route &Route, RouteEvent const &Event, int const Signals)
{
	if (Event.command != TCommandType::cm_SetVelocity)
	{
		Route.eventSpeeds.push_back({Event.at, Event.value1 > 0.0 ? Event.value1 : kUnlimited});
		return true;
	}
	++Route.signals;
	// SetVelocity 0 ... is a signal at stop, an automatic block one included
	auto const stop{Event.value1 == 0.0};
	if (Route.firstSignal < 0.0)
	{
		Route.firstSignal = Event.at;
		Route.firstSignalStop = stop;
	}
	if (stop || Route.signals > Signals)
	{
		Route.end = Event.at;
		Route.ended = true;
		Route.stopsAtSignal = stop;
		return false;
	}
	Route.signalSpeeds.push_back({Event.at, Event.value1 > 0.0 ? Event.value1 : kUnlimited});
	return true;
}

// the stretch of a track the route runs along taken into it. returns: false once the authority ends on it
bool alongTrack(Route &Route, RoutePlace const &At, double const To, double const Walked, int const Signals)
{
	auto *track{At.track};
	auto const velocity{track->VelocityGet()};
	Route.trackSpeeds.push_back({Walked, velocity > 0.0 ? velocity : kUnlimited});
	auto const &segment{*segmentOf(*track, At.path)};
	if (auto const run{std::abs(To - At.offset)}; run > 1.0)
	{
		// in whole per mille, as the track tells it: a new gradient only where it changes
		auto const rise{pointOn(segment, To).y - pointOn(segment, At.offset).y};
		auto const gradient{std::round(rise / run * 1000.0)};
		if (Route.gradients.empty() || Route.gradients.back().gradient != gradient)
			Route.gradients.push_back({Walked, gradient});
	}
	return std::ranges::all_of(eventsOf(At, To, Walked), [&Route, Signals](RouteEvent const &Event) { return take(Route, Event, Signals); });
}

Route walkRoute(RouteRequest const &Request)
{
	Route route;
	auto at{Request.place};
	auto walked{0.0};
	while (at.track != nullptr)
	{
		auto const length{segmentOf(*at.track, at.path)->GetLength()};
		auto const room{at.way > 0 ? length - at.offset : at.offset};
		auto const run{std::clamp(Request.reach - walked, 0.0, std::max(room, 0.0))};
		auto const to{at.offset + at.way * run};
		if (false == alongTrack(route, at, to, walked, Request.signals))
			return route;
		walked += run;
		at.offset = to;
		if (walked >= Request.reach - 1e-6 || false == stepOn(at))
			break;
	}
	route.end = walked;
	route.ended = true;
	return route;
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

// what the group announces over the track ahead: the track conditions, the temporary restrictions, the mode areas, a text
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
			auto const length{segmentOf(*At.track, At.path)->GetLength()};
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
	if (Place.track == nullptr || Via.empty())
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
	auto at{Place};
	auto walked{0.0};
	// a ring of tracks runs on only as far as the reach, a track of no length can't hold it up for long
	std::size_t constexpr mostStretches{10000};
	while (at.track != nullptr && stretches.size() < mostStretches)
	{
		auto const length{segmentOf(*at.track, at.path)->GetLength()};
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
		return pointOn(*segmentOf(*stretch.track, stretch.path), stretch.from + way * std::clamp(Distance - stretch.start, 0.0, run));
	}
	return std::nullopt;
}

std::optional<double> RouteDistance(std::vector<RouteStretch> const &Stretches, TTrack const *Track, glm::dvec3 const &Point)
{
	for (auto const &stretch : Stretches)
	{
		if (stretch.track != Track)
			continue;
		auto const offset{offsetOn(*segmentOf(*stretch.track, stretch.path), Point)};
		if (offset < std::min(stretch.from, stretch.to) - 0.5 || offset > std::max(stretch.from, stretch.to) + 0.5)
			continue;
		return stretch.start + std::abs(offset - stretch.from);
	}
	return std::nullopt;
}

physics::EtcsMessage RouteAhead(RouteRequest const &Request)
{
	physics::EtcsMessage message;
	if (Request.place.track == nullptr)
		return message;
	auto const route{walkRoute(Request)};
	auto const fromHead = [&Request](double const At) { return std::max(At - Request.ahead, 0.0); };
	physics::EtcsMovementAuthority authority;
	authority.endOfAuthority = fromHead(route.end);
	authority.releaseSpeed = Request.releaseSpeed;
	authority.dangerPoint = route.stopsAtSignal ? Request.overlap : 0.0;
	message.authority = authority;
	// the speed in force: the least of the track, the speed events and the signals passed
	std::vector<double> places{0.0};
	for (auto const *layer : {&route.trackSpeeds, &route.eventSpeeds, &route.signalSpeeds})
		for (auto const &step : *layer)
			if (step.at < route.end)
				places.push_back(step.at);
	std::ranges::sort(places);
	auto last{-1.0};
	for (auto const place : places)
	{
		auto const speed{std::min({speedAt(route.trackSpeeds, place), speedAt(route.eventSpeeds, place), speedAt(route.signalSpeeds, place)})};
		if (speed == last)
			continue;
		message.speedProfile.push_back({fromHead(place), speed});
		last = speed;
	}
	for (auto const &step : route.gradients)
		message.gradients.push_back({fromHead(step.start), step.gradient});
	message.signalAtStop = route.firstSignalStop && route.firstSignal >= 0.0 && route.firstSignal < kSignalNear;
	message.stopIfInStaffResponsible = message.signalAtStop;
	return message;
}

physics::EtcsMessage BaliseMessage(TrackPointDefinition const &Balise, RouteRequest const &Request, std::string_view const Variant)
{
	// the variant of the cell, then those of the tracks the route set runs over
	std::vector<std::string> variants;
	if (false == Variant.empty())
		variants.emplace_back(Variant);
	for (auto &variant : routeVariants(Balise, Request))
		variants.push_back(std::move(variant));
	auto const content{ReadEtcsBalise(Balise, variants)};
	auto const ordered{content.levelOrder.has_value() ? std::optional<physics::EtcsLevel>{content.levelOrder->level} : std::nullopt};
	physics::EtcsMessage message;
	// at a signal, and where level 1 begins, the authority of the route ahead: the train takes it before the border
	if (content.authority || ordered == physics::EtcsLevel::level1)
	{
		auto request{Request};
		if (content.authority)
		{
			request.releaseSpeed = content.releaseSpeed;
			request.overlap = content.overlap;
		}
		message = RouteAhead(request);
	}
	addAnnouncements(content, Request.ahead, message);
	if (false == ordered.has_value())
		return message;
	physics::EtcsLevelTransition transition;
	transition.level = *ordered;
	transition.at = std::max(content.levelOrder->distance - Request.ahead, 0.0);
	if (*ordered == physics::EtcsLevel::level2)
		transition.rbc = std::to_string(content.levelOrder->rbc);
	message.levelTransition = transition;
	return message;
}

} // namespace etcstrackside
