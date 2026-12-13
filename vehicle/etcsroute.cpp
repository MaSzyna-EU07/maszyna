/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the movement authority the track side makes of the route ahead

#include "stdafx.h"
#include "vehicle/etcsroute.h"

#include "physics/etcs/etcscurves.h"

#include <algorithm>
#include <array>

#include <glm/geometric.hpp>

namespace etcstrackside
{

namespace
{

// the sample of the route the distance to the point shrinks to from Origin on, one way: Up to the samples farther along
std::size_t descend(std::vector<RouteSample> const &Samples, std::size_t const Origin, glm::dvec3 const &Point, bool const Up)
{
	auto at{Origin};
	auto nearest{glm::distance(Samples[at].point, Point)};
	while (Up ? at + 1 < Samples.size() : at > 0)
	{
		auto const next{Up ? at + 1 : at - 1};
		auto const distance{glm::distance(Samples[next].point, Point)};
		if (distance >= nearest)
			break;
		nearest = distance;
		at = next;
	}
	return at;
}

double constexpr kUnlimited{500.0}; // [km/h] a speed no train reaches: no limit

// [km/h] the speed of a layer of the route in force at the place, kUnlimited for none
double speedAt(std::vector<RouteSpeed> const &Layer, double const At)
{
	auto speed{kUnlimited};
	for (auto const &step : Layer)
	{
		if (step.at > At)
			break;
		speed = step.speed > 0.0 ? step.speed : kUnlimited;
	}
	return speed;
}

// the route From - To takes a switch on its diverging path, and every one it takes so gives the tracks Speed or less from it on.
// one which leaves the speed of its path open has the signal limit it, as the tracks before it and past it may be faster; the
// switches taken along the main path aren't what the signal shows a speed for
bool switchesGive(RouteFacts const &Facts, double const From, double const To, double const Speed)
{
	auto const within = [From, To](double const At) { return At >= From && At < To; };
	return std::ranges::any_of(Facts.divergingSwitches, within)
	    && std::ranges::all_of(Facts.divergingSwitches, [&Facts, &within, Speed](double const At) { return false == within(At) || speedAt(Facts.trackSpeeds, At) <= Speed; });
}

// the speeds of the signals the tracks of the route have themselves: a signal shows a speed for the switches set behind it, which
// the tracks give where they are, the speed limit of the path of a switch from the switch on, as the static speed profile of the
// ETCS has it. a signal whose speed every switch taken on its diverging path past it, before the next signal, gives itself limits
// nothing; the speed of the others holds from the signal on, where the tracks don't tell it
void yieldToTracks(std::vector<RouteSpeed> &Signals, RouteFacts const &Facts, double const End)
{
	for (std::size_t i = 0; i < Signals.size(); ++i)
	{
		auto &signal{Signals[i]};
		auto const to{i + 1 < Signals.size() ? Signals[i + 1].at : End};
		if (signal.speed > 0.0 && switchesGive(Facts, signal.at, to, signal.speed))
			signal.speed = 0.0;
	}
}

// the authority along the events of the route: where it ends, the speeds of the signals and of the speed events, the areas of on
// sight past the signals at stop which let the train on
struct AuthorityWalk
{
	double end{0.0};
	bool stopsAtDanger{false}; // at a signal at stop or a marker before an occupied block: the danger point beyond it
	std::vector<RouteSpeed> signalSpeeds;
	std::vector<RouteSpeed> eventSpeeds;
	std::vector<physics::EtcsModeArea> onSight; // [m] from the place
	RouteRequest const *request{nullptr};
	RouteEvent const *own{nullptr}; // the signal of the group, the first one near it
	bool marked{false}; // the line has the stop markers of level 2: the blocks end at them
	double lastMarker{-1.0};
	int signals{0};

	// the event taken. returns: false once the authority ends at it
	bool take(RouteEvent const &Event)
	{
		switch (Event.kind)
		{
		case RouteEvent::Kind::speed:
			eventSpeeds.emplace_back(Event.at, Event.value1);
			return true;
		case RouteEvent::Kind::marker:
			lastMarker = Event.at;
			return true;
		case RouteEvent::Kind::occupied: return occupied(Event);
		case RouteEvent::Kind::shuntingStop:
		case RouteEvent::Kind::crossingDisc: return true;
		default:
		{
			auto const isOwn{&Event == own};
			auto const passable{Event.LetsOn() && (request->radio || isOwn)};
			return signal(Event, passable, isOwn, ++signals, request->signals);
		}
		}
	}

	// a track with a vehicle on it: the authority of the radio block centre ends at the last marker before it
	bool occupied(RouteEvent const &Event)
	{
		if (false == marked)
			return true;
		end = lastMarker >= 0.0 ? lastMarker : Event.at;
		stopsAtDanger = true;
		return false;
	}

	// the signal taken. returns: false once the authority ends at it
	bool signal(RouteEvent const &Event, bool const Passable, bool const Own, int const Count, int const Most)
	{
		// an area of on sight runs to the next signal
		if (false == onSight.empty() && onSight.back().length < 0.0)
			onSight.back().length = Event.at - onSight.back().start;
		if ((Event.AtStop() && false == Passable) || Count > Most)
		{
			end = Event.at;
			stopsAtDanger = Event.AtStop();
			return false;
		}
		if (Passable)
		{
			physics::EtcsModeArea area;
			area.mode = physics::EtcsMode::onSight;
			area.start = Own ? 0.0 : Event.at;
			area.length = -1.0;
			area.speed = Event.value2 > 0.0 ? std::min(Event.value2, physics::etcsvalues::onSightSpeed) : physics::etcsvalues::onSightSpeed;
			onSight.push_back(area);
			return true;
		}
		signalSpeeds.emplace_back(Event.at, Event.value1 > 0.0 ? Event.value1 : 0.0);
		return true;
	}
};

} // namespace

physics::EtcsMessage RouteMessage(RouteFacts const &Facts, RouteRequest const &Request)
{
	physics::EtcsMessage message;
	auto const fromHead = [&Request](double const At) { return std::max(At - Request.ahead, 0.0); };
	// the signal of the group, the first one so near
	auto const own{std::ranges::find(Facts.events, RouteEvent::Kind::signal, &RouteEvent::kind)};
	auto const ownNear{Request.group && own != Facts.events.end() && own->at < kSignalNear};
	// at stop: a train in the staff responsible mode trips (packet 137)
	auto const ownAtStop{Request.group && OwnSignalAtStop(Facts).has_value()};
	message.stopIfInStaffResponsible = ownAtStop;
	AuthorityWalk walk;
	walk.end = Facts.length;
	walk.request = &Request;
	walk.own = ownNear ? &*own : nullptr;
	walk.marked = Request.radio && std::ranges::any_of(Facts.events, [](RouteEvent const &Event) { return Event.kind == RouteEvent::Kind::marker; });
	for (auto const &event : Facts.events)
		if (false == walk.take(event))
			break;
	physics::EtcsMovementAuthority authority;
	// the authority up to its own signal at stop ends there, behind the head too: it takes back one an infill group gave past the
	// signal before it went back to stop, and the train trips once its antenna is past the signal (3.13.10.2.7)
	authority.endOfAuthority = ownAtStop ? walk.end - Request.ahead : fromHead(walk.end);
	authority.releaseSpeed = Request.releaseSpeed;
	authority.dangerPoint = walk.stopsAtDanger ? Request.overlap : 0.0;
	message.authority = authority;
	yieldToTracks(walk.signalSpeeds, Facts, walk.end);
	// the speed in force: the least of the track, the speed events and the signals passed
	std::vector<double> places{0.0};
	std::array<std::vector<RouteSpeed> const *, 3> const layers{&Facts.trackSpeeds, &walk.eventSpeeds, &walk.signalSpeeds};
	for (auto const *layer : layers)
		for (auto const &step : *layer)
			if (step.at < walk.end)
				places.push_back(step.at);
	std::ranges::sort(places);
	auto last{-1.0};
	for (auto const place : places)
	{
		auto const speed{std::min({speedAt(Facts.trackSpeeds, place), speedAt(walk.eventSpeeds, place), speedAt(walk.signalSpeeds, place)})};
		if (speed == last)
			continue;
		message.speedProfile.push_back({fromHead(place), speed});
		last = speed;
	}
	for (auto const &step : Facts.gradients)
		message.gradients.push_back({fromHead(step.start), step.gradient});
	for (auto area : walk.onSight)
	{
		auto const to{area.length < 0.0 ? walk.end : area.start + area.length};
		area.start = fromHead(area.start);
		area.length = std::max(fromHead(to) - area.start, 0.0);
		message.modeAreas.push_back(area);
	}
	return message;
}

std::optional<RouteEvent> RouteEventOf(TCommandType const Command, double const Value1, double const Value2, double const At)
{
	switch (Command)
	{
	case TCommandType::cm_SetVelocity: return RouteEvent{At, RouteEvent::Kind::signal, Value1, Value2};
	case TCommandType::cm_SectionVelocity:
	case TCommandType::cm_RoadVelocity: return RouteEvent{At, RouteEvent::Kind::speed, Value1, Value2};
	case TCommandType::cm_ShuntVelocity:
		if (Value1 == 0.0)
			return RouteEvent{At, RouteEvent::Kind::shuntingStop, 0.0, 0.0};
		return RouteEvent{At, RouteEvent::Kind::signal, 0.0, 0.0, true};
	case TCommandType::cm_PointVelocity: return RouteEvent{At, RouteEvent::Kind::crossingDisc, Value1, Value2};
	case TCommandType::cm_SetProximityVelocity: return RouteEvent{At, RouteEvent::Kind::crossingDisc, Value2, Value1};
	default: return std::nullopt;
	}
}

std::optional<bool> OwnShuntingStop(RouteFacts const &Facts)
{
	auto const own{std::ranges::find_if(Facts.events, [](RouteEvent const &Event) { return Event.kind == RouteEvent::Kind::signal || Event.kind == RouteEvent::Kind::shuntingStop; })};
	if (own == Facts.events.end() || own->at >= kSignalNear)
		return std::nullopt;
	return own->kind == RouteEvent::Kind::shuntingStop || (own->AtStop() && false == own->shunting);
}

std::optional<physics::EtcsLevelCrossing> OwnCrossingDisc(RouteFacts const &Facts, int const Id)
{
	double constexpr crossingLength{10.0}; // [m] the road over the track, the cell doesn't tell it
	auto const disc{std::ranges::find(Facts.events, RouteEvent::Kind::crossingDisc, &RouteEvent::kind)};
	if (disc == Facts.events.end() || disc->at >= kSignalNear)
		return std::nullopt;
	physics::EtcsLevelCrossing crossing;
	crossing.id = Id;
	crossing.start = disc->at + std::max(disc->value2, 0.0);
	crossing.length = crossingLength;
	crossing.isProtected = disc->value1 < 0.0;
	crossing.speed = crossing.isProtected ? 0.0 : disc->value1;
	if (disc->value1 == 0.0)
	{
		// stop before it, then over it at the release speed (Q_STOPLX)
		crossing.stopArea = 50.0;
		crossing.speed = physics::etcsvalues::releaseSpeed;
	}
	return crossing;
}

std::optional<double> OwnSignalAtStop(RouteFacts const &Facts)
{
	auto const own{std::ranges::find(Facts.events, RouteEvent::Kind::signal, &RouteEvent::kind)};
	if (own == Facts.events.end() || own->at >= kSignalNear || false == own->AtStop() || own->LetsOn())
		return std::nullopt;
	return own->at;
}

std::size_t NearestSample(std::vector<RouteSample> const &Samples, std::size_t const Origin, glm::dvec3 const &Point)
{
	if (Origin >= Samples.size())
		return Origin;
	auto const ahead{descend(Samples, Origin, Point, true)};
	auto const behind{descend(Samples, Origin, Point, false)};
	return glm::distance(Samples[ahead].point, Point) <= glm::distance(Samples[behind].point, Point) ? ahead : behind;
}

} // namespace etcstrackside
