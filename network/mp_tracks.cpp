/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_tracks.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"

namespace network
{

namespace
{

constexpr double nearestReach{25.0}; // [m] farther, the vehicle would occupy a section it isn't drawn at
constexpr double axleReach{25.0}; // [m] of an axle from the middle of its vehicle
constexpr double goodMisfit{1.0}; // [m] what a track found may be off by without looking for a better one
// [m] the vehicle goes before all the tracks near are looked through again, for a better one than was found or for any
constexpr double betterDistance{25.0};
constexpr double anyDistance{5.0};
constexpr double noMisfit{std::numeric_limits<double>::infinity()};
constexpr std::size_t candidatesPerAxle{64};
constexpr std::size_t nameBytes{256};

// vehicles are taken off the scenery there
bool removes_vehicles(TTrack const &track)
{
	return (track.iCategoryFlag & 0x100) != 0;
}

// a track the axles on are sent without its name: it has none, or one whose letters another machine may write otherwise
bool is_nameless(TTrack const &track)
{
	std::string_view const name{track.name()};
	return name.empty() || name == "none" || name.size() > nameBytes || std::ranges::any_of(name, [](unsigned char const c) { return c < 0x20 || c > 0x7E; });
}

TTrack *named_track(std::string const &name)
{
	TTrack *track = simulation::Paths.find(name);
	return track != nullptr && !removes_vehicles(*track) ? track : nullptr;
}

AxlePlace place_on(TTrack *track, RemoteAxle const &axle)
{
	return {track, axle.path, axle.distance, axle.direction, 0, 0};
}

// whether the track has the way: the track itself, one of the two of a switch, or one of the ways across a crossing
bool has_way(TTrack const &track, int const path)
{
	if (track.SwitchExtension == nullptr || (track.eType != tt_Switch && track.eType != tt_Cross))
	{
		return path == 0;
	}
	int const way = track.eType == tt_Switch ? path : std::abs(path) - 1;
	int const ways = track.eType == tt_Switch ? 2 : 6;
	return way >= 0 && way < ways && track.SwitchExtension->Segments[way] != nullptr;
}

// the body of the vehicle the places are for
struct Body
{
	glm::dvec3 position;
	glm::dvec3 front;
	double spacing; // between its axles [m], 0 if it isn't known
};

struct Candidate
{
	AxlePlace place;
	glm::dvec3 position;
};

struct Pair
{
	AxlePlaces places;
	double misfit{noMisfit};
};

// the axle as it would stand on the track; none if there's no such place, or it isn't near the body or faces the other way
std::optional<Candidate> candidate_on(TTrack *track, RemoteAxle const &axle, Body const &body)
{
	if (!has_way(*track, axle.path))
	{
		return std::nullopt;
	}
	// a probe isn't counted on the tracks it's put on
	TTrackFollower probe;
	probe.MakeProbe(nullptr, nullptr);
	AxlePlace const place = place_on(track, axle);
	// past the end of the track it stays at the end
	if (!probe.Place(place) || axle.distance - probe.GetTranslation() > 0.5)
	{
		return std::nullopt;
	}
	if (!(glm::distance(probe.pPosition, body.position) <= axleReach) || !(glm::dot(probe.PathDirection(), body.front) > 0.0))
	{
		return std::nullopt;
	}
	return Candidate{place, probe.pPosition};
}

std::vector<Candidate> candidates_of(RemoteAxle const &axle, std::vector<TTrack *> const &tracks, Body const &body)
{
	std::vector<Candidate> candidates;
	if (!axle.track.empty())
	{
		if (TTrack *track = named_track(axle.track); track != nullptr)
		{
			if (auto const candidate = candidate_on(track, axle, body); candidate)
			{
				candidates.push_back(*candidate);
			}
		}
		return candidates;
	}
	for (TTrack *track : tracks)
	{
		if (candidates.size() >= candidatesPerAxle)
		{
			break;
		}
		if (track == nullptr || removes_vehicles(*track) || !is_nameless(*track))
		{
			continue;
		}
		if (auto const candidate = candidate_on(track, axle, body); candidate)
		{
			candidates.push_back(*candidate);
		}
	}
	return candidates;
}

// how far the two axles are from those of the body [m], infinity when they can't be of it
double misfit_of(glm::dvec3 const &frontAxle, glm::dvec3 const &rearAxle, Body const &body)
{
	glm::dvec3 const between = frontAxle - rearAxle;
	double const spacing = glm::length(between);
	double const apart = glm::distance(body.position, 0.5 * (frontAxle + rearAxle));
	double const stretched = body.spacing > 0.0 ? std::abs(spacing - body.spacing) : 0.0;
	if (!(spacing >= 0.1 && spacing <= 40.0) || !(apart <= TDynamicObject::placesReach) || stretched > TDynamicObject::placesReach)
	{
		return noMisfit;
	}
	// as much as the end of a vehicle of 20 m is off by
	double const along = glm::dot(body.front, between) / spacing;
	return along >= 0.9 ? apart + stretched + 10.0 * (1.0 - along) : noMisfit;
}

// the best of the places on the tracks given; a track sent with its name is that one only
Pair best_pair(std::vector<RemoteAxle> const &axles, std::vector<TTrack *> const &tracks, Body const &body)
{
	auto const fronts = candidates_of(axles[0], tracks, body);
	auto const rears = candidates_of(axles[1], tracks, body);
	Pair best;
	for (Candidate const &front : fronts)
	{
		for (Candidate const &rear : rears)
		{
			if (double const misfit = misfit_of(front.position, rear.position, body); misfit < best.misfit)
			{
				best = Pair{AxlePlaces{front.place, rear.place}, misfit};
			}
		}
	}
	return best;
}

void add_track(std::vector<TTrack *> &tracks, TTrack *track)
{
	if (track != nullptr && std::ranges::find(tracks, track) == tracks.end())
	{
		tracks.push_back(track);
	}
}

// the tracks of the places and those joined to them
std::vector<TTrack *> tracks_around(AxlePlaces const &places)
{
	std::vector<TTrack *> tracks;
	for (AxlePlace const &place : places)
	{
		add_track(tracks, place.track);
		add_track(tracks, place.track->trNext);
		add_track(tracks, place.track->trPrev);
		if (auto const &extension = place.track->SwitchExtension; extension != nullptr)
		{
			for (std::size_t end = 0; end < extension->pNexts.size(); ++end)
			{
				add_track(tracks, extension->pNexts[end]);
				add_track(tracks, extension->pPrevs[end]);
			}
		}
	}
	return tracks;
}

std::vector<TTrack *> tracks_near(glm::dvec3 const &position, double const reach)
{
	if (simulation::Region == nullptr || !is_finite_vec3(position) || !simulation::Region->point_inside(position))
	{
		return {};
	}
	return simulation::Region->paths_near(position, reach);
}

} // namespace

std::vector<RemoteAxle> AxlesToSend(AxlePlaces const &places)
{
	std::vector<RemoteAxle> axles;
	for (AxlePlace const &place : places)
	{
		if (place.track == nullptr || std::abs(place.path) > 7 || !(place.distance >= 0.0 && place.distance <= 100000.0))
		{
			return {};
		}
		std::string const name = is_nameless(*place.track) ? std::string{} : place.track->name();
		axles.push_back(RemoteAxle{name, place.path, place.distance, place.direction < 0.0 ? -1.0 : 1.0});
	}
	return axles;
}

std::optional<AxlePlaces> NearestPlaces(glm::dvec3 const &position, glm::dvec3 const &front, double const halfSpacing)
{
	TTrack *nearest{nullptr};
	double along{0.0}; // the place on its path, 0..1
	double distance2{nearestReach * nearestReach};
	for (TTrack *track : tracks_near(position, nearestReach))
	{
		auto const segment = track != nullptr && !removes_vehicles(*track) && track->eType != tt_Cross ? track->CurrentSegment() : nullptr;
		if (!segment)
		{
			continue;
		}
		double const at = segment->find_nearest_point(position);
		glm::dvec3 const apart = glm::dvec3(segment->FastGetPoint(at)) - position;
		if (double const apart2 = glm::dot(apart, apart); apart2 <= distance2)
		{
			nearest = track;
			along = at;
			distance2 = apart2;
		}
	}
	if (nearest == nullptr)
	{
		return std::nullopt;
	}
	auto const segment = nearest->CurrentSegment();
	glm::dvec3 const ahead = glm::dvec3(segment->FastGetPoint(std::min(1.0, along + 0.01))) - glm::dvec3(segment->FastGetPoint(std::max(0.0, along - 0.01)));
	double const direction = glm::dot(ahead, front) < 0.0 ? -1.0 : 1.0;
	int path = 0;
	if (nearest->eType == tt_Switch && nearest->SwitchExtension != nullptr && segment == nearest->SwitchExtension->Segments[1])
	{
		path = 1;
	}
	double const distance = along * segment->GetLength();
	return AxlePlaces{
	    AxlePlace{nearest, path, distance + direction * halfSpacing, direction, 0, 0},
	    AxlePlace{nearest, path, distance - direction * halfSpacing, direction, 0, 0}};
}

std::optional<AxlePlaces> AxleTracks::Find(remote_vehicle_state const &state, double const spacing, RateLimit &searches)
{
	if (settled && axles == state.axles && position == state.pos && front == state.front)
	{
		return places;
	}
	settled = true;
	places = state.axles.size() == 2 ? look(state, spacing, searches) : std::nullopt;
	axles = state.axles;
	position = state.pos;
	front = state.front;
	return places;
}

std::optional<AxlePlaces> AxleTracks::look(remote_vehicle_state const &state, double const spacing, RateLimit &searches)
{
	if (!state.axles[0].track.empty() && !state.axles[1].track.empty())
	{
		AxlePlaces const sent{place_on(named_track(state.axles[0].track), state.axles[0]), place_on(named_track(state.axles[1].track), state.axles[1])};
		bool const fit = TDynamicObject::FitOf(sent, state.pos, state.front) != TDynamicObject::PlacesFit::elsewhere;
		return fit ? std::optional{sent} : std::nullopt;
	}
	Body const body{state.pos, state.front, spacing};
	Pair best = places ? best_pair(state.axles, tracks_around(*places), body) : Pair{};
	double const wait = best.misfit < noMisfit ? betterDistance : anyDistance;
	bool const looked = searchedAt && glm::distance(state.pos, *searchedAt) < wait;
	if (best.misfit > goodMisfit && !looked)
	{
		if (searches.Take())
		{
			searchedAt = state.pos;
			best = best_pair(state.axles, tracks_near(state.pos, axleReach), body);
		}
		else
		{
			settled = false;
		}
	}
	return best.misfit < noMisfit ? std::optional{best.places} : std::nullopt;
}

namespace
{

constexpr double longestGap{100.0}; // [m] farther, the vehicle was put elsewhere rather than went there
constexpr double shortestStep{0.01}; // [m]
constexpr double wayReserve{1.0}; // [m] the way along the tracks is a little longer than the straight one between its ends

struct Way
{
	TTrack *track;
	bool toEnd;
};

// the tracks an axle went along by the distance (below 0: back), with the first and the last one. where the switches are set another way
// than it went, only the last one is known
std::vector<Way> way_between(TDynamicObject &vehicle, AxlePlace const &from, AxlePlace const &to, double const distance)
{
	std::vector<TTrackFollower::Passage> passages;
	TTrackFollower probe;
	probe.MakeProbe(&vehicle, &passages);
	if (probe.Place(from))
	{
		probe.Move(distance + std::copysign(wayReserve, distance), false);
	}
	std::vector<Way> ways;
	for (auto const &passage : passages)
	{
		if (passage.to != passage.from)
		{
			ways.emplace_back(passage.track, passage.to > passage.from);
		}
		if (passage.track == to.track)
		{
			return ways;
		}
	}
	return {Way{to.track, distance * to.direction > 0.0}};
}

} // namespace

void TrackEvents::Placed(TDynamicObject &vehicle, double const speed, bool const driver)
{
	Stand const now{vehicle.AxlePlaces(), {vehicle.Axle0.pPosition, vehicle.Axle1.pPosition}};
	if (std::abs(speed) <= shortestStep)
	{
		for (auto const &place : now.places)
		{
			if (place.track == nullptr || false == place.track->m_events)
			{
				continue;
			}
			if (driver)
			{
				place.track->QueueEvents(place.track->m_events0, &vehicle);
			}
			place.track->QueueEvents(place.track->m_events0all, &vehicle);
		}
	}
	if (false == last.has_value())
	{
		last = now;
		return;
	}
	glm::dvec3 const moved{now.positions[0] - last->positions[0]};
	double const distance{glm::length(moved)};
	if (distance < shortestStep)
	{
		return;
	}
	bool const forward{glm::dot(moved, vehicle.VectorFront()) > 0.0};
	std::size_t const axle{forward ? 0u : 1u}; // the leading one
	auto const &from{last->places[axle]};
	auto const &to{now.places[axle]};
	if (distance > longestGap || from.track == nullptr || to.track == nullptr)
	{
		track = nullptr;
	}
	else
	{
		for (auto const &[on, toEnd] : way_between(vehicle, from, to, forward ? distance : -distance))
		{
			pass(vehicle, *on, toEnd, driver);
		}
	}
	last = now;
}

void TrackEvents::pass(TDynamicObject const &vehicle, TTrack &on, bool const toEnd, bool const driver)
{
	if (&on != track)
	{
		track = &on;
		startPassed = false;
		endPassed = false;
	}
	if (std::exchange(toEnd ? endPassed : startPassed, true) || false == on.m_events)
	{
		return;
	}
	if (driver)
	{
		on.QueueEvents(toEnd ? on.m_events2 : on.m_events1, &vehicle);
	}
	on.QueueEvents(toEnd ? on.m_events2all : on.m_events1all, &vehicle);
}

} // namespace network
