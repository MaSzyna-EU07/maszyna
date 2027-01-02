/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadBusStop.h"

#include "physics/vehicle.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/Road.h"
#include "world/RoadOrder.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>

namespace road_busstop
{

namespace
{

constexpr double stand_margin{1.0}; // m from the place the buses stop at to the end of the part of the bay for it
constexpr double still_speed{0.1}; // m/s
constexpr double place_reach{8.0}; // m short of the place the buses stop at a bus is taken to be there
constexpr double bus_braking{1.0}; // m/s2 a bus surely stops with
constexpr double bus_reaction{0.5}; // s until it does
constexpr double bus_gap{6.0}; // m between two buses in the bay
constexpr double tail_room{3.0}; // m of the rear of the last one which can be short of the part of the bay for the buses
constexpr double slowed_speed{20.0}; // km/h
constexpr double lane_reach{160.0}; // m of the lane looked at, back from the place the bus comes back at
constexpr int most_parts{64}; // of the lane followed back, whatever their length
constexpr double queue_reach{250.0}; // how far back from the bay the vehicles standing on the lane are taken to wait for a bus
constexpr double gap_time{6.0}; // s and
constexpr double gap_room{12.0}; // m the nearest vehicle has to be away for the bus to go
constexpr double braking{2.0}; // m/s2 the drivers stop with
constexpr double braking_room{3.0}; // m left over
constexpr double slow_traffic{3.0}; // m/s of the ones just past the bay the bus wouldn't get in behind

// where a vehicle on the lane is
struct place
{
	double front; // m from the front of the vehicle to the place the bus comes back at
	double speed;
};

// m a vehicle needs to stop, at most
double stopping_distance(double const Speed)
{
	return Speed * Speed / (2.0 * bus_braking) + Speed * bus_reaction;
}

double consist_length(TDynamicObject const &Vehicle)
{
	auto length{0.0};
	for (auto const *vehicle{&Vehicle}; vehicle != nullptr; vehicle = vehicle->Next())
		length += vehicle->physics->Dim.L;
	return length;
}

// true if the vehicle on the fork of a bay heads for the bay
bool heads_for_bay(TDynamicObject const &Vehicle, TTrack const *Track)
{
	return Track->m_busroute != 0 && std::abs(Vehicle.RouteWish(Track)) == Track->m_busroute;
}

// true if the vehicle has a driver of its own, and it's not the user: the stop deals only with these
bool driven(TDynamicObject const &Vehicle)
{
	return Vehicle.Mechanik != nullptr && Vehicle.Mechanik->AIControllFlag();
}

// the part of the lane the traffic of the Track comes by: of the same road or of the one before it, not a way through a junction
TTrack *part_before(TTrack const &Track)
{
	auto *previous{Track.trPrev};
	if (previous == nullptr || dynamic_cast<road_node const *>(previous->m_road) == nullptr)
		return nullptr;
	return previous->eType != tt_Cross || previous->m_busroute != 0 ? previous : nullptr;
}

} // namespace

stop::stop(paths const &Paths, bool const Onright, road_order *Busorder, road_order *Laneorder) : m_paths(Paths), m_onright(Onright), m_busorder(Busorder), m_laneorder(Laneorder)
{
	auto const &stand{*m_paths.stand->CurrentSegment()};
	auto const &beside{*m_paths.beside->CurrentSegment()};
	m_line = std::clamp(m_paths.out->Length(), 0.0, m_paths.beside->Length());
	m_busorder->m_velocity = 0.0;
	m_busorder->m_location = stand.FastGetPoint(1.0 - std::min(0.5, stand_margin / std::max(1.0, stand.GetLength())));
	m_laneorder->m_velocity = -1.0;
	m_laneorder->m_location = beside.FastGetPoint(1.0 - m_line / std::max(1.0, beside.GetLength()));
	// the paths are laid out the way the traffic goes, which is what the events of the second kind are for
	m_paths.stand->m_events2.emplace_back(m_busorder->m_name, m_busorder);
	m_paths.beside->m_events2.emplace_back(m_laneorder->m_name, m_laneorder);
}

void stop::release() const
{
	m_busorder->m_velocity = -1.0;
	m_laneorder->m_velocity = -1.0;
}

bool stop::holds(TDynamicObject const &Vehicle) const
{
	auto const *track{Vehicle.MyTrack};
	// where nobody deals with what's in the bay, or it doesn't go though it's let out, the wait has no end
	if (track == nullptr || false == m_served_now || m_service.stranded())
		return false;
	if (track == m_paths.stand)
		return true;
	// NOTE: the way back is followed anew each time, as the roads before this one can be changed without it
	auto reach{0.0};
	auto const *lane{m_paths.beside};
	for (int guard = 0; guard < most_parts; ++guard)
	{
		if (lane == nullptr || reach >= queue_reach)
			break;
		if (lane == track)
			return true;
		reach += lane->Length();
		lane = lane->trPrev;
	}
	return false;
}

stop::memory stop::remembered() const
{
	return {.bus = m_service.bus(), .service = m_service.remembered(), .opened = m_doors ? m_served : nullptr};
}

void stop::restore(memory const &Memory)
{
	m_service.restore(Memory.bus, Memory.service);
	m_served = Memory.opened;
	m_doors = (Memory.opened != nullptr);
}

glm::dvec3 const &stop::stopping_place() const
{
	return m_busorder->m_location;
}

// looks whether the traffic of the lane leaves a gap for the bus, or would stop short of it
void stop::look_at_lane(sight &Sight, double const Buslength) const
{
	Sight.gap = true;
	Sight.held = true;
	auto const judge = [this, &Sight](place const &Place) {
		if (Place.front < gap_room + gap_time * Place.speed)
			Sight.gap = false;
		auto const line{Place.front - m_line};
		if (line < -0.5 || (Place.speed > still_speed && line < Place.speed * Place.speed / (2.0 * braking) + braking_room))
			Sight.held = false;
	};
	auto reach{0.0};
	TTrack const *track{m_paths.beside};
	for (int guard = 0; guard < most_parts; ++guard)
	{
		if (track == nullptr || reach >= lane_reach)
			break;
		for (auto const *vehicle : track->Dynamics)
		{
			if (vehicle != nullptr && false == heads_for_bay(*vehicle, track))
				judge({reach + track->Length() - vehicle->RaTranslationGet() - vehicle->FrontOverhang(), std::abs(vehicle->physics->V())});
		}
		reach += track->Length();
		track = part_before(*track);
	}
	// the ones which stand just past the bay leave no room for it either
	auto const in_way = [Buslength](TDynamicObject const *Vehicle) {
		return Vehicle != nullptr && std::abs(Vehicle->physics->V()) < slow_traffic && Vehicle->RaTranslationGet() + Vehicle->FrontOverhang() - Vehicle->physics->Dim.L < Buslength + braking_room;
	};
	if (std::ranges::any_of(m_paths.after->Dynamics, in_way))
	{
		Sight.gap = false;
		Sight.held = false;
	}
}

// the bus still counted as on the fork whose front is in the part of the bay for the buses already, nullptr if there's none. Along:
// receives where it is from the start of that part, so less than 0
TDynamicObject const *stop::bus_on_fork(double &Along) const
{
	for (auto const *vehicle : m_paths.fork->Dynamics)
	{
		if (vehicle == nullptr || false == driven(*vehicle) || false == heads_for_bay(*vehicle, m_paths.fork))
			continue;
		if (auto const left{vehicle->LeftOfFork(*m_paths.fork)}; left < vehicle->FrontOverhang())
		{
			Along = -left;
			return vehicle;
		}
	}
	return nullptr;
}

sight stop::look() const
{
	sight result;
	TDynamicObject const *first{nullptr};
	for (auto const *vehicle : m_paths.stand->Dynamics)
	{
		// the ones without a driver of their own go along with the one who has it
		if (vehicle != nullptr && driven(*vehicle) && (first == nullptr || vehicle->RaTranslationGet() > first->RaTranslationGet()))
			first = vehicle;
	}
	result.leaving = false == m_paths.out->Dynamics.empty();
	auto along{first != nullptr ? first->RaTranslationGet() : 0.0};
	if (first == nullptr && m_paths.stand->Dynamics.empty())
	{
		// in a short bay a bus stops with only its front in the part for the buses, and it's counted as on the fork still
		first = bus_on_fork(along);
	}
	if (first != nullptr)
	{
		result.bus = first;
		auto const speed{std::abs(first->physics->V())};
		auto const left{m_paths.stand->Length() - stand_margin - along - first->FrontOverhang()};
		result.still = speed < still_speed;
		result.placed = left < place_reach;
		result.braking = left < stopping_distance(speed);
		look_at_lane(result, first->physics->Dim.L);
	}
	return result;
}

// the first bus on its way to the bay, on the lane before it or on the pieces of road before that. Left: receives how far it has to
// the fork; nullptr if there's none
TDynamicObject const *stop::next_bus(double &Left) const
{
	auto reach{0.0};
	TTrack const *track{m_paths.before};
	for (int guard = 0; guard < most_parts; ++guard)
	{
		if (track == nullptr || reach >= lane_reach)
			break;
		TDynamicObject const *next{nullptr};
		for (auto const *vehicle : track->Dynamics)
		{
			if (vehicle != nullptr && driven(*vehicle) && heads_for_bay(*vehicle, m_paths.fork) && (next == nullptr || vehicle->RaTranslationGet() > next->RaTranslationGet()))
				next = vehicle;
		}
		if (next != nullptr)
		{
			Left = reach + track->Length() - stand_margin - next->RaTranslationGet() - next->FrontOverhang();
			return next;
		}
		reach += track->Length();
		track = part_before(*track);
	}
	return nullptr;
}

// m of the bay the ones in it and on their way into it take
double stop::taken_length() const
{
	auto taken{0.0};
	for (auto const *vehicle : m_paths.stand->Dynamics)
	{
		if (vehicle != nullptr)
			taken += vehicle->physics->Dim.L + bus_gap;
	}
	for (auto const *vehicle : m_paths.fork->Dynamics)
	{
		if (vehicle != nullptr && heads_for_bay(*vehicle, m_paths.fork))
			taken += vehicle->physics->Dim.L + bus_gap;
	}
	return taken;
}

void stop::hold_back() const
{
	auto const taken{taken_length()};
	if (taken <= 0.0)
		return;
	auto left{0.0};
	auto const *next{next_bus(left)};
	// one alone goes in however long it is
	if (next == nullptr || m_paths.stand->Length() - stand_margin - taken + tail_room >= consist_length(*next))
		return;
	if (left < stopping_distance(std::abs(next->physics->V())))
		next->Mechanik->HoldAtBusStop();
}

void stop::operate_doors(TDynamicObject const *Bus, bool const Open) const
{
	for (auto const *vehicle{Bus}; vehicle != nullptr; vehicle = vehicle->Next())
	{
		auto const side{m_onright == (vehicle->DirectionGet() > 0) ? VehicleSide::right : VehicleSide::left};
		auto &physics{*vehicle->physics};
		if (physics.Doors.permit_needed)
			physics.PermitDoors(side, Open, range_t::local);
		// the ones the passengers open, and the ones the driver does
		physics.OperateDoors(side, Open, range_t::local);
		physics.OperateDoors(side, Open);
	}
}

void stop::update(double const Deltatime)
{
	auto const sight{look()};
	m_service.step(sight, Deltatime);
	m_served_now = (sight.bus != nullptr || sight.leaving);
	m_busorder->m_velocity = (m_service.released() ? -1.0 : 0.0);
	// a driver who's a little past the place of the order no longer goes by it
	if (sight.bus != nullptr && m_service.holds())
		sight.bus->Mechanik->HoldAtBusStop();
	using enum traffic;
	switch (m_service.lane())
	{
	case free:
		m_laneorder->m_velocity = -1.0;
		break;
	case slowed:
		m_laneorder->m_velocity = slowed_speed;
		break;
	case stopped:
		m_laneorder->m_velocity = 0.0;
		break;
	}
	hold_back();
	auto const *bus{sight.bus};
	if (auto const doors{m_service.doors()}; bus != nullptr && doors != (m_doors && m_served == bus))
	{
		operate_doors(bus, doors);
		m_doors = doors;
		m_served = bus;
	}
}

} // namespace road_busstop
