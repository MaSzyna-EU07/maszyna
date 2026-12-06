/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the track conditions on board the ETCS

#include "stdafx.h"
#include "physics/etcs/etcsconditions.h"

#include <algorithm>
#include <limits>

namespace physics
{

namespace
{

using enum EtcsTrackConditionKind;

double constexpr kEndShown{5.0}; // [s] an end to act on is shown for after the rear left it (A.3.1)
double constexpr kAnnouncementMargin{10.0}; // [m] beyond the distance the action takes at the speed

// [s] the train takes to do what the condition asks before its start: the announcement comes that much ahead
double actionTime(EtcsTrackConditionKind const Kind)
{
	switch (Kind)
	{
	case lowerPantograph: return 8.0;
	case soundHorn: return 4.0; // the reaction of the driver
	case nonStoppingArea:
	case tunnelStoppingArea:
	case tractionSystem: return 10.0;
	case radioHole:
	case bigMetalMasses:
	case currentLimit:
	case stationPlatform: return 0.0;
	default: return 6.0;
	}
}

// the conditions whose end the train acts on
bool hasEnding(EtcsTrackConditionKind const Kind)
{
	return Kind == lowerPantograph || Kind == mainSwitchOff || Kind == airTightness || Kind == tractionSystem;
}

// the packet a condition comes in: those of one packet replace each other
int packetOf(EtcsTrackConditionKind const Kind)
{
	switch (Kind)
	{
	case tractionSystem: return 39;
	case currentLimit: return 40;
	case bigMetalMasses: return 67;
	case stationPlatform: return 69;
	default: return 68;
	}
}

} // namespace

bool EtcsTrackConditionShown(EtcsTrackConditionKind const Kind)
{
	return Kind != stationPlatform && Kind != currentLimit && Kind != bigMetalMasses;
}

void EtcsTrackConditions::Take(std::vector<EtcsTrackCondition> const &Given, double const Base)
{
	for (auto const packet : {39, 40, 67, 68, 69})
	{
		auto first{std::numeric_limits<double>::max()};
		for (auto const &condition : Given)
			if (packetOf(condition.kind) == packet)
				first = std::min(first, Base + condition.start);
		if (first == std::numeric_limits<double>::max())
			continue;
		// a change of the traction system or of the current replaces all of its kind ahead
		if (packet == 39 || packet == 40)
			first = std::min(first, front);
		std::erase_if(conditions, [packet, first](Stored const &Condition) { return packetOf(Condition.condition.kind) == packet && Condition.condition.start >= first; });
	}
	for (auto condition : Given)
	{
		condition.start += Base;
		conditions.emplace_back(condition);
	}
	std::ranges::stable_sort(conditions, {}, [](Stored const &Condition) { return Condition.condition.start; });
}

void EtcsTrackConditions::Clear()
{
	conditions.clear();
}

void EtcsTrackConditions::Update(EtcsTrainPlace const &Place)
{
	front = Place.front;
	for (auto &condition : conditions)
		updateOne(condition, Place);
	std::erase_if(conditions, [&Place](Stored const &Condition) {
		return Condition.endedAt >= 0.0 && (false == hasEnding(Condition.condition.kind) || Place.clock - Condition.endedAt > kEndShown);
	});
}

void EtcsTrackConditions::updateOne(Stored &Condition, EtcsTrainPlace const &Place)
{
	auto const kind{Condition.condition.kind};
	auto const start{Condition.condition.start};
	auto const end{start + Condition.condition.length};
	if (Place.front < start)
	{
		auto const time{actionTime(kind)};
		auto const lead{time > 0.0 ? Place.speed / 3.6 * time + kAnnouncementMargin : 0.0};
		Condition.phase = start - Place.front <= lead ? EtcsConditionPhase::announced : EtcsConditionPhase::ahead;
		return;
	}
	if (kind == tractionSystem)
		tractionInForce = Condition.condition.value;
	// the horn is asked for until the head leaves the area, the others until the rear does
	auto const left{kind == soundHorn ? Place.front > end : Place.front - Place.length > end};
	if (false == left)
	{
		Condition.phase = EtcsConditionPhase::inForce;
		return;
	}
	if (Condition.endedAt < 0.0)
		Condition.endedAt = Place.clock;
	Condition.phase = EtcsConditionPhase::ending;
}

EtcsConditionOrders EtcsTrackConditions::Orders() const
{
	EtcsConditionOrders orders;
	for (auto const &stored : conditions)
	{
		if (stored.phase != EtcsConditionPhase::announced && stored.phase != EtcsConditionPhase::inForce)
			continue;
		switch (stored.condition.kind)
		{
		case mainSwitchOff: orders.mainSwitchOff = true; break;
		case lowerPantograph: orders.lowerPantographs = true; break;
		case soundHorn: orders.soundHorn = true; break;
		case airTightness: orders.airTight = true; break;
		case regenerativeBrakeOff: orders.regenerativeBrakeOff = true; break;
		case eddyCurrentBrakeOff: orders.eddyCurrentBrakeOff = true; break;
		case magneticShoeBrakeOff: orders.magneticShoeBrakeOff = true; break;
		default: break;
		}
	}
	return orders;
}

bool EtcsTrackConditions::InRadioHole() const
{
	return std::ranges::any_of(conditions, [](Stored const &Entry) { return Entry.condition.kind == radioHole && Entry.phase == EtcsConditionPhase::inForce; });
}

std::vector<EtcsConditionState> EtcsTrackConditions::States(double const Reach) const
{
	std::vector<EtcsConditionState> states;
	for (auto const &stored : conditions)
	{
		if (false == EtcsTrackConditionShown(stored.condition.kind))
			continue;
		auto const distance{stored.condition.start - front};
		if (stored.phase == EtcsConditionPhase::ahead && distance > Reach)
			continue;
		EtcsConditionState state{stored.condition, stored.phase};
		state.condition.start = std::max(distance, 0.0);
		states.push_back(state);
	}
	return states;
}

} // namespace physics
