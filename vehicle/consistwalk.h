/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the walks from vehicle to vehicle along a consist. each vehicle keeps which of its ends (0 front, 1 rear) is towards the
// tail of the consist (TDynamicObject::DirectionSet(), set by the driver in charge), and TDynamicObject::Next() goes out of that
// one. two parts coupled together keep their own order till a driver sets a common one, and the vehicles at their joint can
// both have the other one for the next: a walk by Next() went there and back for good. in a line of coupled vehicles that is
// the only way for such a walk not to end
namespace consist_walk {

// whether a vehicle reached at its end Entry, which goes on out of its end Onward, leads back to where the walk came from:
// the order of the vehicles is broken there, and the walk by it ends
constexpr bool LeadsBack(int const Onward, int const Entry)
{
	return Onward == Entry;
}

// the first vehicle for which the Predicate holds: Start itself, then those coupled out of its end First, then those out of the
// other one; nullptr when there's none. goes by the couplers alone, whatever the order of the vehicles.
// Step(Vehicle, End) returns the vehicle coupled at the End of the Vehicle, nullptr when there's none, and turns End into
// the end of that one the walk goes on out of
template <typename Vehicle_, typename Step_, typename Predicate_>
Vehicle_ *Find(Vehicle_ *Start, int const First, Step_ const Step, Predicate_ const Predicate)
{
	if (Predicate(Start))
	{
		return Start;
	}
	for (auto const side : {First, 1 - First})
	{
		auto end{side};
		// back at the start only in a consist coupled into a ring
		for (auto *vehicle{Step(Start, end)}; vehicle != nullptr && vehicle != Start; vehicle = Step(vehicle, end))
		{
			if (Predicate(vehicle))
			{
				return vehicle;
			}
		}
	}
	return nullptr;
}

// the number of units from the Start on out of its end First, its own one among them, counted up to the Limit: vehicles which
// can't be parted make one unit. goes by the couplers alone, with the Step of Find().
// CanBeParted(Vehicle, End) tells it for the coupler at the End of the Vehicle, asked only where a vehicle is coupled
template <typename Vehicle_, typename Step_, typename CanBeParted_>
int CountUnits(Vehicle_ *Start, int const First, Step_ const Step, CanBeParted_ const CanBeParted, int const Limit)
{
	auto units{1};
	auto *vehicle{Start};
	auto end{First};
	while (units < Limit)
	{
		auto const joint{end};
		auto *const next{Step(vehicle, end)};
		if (next == nullptr)
		{
			break;
		}
		units += CanBeParted(vehicle, joint) ? 1 : 0;
		vehicle = next;
	}
	return units;
}

} // namespace consist_walk
