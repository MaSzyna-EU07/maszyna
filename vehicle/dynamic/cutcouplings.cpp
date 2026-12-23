/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/dynamic/cutcouplings.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <cmath>

namespace
{

// [m] a vehicle may have moved by and still stand where it was: the play of a coupling
constexpr double standingPlay{0.2};

bool samePlace(AxlePlace const &First, AxlePlace const &Second)
{
	return First.track == Second.track && First.path == Second.path && std::abs(First.distance - Second.distance) <= standingPlay;
}

} // namespace

void CutCouplings::Cut(TDynamicObject &Vehicle, VehicleEnd const End)
{
	auto const &coupler{Vehicle.physics->Couplers[End]};
	auto const &neighbour{Vehicle.physics->Neighbours[End]};
	if (coupler.CouplingFlag == Coupling::none || neighbour.vehicle == nullptr)
	{
		return;
	}
	cut.push_back(Link{Side{&Vehicle, End, Vehicle.AxlePlaces()}, Side{neighbour.vehicle, neighbour.FacingEnd(), neighbour.vehicle->AxlePlaces()}, coupler.CouplingFlag});
	Vehicle.Dettach(NumberOf(End), true);
}

bool CutCouplings::Side::isBack() const
{
	auto const now{vehicle->AxlePlaces()};
	return vehicle->bEnabled && vehicle->physics->Couplers[end].Connected == nullptr && std::abs(vehicle->physics->V()) < 0.1 && samePlace(now[0], places[0]) && samePlace(now[1], places[1]);
}

bool CutCouplings::couple(Link const &Item)
{
	auto const &[hidden, other, flags]{Item};
	if (false == hidden.isBack() || false == other.isBack() || false == hidden.vehicle->physics->Attach(hidden.end, other.end, other.vehicle->physics, flags, true, false))
	{
		return false;
	}
	// each knows the other one as its neighbour; what was found there in the meantime isn't it any more
	auto const meet = [](Side const &Here, Side const &There) {
		auto &neighbour{Here.vehicle->physics->Neighbours[Here.end]};
		neighbour.vehicle = There.vehicle;
		neighbour.vehicle_end = NumberOf(There.end);
	};
	meet(hidden, other);
	meet(other, hidden);
	hidden.vehicle->update_neighbours();
	other.vehicle->update_neighbours();
	return true;
}

std::vector<TDynamicObject *> CutCouplings::Restore()
{
	std::vector<TDynamicObject *> coupled;
	std::erase_if(cut, [&coupled](Link const &Item) {
		if (Item.hidden.vehicle->IsHidden() || Item.other.vehicle->IsHidden())
		{
			return false;
		}
		if (couple(Item))
		{
			coupled.push_back(Item.hidden.vehicle);
		}
		return true;
	});
	return coupled;
}
