/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicletypes.h"
#include "world/TrkFoll.h"

#include <array>
#include <vector>

class TDynamicObject;

// the couplings cut between the vehicles of the scenery hidden while another player of a multiplayer session drives them
// (TDynamicObject::Hide()) and those which stay, made again once they are back
class CutCouplings
{
  public:
	// uncouples the vehicle, about to be hidden, at the End
	void Cut(TDynamicObject &Vehicle, VehicleEnd const End);
	// couples again, as they were, those both of whose vehicles are out and stand where they were with nothing coupled there; the
	// others are left as they are once both vehicles are out. returns: a vehicle of each coupling made
	std::vector<TDynamicObject *> Restore();

  private:
	struct Side
	{
		TDynamicObject *vehicle{nullptr};
		VehicleEnd end{VehicleEnd::front};
		std::array<AxlePlace, 2> places;

		bool isBack() const;
	};
	struct Link
	{
		Side hidden;
		Side other;
		CouplingSet flags;
	};
	static bool couple(Link const &Item);

	std::vector<Link> cut;
};
