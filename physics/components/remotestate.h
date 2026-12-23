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

namespace physics
{

// what the vehicle of another player of a multiplayer session does, as the player sent it (Vehicle::FollowRemote())
struct RemoteState
{
	struct Door
	{
		float position{0.f};
		bool opening{false};
		bool closing{false};
	};
	double speed{0.0}; // along the vehicle, signed [m/s]
	ByEnd<bool> pantographs{false, false}; // up
	ByEnd<int> lights{0, 0}; // LitLights()
	int activeCab{0}; // CabActive
	bool compartmentLights{false};
	BySide<Door> doors;
	bool doorsLocked{false};
	int horns{0}; // WarningSignal()
	bool converter{false};
	bool compressor{false};
	bool pantographCompressor{false};
	bool resistorFans{false};
};

} // namespace physics
