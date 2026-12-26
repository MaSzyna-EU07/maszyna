/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// whose the vehicles near the player are, for the controls of the brake worked from beside the train, in the free camera mode
namespace vehicle_owner {

// whether a vehicle with the driver Theirs in charge is another train than the one of the driver Ours. A vehicle nobody is in
// charge of, as an uncoupled wagon, is no other train: anyone standing by it may work its brake
template <typename Driver_>
bool IsOtherTrain(Driver_ const *Theirs, Driver_ const *Ours)
{
	return Theirs != nullptr && Theirs != Ours;
}

} // namespace vehicle_owner
