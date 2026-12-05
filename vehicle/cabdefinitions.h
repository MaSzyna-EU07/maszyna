/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <optional>
#include <string>

#include "utilities/Classes.h"

// the cabs a vehicle's .mmd defines (cab0definition:, cab1definition:, cab2definition:). The cab the vehicle is occupied
// from is a matter of its physics (-1, 0, 1), and the AI changes it on any vehicle, but the player can only sit in a cab
// the .mmd defines. A single-desk locomotive may define its one cab only: the player then stays in it whichever way the
// vehicle is driven, instead of ending up in a cab with no model and no controls.
namespace cab_definitions {

// the index of the cab of the given number in the .mmd and in TTrain::Cabine: 0 the middle one (the engine room),
// 1 the front one, 2 the rear one
int Index(int CabNo);
// the cab number of the physics for the cab of the given index, the other way round
int CabNumber(int Index);

struct Definitions {
	std::array<bool, 3> defined{}; // by the index of the cab

	bool Has(int const CabNo) const {
		return defined[Index(CabNo)];
	}
	bool Any() const {
		return defined[0] || defined[1] || defined[2];
	}
};

// the cab entries of the .mmd, read with the parser the cab is loaded with
Definitions Find(std::string const &FileName, std::string const &Path);

// the step the cab change in the given direction makes from the occupied cab: the direction itself where the cab there
// is defined, or where there's no cab of the vehicle there at all (the change then fails as it always did); twice the
// direction past a middle cab the .mmd doesn't define; 0 where the .mmd has no cab to go to, so the player stays put
int ChangeStep(int CabNo, int Direction, Definitions const &Cabs);

// the cab to load for the occupied one: that one where the .mmd defines it, otherwise the front, the rear or the middle
// one, in this order, whichever it defines first; none if it defines no cab at all
std::optional<int> Fallback(int CabNo, Definitions const &Cabs);

// moves the vehicle's occupied cab to the cab of the given index, as the player's cab change does: the cab in use is
// deactivated, ChangeCab() resets the controls and the new cab is activated, where the vehicle does that by itself. A
// player working the cab loaded in place of a missing one drives from it, so the direction, the lights and the odometer
// follow that cab rather than the one the .mmd doesn't define. Returns whether the vehicle is occupied from it now
bool MoveOccupied(physics::Vehicle &Vehicle, int Index);

} // namespace cab_definitions
