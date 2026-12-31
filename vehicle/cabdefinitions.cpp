/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/cabdefinitions.h"
#include "utilities/parser.h"
#include "utilities/globalsession.h"
#include "physics/vehicle.h"

#include <cstdlib>
#include <format>
#include <vector>

namespace cab_definitions {

int Index(int const CabNo) {
	switch (CabNo) {
	case -1:
		return 2;
	case 1:
		return 1;
	default:
		return 0;
	}
}

int CabNumber(int const Index) {
	switch (Index) {
	case 2:
		return -1;
	case 1:
		return 1;
	default:
		return 0;
	}
}

Definitions Find(std::string const &FileName, std::string const &Path) {
	Definitions cabs;
	// a random set of includes draws from the shared random engine, kept in sync across the network: the look ahead
	// leaves it as it was, so the cab loaded afterwards draws the same and the rest of the run doesn't change
	auto const randomengine{Global.random_engine}; // NOSONAR(cpp:S2245) a copy of the simulation's engine, put back below; not security
	// the same parser TTrain::InitializeCab() looks for the cab with, so both see the same entries
	cParser parser(FileName, cParser::buffer_FILE, Path, true, std::vector<std::string>(), true);
	std::string token;
	do {
		token = "";
		parser.getTokens();
		parser >> token;
		for (auto index{0}; index < 3; ++index) {
			if (token == std::format("cab{}definition:", index)) {
				cabs.defined[index] = true;
			}
		}
	} while (false == token.empty() && false == (cabs.defined[0] && cabs.defined[1] && cabs.defined[2]));
	Global.random_engine = randomengine;
	return cabs;
}

int ChangeStep(int const CabNo, int const Direction, Definitions const &Cabs) {
	auto target{CabNo + Direction};
	if (std::abs(target) > 1) {
		// past the end of the vehicle: the change fails, as it always did
		return Direction;
	}
	if (target == 0 && false == Cabs.Has(0)) {
		// no middle cab: on to the cab beyond it
		target += Direction;
	}
	if (std::abs(target) > 1 || false == Cabs.Has(target)) {
		return 0;
	}
	return target - CabNo;
}

std::optional<int> Fallback(int const CabNo, Definitions const &Cabs) {
	if (Cabs.Has(CabNo)) {
		return CabNo;
	}
	for (auto const cab : {1, -1, 0}) {
		if (Cabs.Has(cab)) {
			return cab;
		}
	}
	return std::nullopt;
}

bool MoveOccupied(physics::Vehicle &Vehicle, int const Index) {
	auto const target{CabNumber(Index)};
	if (Vehicle.CabOccupied() == target) {
		return true;
	}
	Vehicle.CabDeactivisationAuto();
	auto const moved{Vehicle.ChangeCab(target - Vehicle.CabOccupied())};
	Vehicle.CabActivisationAuto();
	return moved;
}

} // namespace cab_definitions
