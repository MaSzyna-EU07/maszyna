/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuits of diesel-electrics there are, each by the sections of the .fiz it reads (dieselelectricmaincircuit.h).
// a new one is a line here, and a directory of its own

#include "stdafx.h"
#include "physics/components/dieselelectricmaincircuit.h"

#include "physics/components/st43/maincircuit.h"

std::unique_ptr<physics::DieselElectricMainCircuit> physics::MakeDieselElectricCircuit(std::string const &line)
{
	if (st43::MainCircuit::IsSection(line))
	{
		return std::make_unique<st43::MainCircuit>();
	}
	return {};
}
