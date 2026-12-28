/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsounds.h"

namespace simulation {

sound_overridemap &Sound_overrides()
{
	static sound_overridemap instance;
	return instance;
}
sound_table Sounds;

} // simulation

//---------------------------------------------------------------------------
