/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/languageguard.h"

void language_guard::KeyDown(bool const Modifier, bool const Held)
{
	if (false == Held)
	{
		// the first modifier of a new press, or a key alone: what was held before is over
		shortcut = false;
		return;
	}
	if (false == Modifier)
		shortcut = true;
}

bool language_guard::RefusesHotkeySwitch()
{
	auto const refused{shortcut};
	shortcut = false;
	return refused;
}
