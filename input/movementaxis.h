/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a movement axis of the free camera driven by a pair of keys, each giving its own value

#pragma once

namespace input
{

// the value of the first key while it is held, otherwise the value of the second key while that one is held, otherwise none.
// the first key wins when both are held, and the second one is looked up only when the first one is not held
template <typename Held>
float movement_axis(Held const &Isheld, int const Firstkey, float const Firstvalue, int const Secondkey, float const Secondvalue)
{
	if (Isheld(Firstkey))
	{
		return Firstvalue;
	}
	if (Isheld(Secondkey))
	{
		return Secondvalue;
	}
	return 0.f;
}

} // namespace input
