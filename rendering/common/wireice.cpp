/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/wireice.h"

#include "environment/snowcover.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"

namespace gfx
{

wire_ice_state wire_ice_now()
{
	wire_ice_state state;
	state.weather = Global.physics_weather.enabled;
	if (false == state.weather)
		return state;
	auto const &snow{simulation::Environment.weather().snow()};
	using icekind = snow_cover::ice_kind;
	state.ice = snow.wire_ice();
	state.kinds = glm::vec4{snow.wire_ice(icekind::glaze), snow.wire_ice(icekind::rime_hard), snow.wire_ice(icekind::rime_soft), snow.wire_ice(icekind::wet_snow)};
	return state;
}

} // namespace gfx
