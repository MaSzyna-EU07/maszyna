/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/fieldpuddles.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace
{

// seconds the puddles come up in, in a downpour
double constexpr FILLING{600.0};
// seconds they soak in and dry up in, without rain
double constexpr DRAINING{3600.0};

} // namespace

float field_puddles::Standing(snow_weather const &Weather)
{
	auto const share{std::clamp((Weather.rainfall - 0.55f) / 0.3f, 0.f, 1.f)};
	return share * share * (3.f - 2.f * share);
}

void field_puddles::Update(double const Deltatime, snow_weather const &Weather)
{
	if (Deltatime <= 0.0)
		return;
	auto const standing{Standing(Weather)};
	// the soil in a frost takes no water, and the ice stays where it is
	if ((standing <= m_level) && (Weather.temperature < 0.f))
		return;
	// a rain too light to fill them up slows down the soaking in
	auto const time{standing > m_level ? FILLING : DRAINING * (1.0 + 2.0 * std::clamp(Weather.rainfall, 0.f, 1.f))};
	m_level = std::lerp(standing, m_level, static_cast<float>(std::exp(-Deltatime / time)));
}

bool BareField(std::string_view Texture)
{
	if (auto const slash{Texture.find_last_of("/\\")}; slash != std::string_view::npos)
		Texture.remove_prefix(slash + 1);
	Texture = Texture.substr(0, Texture.find_first_of(".:"));
	std::array<std::string_view, 5> constexpr bare{"farm02", "farm03", "farm08", "zaorane", "zbronowane"};
	return Texture.starts_with("field_plowed") || (std::ranges::find(bare, Texture) != bare.end());
}
