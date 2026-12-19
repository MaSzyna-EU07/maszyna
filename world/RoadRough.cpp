/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadRough.h"

#include <algorithm>
#include <cmath>

namespace
{

// the point the share T of the way from A to B, the normal that of A (the stripes lie flat)
world_vertex between(world_vertex const &A, world_vertex const &B, double const T)
{
	return {glm::mix(A.position, B.position, T), A.normal, glm::mix(A.texture, B.texture, static_cast<float>(T))};
}

} // namespace

double RoadRoughStep(double const Rough, double const Wave, bool const Marked)
{
	if (Rough <= 0.0)
		return 0.0;
	if (Marked)
		return Wave / 8.0;
	return std::max(0.25, Wave / 4.0);
}

void RoadHatchStripe(std::vector<world_vertex> &Lines, std::array<world_vertex, 2> const &Start, std::array<world_vertex, 2> const &End, double const Step)
{
	auto const across{glm::length(End[0].position - Start[0].position)};
	auto const pieces{Step > 0.0 ? std::max(1, static_cast<int>(std::ceil(across / Step))) : 1};
	for (int piece = 0; piece < pieces; ++piece)
	{
		auto const from{static_cast<double>(piece) / pieces};
		auto const to{static_cast<double>(piece + 1) / pieces};
		auto const near0{between(Start[0], End[0], from)};
		auto const near1{between(Start[0], End[0], to)};
		auto const far0{between(Start[1], End[1], from)};
		auto const far1{between(Start[1], End[1], to)};
		Lines.push_back(near0);
		Lines.push_back(near1);
		Lines.push_back(far0);
		Lines.push_back(near1);
		Lines.push_back(far1);
		Lines.push_back(far0);
	}
}
