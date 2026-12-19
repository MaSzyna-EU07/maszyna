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
		// a floor, so a very short wave of a scenery file can't multiply the vertices of the surface, split both ways
		return std::max(0.125, Wave / 8.0);
	return std::max(0.25, Wave / 4.0);
}

void RoadHatchStripe(std::vector<world_vertex> &Lines, std::array<world_vertex, 2> const &Start, std::array<world_vertex, 2> const &End, double const Step)
{
	// pieces along the median and across the stripe's width: as many as the wider of the two opposite edges needs
	auto const pieces_for = [Step](double const First, double const Second) { return Step > 0.0 ? std::max(1, static_cast<int>(std::ceil(std::max(First, Second) / Step))) : 1; };
	auto const along{pieces_for(glm::length(End[0].position - Start[0].position), glm::length(End[1].position - Start[1].position))};
	auto const wide{pieces_for(glm::length(Start[1].position - Start[0].position), glm::length(End[1].position - End[0].position))};
	// the point of the stripe at the share U of its length and V of its width
	auto const corner = [&Start, &End](double const U, double const V) { return between(between(Start[0], End[0], U), between(Start[1], End[1], U), V); };
	for (int piece = 0; piece < along; ++piece)
	{
		auto const from{static_cast<double>(piece) / along};
		auto const to{static_cast<double>(piece + 1) / along};
		for (int row = 0; row < wide; ++row)
		{
			auto const inner{static_cast<double>(row) / wide};
			auto const outer{static_cast<double>(row + 1) / wide};
			auto const near0{corner(from, inner)};
			auto const near1{corner(to, inner)};
			auto const far0{corner(from, outer)};
			auto const far1{corner(to, outer)};
			Lines.push_back(near0);
			Lines.push_back(near1);
			Lines.push_back(far0);
			Lines.push_back(near1);
			Lines.push_back(far1);
			Lines.push_back(far0);
		}
	}
}
