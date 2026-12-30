/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/drawnsnow.h"

#include <algorithm>

bool DrawnSnow::Clear(double const First, double const Last, double const Brought)
{
	// no snow since the start, and none now
	if (m_stretches.empty() && (Brought < STEP))
		return false;
	if (std::ranges::any_of(m_stretches, [First, Last, Brought](Stretch const &Other) { return (Other.from <= First) && (Other.to >= Last) && (Other.brought >= Brought - STEP); }))
		return false;
	Stretch cleared{First, Last, Brought};
	std::vector<Stretch> stretches;
	stretches.reserve(m_stretches.size() + 2);
	for (auto const &other : m_stretches)
	{
		if ((other.to < First - EDGE) || (other.from > Last + EDGE))
			stretches.push_back(other);
		else if (Brought - other.brought < STEP)
		{
			// one with it. the least snow of the two stays: a stretch joined over and over doesn't creep away from what lies on it
			cleared.from = std::min(cleared.from, other.from);
			cleared.to = std::max(cleared.to, other.to);
			cleared.brought = std::min(cleared.brought, other.brought);
		}
		else
		{
			// cleared before more snow came: what sticks out on either side stays as it was
			if (other.from < First)
				stretches.emplace_back(other.from, std::min(other.to, First), other.brought);
			if (other.to > Last)
				stretches.emplace_back(std::max(other.from, Last), other.to, other.brought);
		}
	}
	stretches.push_back(cleared);
	std::ranges::sort(stretches, {}, &Stretch::from);
	m_stretches = std::move(stretches);
	return true;
}

double DrawnSnow::BroughtAt(double const Distance) const
{
	auto brought{0.0};
	for (auto const &stretch : m_stretches)
	{
		if ((Distance >= stretch.from - EDGE) && (Distance <= stretch.to + EDGE))
			brought = std::max(brought, stretch.brought);
	}
	return brought;
}

void DrawnSnow::Restore(track_snow const &Passages)
{
	m_stretches.clear();
	if (Passages.before > 0.0)
		m_stretches.emplace_back(0.0, WHOLE, Passages.before);
	if (Passages.from <= Passages.to)
		Clear(Passages.from - 1.0, Passages.to + 1.0, Passages.now);
}
