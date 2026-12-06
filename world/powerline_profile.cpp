/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_profile.h"

#include <algorithm>
#include <cmath>

namespace powerline
{

PoleProfile PoleProfile::Of(SpunPole const &Pole)
{
	PoleProfile profile;
	profile.family = PoleFamily::spun;
	profile.shape = SectionShape::round;
	profile.length = Pole.length;
	profile.baseAcross = Pole.baseDiameter;
	profile.baseAlong = Pole.baseDiameter;
	profile.topAcross = Pole.topDiameter;
	profile.topAlong = Pole.topDiameter;
	return profile;
}

PoleProfile PoleProfile::Of(ZnPole const &Pole)
{
	PoleProfile profile;
	profile.family = PoleFamily::zn;
	profile.shape = SectionShape::rectangle;
	profile.length = Pole.length;
	profile.baseAcross = Pole.baseAcross;
	profile.baseAlong = Pole.baseAlong;
	profile.topAcross = Pole.topAcross;
	profile.topAlong = Pole.topAlong;
	if (Pole.openings <= 0)
	{
		return profile;
	}
	// the openings share their part of the pole evenly, a tie of concrete at both ends and between each two of them
	auto const bottom{Pole.length * (1.0 - Pole.openingsTo)};
	auto const top{Pole.length * (1.0 - Pole.openingsFrom)};
	auto const opening{(top - bottom - Pole.tie * (Pole.openings + 1)) / Pole.openings};
	if (opening <= 0.0)
	{
		return profile;
	}
	for (int i = 0; i < Pole.openings; ++i)
	{
		auto const from{bottom + Pole.tie + i * (opening + Pole.tie)};
		profile.openingList.push_back({from, from + opening});
	}
	return profile;
}

PoleProfile PoleProfile::Of(LightingPole const &Pole)
{
	PoleProfile profile;
	profile.family = PoleFamily::lighting;
	profile.shape = SectionShape::round;
	profile.length = Pole.length;
	profile.baseAcross = Pole.baseDiameter;
	profile.baseAlong = Pole.baseDiameter;
	profile.topAcross = Pole.topDiameter;
	profile.topAlong = Pole.topDiameter;
	profile.step = Pole.step;
	profile.lower = Pole.lowerDiameter;
	profile.upper = Pole.upperDiameter;
	return profile;
}

PoleProfile PoleProfile::Of(SteelPole const &Pole)
{
	PoleProfile profile;
	profile.family = PoleFamily::steel;
	profile.shape = SectionShape::round;
	profile.length = Pole.Length();
	profile.baseAcross = Pole.baseDiameter;
	profile.baseAlong = Pole.baseDiameter;
	profile.topAcross = Pole.topDiameter;
	profile.topAlong = Pole.topDiameter;
	return profile;
}

Section PoleProfile::At(double const Height) const
{
	auto const height{std::clamp(Height, 0.0, length)};
	Section section;
	section.shape = shape;
	if (step > 0.0 && height < step)
	{
		section.across = std::lerp(baseAcross, lower, height / step);
		section.along = section.across;
		return section;
	}
	if (step > 0.0)
	{
		section.across = std::lerp(upper, topAcross, (height - step) / (length - step));
		section.along = section.across;
		return section;
	}
	auto const share{length > 0.0 ? height / length : 0.0};
	section.across = std::lerp(baseAcross, topAcross, share);
	section.along = std::lerp(baseAlong, topAlong, share);
	section.open = std::ranges::any_of(openingList, [height](Stretch const &Opening) { return height > Opening.from && height < Opening.to; });
	return section;
}

std::vector<double> PoleProfile::Breaks() const
{
	std::vector<double> heights{0.0};
	if (step > 0.0)
	{
		heights.push_back(step);
	}
	for (auto const &opening : openingList)
	{
		heights.push_back(opening.from);
		heights.push_back(opening.to);
	}
	heights.push_back(length);
	return heights;
}

double HeightAboveGround(PoleProfile const &Profile, double const Depth)
{
	return std::max(0.0, Profile.Length() - Depth);
}

} // namespace powerline
