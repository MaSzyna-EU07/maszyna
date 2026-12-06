/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: the shape of a concrete pole along its length, from its entry in the catalogue (world/powerline_catalog.h).
// The heights are measured from the butt (the bottom end, in the ground; of a steel pole on a flange its plate) up; how deep
// the pole stands is the catalogue's embedment of its family, or the maker's own of a steel pole. Code independent of the rest of the simulator (the standard library only).

#include "world/powerline_catalog.h"

#include <utility>
#include <vector>

namespace powerline
{

enum class SectionShape
{
	round,
	rectangle
};

// the cross-section of a pole at a height: a circle (across = along = the diameter) or a rectangle
struct Section
{
	SectionShape shape{SectionShape::round};
	double across{0.0}; // m, square to the line
	double along{0.0}; // m, along the line
	bool open{false}; // in an opening between the branches of a ZN pole
};

// a stretch of the pole between two heights
struct Stretch
{
	double from{0.0}; // m above the butt
	double to{0.0};
};

class PoleProfile
{
  public:
	static PoleProfile Of(SpunPole const &Pole);
	static PoleProfile Of(ZnPole const &Pole);
	static PoleProfile Of(LightingPole const &Pole);
	static PoleProfile Of(SteelPole const &Pole);

	PoleFamily Family() const
	{
		return family;
	}
	double Length() const
	{
		return length;
	}
	// the section at Height above the butt, held to the pole
	Section At(double Height) const;
	// the heights where the shape of the pole changes, from the butt to the top: the ends, the step, the openings
	std::vector<double> Breaks() const;
	// the openings between the branches of a ZN pole, from the butt up; none for the other poles
	std::vector<Stretch> const &Openings() const
	{
		return openingList;
	}

  private:
	PoleFamily family{PoleFamily::spun};
	SectionShape shape{SectionShape::round};
	double length{0.0};
	// the width across and along the line at the butt and at the top; a lighting pole has its butt part below the step
	double baseAcross{0.0};
	double baseAlong{0.0};
	double topAcross{0.0};
	double topAlong{0.0};
	double step{0.0}; // m above the butt, 0: no step
	double lower{0.0}; // m, the diameter just below the step
	double upper{0.0}; // m, and just above it
	std::vector<Stretch> openingList;
};

// the height of the top of the pole above the ground, set Depth into it
double HeightAboveGround(PoleProfile const &Profile, double Depth);

} // namespace powerline
