/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>

// the grade line of a road worked out along its length: what the window of the vertical profile of the road tool makes of the
// heights (application/editormoderoadprofile.cpp). nothing here knows of the editor or the scene, so it's tested on its own
// (tests/unit/test_road_grade.cpp)
namespace road_grade
{

// what a stretch is evened out to
struct limits
{
	double grade; // the steepest grade, as a share (0.06 for 6%)
	double crest; // m, the least radius of a bend down
	double sag; // m, the least radius of a bend up
};

// the grade a stretch is evened out with between its ends, which stay where they are
struct allowed
{
	double grade; // as a share
	bool raised; // more than the one set: the ends are further apart in height than the one set lets them be
};

// the one set, or the mean grade between the ends where they need more: Rise metres over Length metres. with less than that
// no line between the ends keeps to the grade, and what is over would end up in one piece of it
allowed allow(double Grade, double Rise, double Length);

// the heights of a stretch sampled every Step metres, evened out: no steeper than the grade from a sample to the next, no
// sharper bends than the radii, as near the heights given as that lets them be. the first and the last stay as they are.
// Limits.grade is to be the one allow() gives for the stretch
std::vector<double> even_out(std::vector<double> const &Sampled, double Step, limits const &Limits);

// a point of the grade line with the grade through it
struct grade_point
{
	double run; // m along the road
	double height; // m
	double grade; // as a share, + up along the road
};

// a vertical curve, a parabola, rounding off where the grade through the first point of a stretch meets the one through the last
struct vertical_curve
{
	double meet{0.0}; // m along the road, where the two grades meet
	double start{0.0}; // where the curve begins
	double length{0.0}; // m, as long as the radius asks for, or as the stretch lets it be
	bool fits{false}; // the grades meet between the two points; with false there's no curve to make
	grade_point first{};
	grade_point last{};

	// the height and the grade of the grade line Run metres along the road: on the grade of the first point before the curve,
	// on the parabola in it, on the grade of the last point after it
	grade_point at(double Run) const;
	// the radius the curve came out with, m
	double radius() const;
};

// First and Last: the ends of the stretch with the grades coming in and going out, which differ. Radius: the one asked for
vertical_curve curve_between(grade_point const &First, grade_point const &Last, double Radius);

} // namespace road_grade
