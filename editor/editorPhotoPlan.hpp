/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "editor/editorPhotoFollow.hpp"

// The plan of a track seen on the aerial photo (editor/editorPhotoAuto): the points of its axis, each a few centimetres off, made into
// what the track was built of. The straights first, each as long as the points let it be; then between two of them the curve: an arc with
// its transitions, the radius and the length of the transitions fitted to the points; more curves where one doesn't follow them, with a
// short straight where the track turns the other way. The turnouts are laid on the straights after that, by the editor's own model.
//
// The domain alone: the plan in metres.
namespace photo_plan
{

struct settings
{
	double least{40.0};   // m a straight is long at least
	double noise{0.035};  // m the points lie off a straight, one sigma, at most
	double drift{2.0e-5}; // and as much more a metre of it: the photos are laid onto the ground no straighter
	double bow{0.03};     // m the points of a straight may bow at most, and twice the drift more a metre: beyond it's a wide curve
	double merged{0.3};  // m two curves made one may lie off a point at most, however well each of them did
	double fits{0.15};    // m a curve may lie off a point of it, else it's more than one
	// m: an end no longer than that bending off its straight is left out, as the way into a turnout, which lays it itself. Not where a
	// turnout of another track lies on it
	double start_tail{70.0};
	double end_tail{70.0};
	// along the axis, from and to: where turnouts of the catalogue lie on the track, which are straight. The plan is straight there too, unless
	// the points tell a curve, which a bent turnout lies on
	std::vector<std::pair<double, double>> turnouts;
	// of them the ones refused for the track not being straight there: held straight though the points there wave more
	std::vector<std::pair<double, double>> forced;
};

struct straight
{
	glm::dvec2 origin{0.0};         // on it, abreast of its first point
	glm::dvec2 direction{0.0, 1.0}; // the way of the track
	double from{0.0}; // along the axis, of its first and its last point
	double to{0.0};
	double rms{0.0};
	bool seen{true}; // false: put in where the track turns from one side to the other, or between two curves
	bool held{false}; // under turnouts: it stays, and no curve reaches into where they lie
	double held_from{0.0}; // along the axis, the part of it under them
	double held_to{0.0};
	double length() const { return to - from; }
};

struct curve
{
	glm::dvec2 vertex{0.0};  // where the straights before it and after it meet
	double radius{0.0};
	double transition{0.0};  // m, at either end
	double deflection{0.0};  // radians, above 0 to the left
	double rms{0.0};
	double worst{0.0};
};

// the straights in their order and the curves between them, one fewer; the ends of the track
struct plan
{
	std::vector<straight> straights;
	std::vector<curve> curves;
	glm::dvec2 start{0.0};
	glm::dvec2 end{0.0};
	double rms{0.0};
	double worst{0.0};
};

plan plan_of(std::vector<photo_follow::point> const &Axis, settings const &Settings = {});

// the points of a track as they'd be seen on a photo laid as straight as the plan of the track beside it tells: a photo lies on the ground
// a few decimetres off over kilometres, all the tracks there alike, so how far apart two of them run is known better than where they lie.
// Beside is the axis seen of that track, Plan what was made of it
std::vector<photo_follow::point> set_by(std::vector<photo_follow::point> const &Axis, std::vector<photo_follow::point> const &Beside, plan const &Plan);

// the points of the line of a plan every Step metres, for its tests and its drawing, with the curvature there (above 0 to the left)
struct sample
{
	glm::dvec2 position{0.0};
	double along{0.0};
	double curvature{0.0};
};
std::vector<sample> samples_of(plan const &Plan, double Step);

} // namespace photo_plan
